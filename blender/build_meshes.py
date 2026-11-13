"""
Builds the 3D parts of the ERA-like arm with Blender and exports one .glb file per part
into ../meshes, where the Swift viewer (era/viewer.py) looks for them.

Run it with Blender, not with the Python of the project:

    /Applications/Blender.app/Contents/MacOS/Blender -b --python blender/build_meshes.py
    ... --python blender/build_meshes.py -- --preview some/folder    # also renders three pictures

Every part is modelled in meters in the frame of its body (EraArm.link_frames): the origin is
on the joint that moves the body and z goes along the body. The second half of the arm reuses
the parts of the first half, turned by 180 degrees (the arm is symmetric).

It also saves blender/era_arm.blend with the arm assembled, to look at it or to edit it by hand.
"""

import math
import os
import sys

import bpy
from mathutils import Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.normpath(os.path.join(HERE, "..", "meshes"))

# Dimensions of the arm and of the module: keep them equal to era/arm.py and era/station.py
A = 0.3    # gripper -> roll joint
B = 0.5    # roll -> yaw joint
C = 0.5    # yaw -> pitch joint
L = 4.3    # pitch -> elbow
STATION_RADIUS = 2.1
STATION_LENGTH = 13.0
PAYLOAD_SIZE = (1.0, 1.0, 0.8)

# Joint housing: a drum cut in two halves, one for each of the two bodies that the joint connects
RH = 0.20      # radius of the drum
HW = 0.21      # width of one half
GAP = 0.006    # gap between the two halves
RT = 0.10      # radius of the tube of a limb
XT = -0.11     # the tube is beside the joint axis, so the two limbs can fold side by side


# ---------------------------------------------------------------------------- materials
def material(name, color, metallic=0.0, roughness=0.5):
    m = bpy.data.materials.new(name)
    try:
        m.use_nodes = True    # needed by older versions of Blender
    except Exception:
        pass
    bsdf = m.node_tree.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = (color[0], color[1], color[2], 1.0)
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = roughness
    return m


class Materials:
    def __init__(self):
        self.white = material("blanket white", (0.85, 0.85, 0.82), 0.0, 0.55)
        self.gold = material("gold foil", (0.80, 0.50, 0.11), 0.3, 0.35)
        self.metal = material("aluminium", (0.42, 0.44, 0.47), 0.4, 0.4)
        self.dark = material("dark", (0.03, 0.03, 0.035), 0.2, 0.5)
        self.black = material("lens", (0.005, 0.005, 0.008), 0.0, 0.08)
        self.hull = material("hull", (0.52, 0.54, 0.57), 0.1, 0.7)
        self.orange = material("marker orange", (0.85, 0.18, 0.04), 0.0, 0.5)
        self.blue = material("marker blue", (0.03, 0.14, 0.55), 0.0, 0.5)


# ---------------------------------------------------------------------------- modelling helpers
def rot(axis, deg):
    """4 x 4 rotation of `deg` degrees about the axis "X", "Y" or "Z"."""
    return Matrix.Rotation(math.radians(deg), 4, axis)


class Part:
    """A rigid body made of simple solids, joined in one object at the end."""

    def __init__(self, name):
        self.name = name
        self.objects = []

    def _add(self, mat, bevel, turn=None):
        """Finish the solid just created: turn it, give it a material, round its edges."""
        obj = bpy.context.active_object
        if turn is not None:
            obj.matrix_world = turn @ obj.matrix_world
        bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
        obj.data.materials.append(mat)
        if bevel:
            mod = obj.modifiers.new("bevel", "BEVEL")
            mod.width = bevel
            mod.segments = 2
            mod.limit_method = "ANGLE"
            mod.angle_limit = math.radians(40)
        for poly in obj.data.polygons:
            poly.use_smooth = True
        split = obj.modifiers.new("sharp edges", "EDGE_SPLIT")
        split.split_angle = math.radians(40)
        self.objects.append(obj)

    def cyl(self, axis, r, lo, hi, mat, at=(0.0, 0.0), r2=None, verts=48, bevel=0.008, turn=None):
        """Cylinder (or cone, with r2) along `axis` from `lo` to `hi`; `at` = the other two coordinates."""
        mid = (lo + hi) / 2
        if axis == "z":
            location = (at[0], at[1], mid)
            rotation = (0, 0, 0)
        elif axis == "x":
            location = (mid, at[0], at[1])
            rotation = (0, math.pi / 2, 0)
        else:
            location = (at[0], mid, at[1])
            rotation = (-math.pi / 2, 0, 0)
        if r2 is None:
            r2 = r
        bpy.ops.mesh.primitive_cone_add(vertices=verts, radius1=r, radius2=r2,
                                        depth=hi - lo, location=location, rotation=rotation)
        self._add(mat, bevel, turn)

    def box(self, lo, hi, mat, bevel=0.012, turn=None):
        """Box between the corners `lo` and `hi`."""
        lo = Vector(lo)
        hi = Vector(hi)
        bpy.ops.mesh.primitive_cube_add(size=1, location=(lo + hi) / 2, scale=hi - lo)
        self._add(mat, bevel, turn)

    def housing_half(self, M, axis, side, pos):
        """One half of a joint drum, on the positive (side = +1) or negative (side = -1) side of the joint axis."""
        def half_cyl(r, a, b, mat, bevel=0.008):
            # a cylinder from a to b along the axis, mirrored on the negative side
            if side > 0:
                lo, hi = a, b
            else:
                lo, hi = -b, -a
            self.cyl(axis, r, lo, hi, mat, at=(0, pos), bevel=bevel)

        half_cyl(RH - 0.015, 0.0, GAP / 2 + 0.002, M.dark, bevel=0)    # dark seam
        half_cyl(RH, GAP / 2, HW, M.white)
        half_cyl(RH - 0.05, HW - 0.002, HW + 0.025, M.gold)            # cap
        half_cyl(0.06, HW + 0.02, HW + 0.04, M.dark, bevel=0.004)

    def build(self):
        """Join all the solids in one mesh object, named like the part."""
        bpy.ops.object.select_all(action="DESELECT")
        for o in self.objects:
            o.select_set(True)
        bpy.context.view_layer.objects.active = self.objects[0]
        bpy.ops.object.convert(target="MESH")     # applies the modifiers
        bpy.ops.object.join()
        obj = bpy.context.active_object
        obj.name = self.name
        obj.data.name = self.name
        return obj


def fixture_solids(p, M, z0=0.0, depth=0.04):
    """A base point: the plate where a gripper latches. z0 = height of the face that the gripper touches."""
    p.cyl("z", 0.30, z0 - depth, z0 + 0.020, M.orange, bevel=0.004)
    p.cyl("z", 0.262, z0 - depth, z0 + 0.024, M.metal, bevel=0.004)
    p.cyl("z", 0.06, z0, z0 + 0.05, M.dark, bevel=0.004)


# ---------------------------------------------------------------------------- the parts
def gripper(M):
    """Body 0: from the latching face (z = 0, looking down) to the roll joint (z = A)."""
    p = Part("gripper")
    p.cyl("z", 0.25, 0.0, 0.05, M.metal)                                   # latching ring
    for k in range(4):                                                      # guide petals
        p.box((0.235, -0.05, 0.0), (0.285, 0.05, 0.10), M.metal, bevel=0.008, turn=rot("Z", 45 + 90 * k))
    p.cyl("z", 0.215, 0.05, 0.25, M.white)
    p.cyl("z", 0.221, 0.11, 0.16, M.gold, bevel=0)
    p.cyl("z", 0.185, 0.25, A - GAP / 2, M.dark, bevel=0)                  # fixed side of the roll joint
    p.box((-0.07, -0.34, 0.10), (0.07, -0.19, 0.23), M.white)              # camera and light unit
    p.cyl("z", 0.038, 0.075, 0.105, M.black, at=(-0.03, -0.285), verts=24, bevel=0.004)
    p.cyl("z", 0.02, 0.085, 0.105, M.gold, at=(0.04, -0.285), verts=16, bevel=0)
    return p.build()


def wrist_roll(M):
    """Body 1: turned by the roll joint (z = 0), carries the negative half of the yaw joint (z = B)."""
    p = Part("wrist_roll")
    p.cyl("z", 0.185, GAP / 2, 0.03, M.dark, bevel=0)
    p.cyl("z", 0.205, 0.03, 0.24, M.white)
    p.cyl("z", 0.211, 0.10, 0.15, M.gold, bevel=0)
    p.box((-0.15, -0.20, 0.20), (0.15, -0.03, B), M.white)                 # neck
    p.housing_half(M, "y", -1, B)
    return p.build()


def wrist_yaw(M):
    """Body 2: positive half of the yaw joint (z = 0) and positive half of the pitch joint (z = C)."""
    p = Part("wrist_yaw")
    p.housing_half(M, "y", +1, 0.0)
    p.housing_half(M, "x", +1, C)
    p.box((-0.14, 0.03, 0.0), (0.20, 0.20, 0.28), M.white)                 # bracket in two pieces
    p.box((0.03, -0.14, 0.22), (0.20, 0.19, C), M.white)
    return p.build()


def limb(M):
    """Body 3: negative half of the pitch joint (z = 0) and of the elbow (z = L), tube in between."""
    p = Part("limb")
    p.housing_half(M, "x", -1, 0.0)
    p.housing_half(M, "x", -1, L)
    p.cyl("z", RT, 0.05, L - 0.05, M.white, at=(XT, 0), bevel=0)
    for z0 in (0.13, L - 0.43):                                             # end fittings of the tube
        p.cyl("z", RT + 0.02, z0, z0 + 0.30, M.metal, at=(XT, 0))
    for z in (1.10, 2.15, 3.20):
        p.cyl("z", RT + 0.006, z - 0.05, z + 0.05, M.gold, at=(XT, 0), bevel=0)
    x_out = XT - RT                                                         # outer side of the tube
    p.box((x_out - 0.13, -0.13, 2.45), (x_out + 0.03, 0.13, 3.05), M.white)   # control computer
    p.box((x_out - 0.14, -0.10, 2.50), (x_out - 0.12, 0.10, 3.00), M.gold, bevel=0.004)
    p.box((XT - 0.06, -0.25, L - 0.90), (XT + 0.06, -0.08, L - 0.70), M.white)   # camera
    p.cyl("z", 0.035, L - 0.71, L - 0.67, M.black, at=(XT, -0.17), verts=24, bevel=0.004)
    p.cyl("z", 0.016, 0.30, L - 0.30, M.dark, at=(XT, RT + 0.012), verts=12, bevel=0)   # cable
    return p.build()


def module(M):
    """The station module, in the world frame (axis = x). It stays inside the cylinder of Station."""
    R = STATION_RADIUS
    half = STATION_LENGTH / 2
    p = Part("module")
    p.cyl("x", R, -half + 0.6, half - 0.6, M.hull, verts=96, bevel=0)
    p.cyl("x", R, half - 0.6, half - 0.03, M.hull, r2=1.5, verts=96, bevel=0)     # conical ends
    p.cyl("x", 1.5, -half + 0.03, -half + 0.6, M.hull, r2=R, verts=96, bevel=0)
    p.cyl("x", 0.9, half - 0.035, half, M.dark, bevel=0.01)                 # hatches
    p.cyl("x", 0.9, -half, -half + 0.035, M.dark, bevel=0.01)
    x = -half + 1.3
    while x < half - 1.0:                                                   # ring frames
        p.cyl("x", R + 0.012, x - 0.04, x + 0.04, M.metal, verts=96, bevel=0)
        x += 1.3
    for k in range(8):                                                      # stringers
        p.box((-half + 0.7, -0.03, R - 0.02), (half - 0.7, 0.03, R + 0.010), M.metal, bevel=0,
              turn=rot("X", 22.5 + 45 * k))
    return p.build()


def fixture(M):
    p = Part("fixture")
    fixture_solids(p, M)
    return p.build()


def payload(M):
    """A box of PAYLOAD_SIZE with its frame on the bottom face; the gripper takes it from the top."""
    sx = PAYLOAD_SIZE[0] / 2    # half sizes along x and y
    sy = PAYLOAD_SIZE[1] / 2
    sz = PAYLOAD_SIZE[2]        # height
    t = 0.03                    # half thickness of a bar of the frame
    p = Part("payload")
    p.box((-sx + t, -sy + t, t), (sx - t, sy - t, sz - t), M.gold, bevel=0.01)
    # the 4 vertical bars
    for ex in (-1, 1):
        for ey in (-1, 1):
            cx = ex * (sx - t)
            cy = ey * (sy - t)
            p.box((cx - t, cy - t, 0), (cx + t, cy + t, sz), M.metal, bevel=0.006)
    # the 8 horizontal bars, at the bottom and at the top
    for z in (t, sz - t):
        for e in (-1, 1):
            p.box((-sx, e * (sy - t) - t, z - t), (sx, e * (sy - t) + t, z + t), M.metal, bevel=0.006)
            p.box((e * (sx - t) - t, -sy, z - t), (e * (sx - t) + t, sy, z + t), M.metal, bevel=0.006)
    fixture_solids(p, M, z0=sz, depth=0.05)
    p.box((-0.30, -sy + t - 0.012, 0.22), (0.30, -sy + t + 0.01, 0.58), M.white, bevel=0.004)   # label
    p.box((-0.30, -sy + t - 0.016, 0.27), (0.30, -sy + t, 0.35), M.blue, bevel=0)
    return p.build()


# ---------------------------------------------------------------------------- export and preview
def export(obj):
    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    path = os.path.join(OUT, obj.name + ".glb")
    bpy.ops.export_scene.gltf(filepath=path, export_format="GLB", use_selection=True,
                              export_yup=False, export_apply=True)
    print(f"exported {path}  ({len(obj.data.polygons)} faces)")


def assemble(parts, q_deg):
    """Puts copies of the parts together as the arm in the posture q (same kinematics as EraArm)."""
    names = ["gripper", "wrist_roll", "wrist_yaw", "limb", "limb", "wrist_yaw", "wrist_roll", "gripper"]
    lengths = [A, B, C, L, L, C, B, A]
    axes = ["Z", "Y", "X", "X", "X", "Y", "Z"]
    T = Matrix.Identity(4)
    for i in range(len(names)):
        if i > 0:
            T = T @ Matrix.Translation((0, 0, lengths[i - 1])) @ rot(axes[i - 1], q_deg[i - 1])
        obj = parts[names[i]].copy()
        bpy.context.collection.objects.link(obj)
        obj.name = f"arm {i} {names[i]}"
        # the second half of the arm: the same parts, turned and attached by their other end
        if i >= 4:
            flip = Matrix.Translation((0, 0, lengths[i])) @ rot("Y", 180)
        else:
            flip = Matrix.Identity(4)
        obj.matrix_world = T @ flip
    # the other parts beside the arm; the originals of the arm parts are hidden
    parts["fixture"].location = (1.5, 0, 0)
    parts["payload"].location = (3.0, 0, 0)
    parts["module"].location = (0, 8, 0)
    for name in ("gripper", "wrist_roll", "wrist_yaw", "limb"):
        parts[name].hide_render = True
        parts[name].hide_set(True)


def preview(folder):
    """Three pictures of the parts: a wrist, the whole arm, the payload."""
    scene = bpy.context.scene
    scene.render.resolution_x = 1100
    scene.render.resolution_y = 800
    world = bpy.data.worlds.new("grey")
    world.use_nodes = True
    world.node_tree.nodes["Background"].inputs[0].default_value = (0.25, 0.26, 0.28, 1)
    scene.world = world
    sun = bpy.data.objects.new("sun", bpy.data.lights.new("sun", "SUN"))
    sun.data.energy = 4
    sun.rotation_euler = (math.radians(50), 0, math.radians(30))
    scene.collection.objects.link(sun)
    cam = bpy.data.objects.new("camera", bpy.data.cameras.new("camera"))
    scene.collection.objects.link(cam)
    scene.camera = cam
    views = {                         # name: (eye, target)
        "wrist": ((1.6, -2.2, 1.6), (0, 0, 0.8)),
        "arm": ((6.5, -9.0, 4.0), (1.0, 0, 2.6)),
        "payload": ((4.6, -2.6, 1.8), (2.4, 0, 0.4)),
    }
    for name in views:
        eye, target = views[name]
        cam.location = eye
        cam.rotation_euler = (Vector(target) - Vector(eye)).to_track_quat("-Z", "Y").to_euler()
        scene.render.filepath = os.path.join(folder, f"preview_{name}.png")
        bpy.ops.render.render(write_still=True)


def main():
    # the arguments after "--" are for this script, the ones before are for Blender
    args = []
    if "--" in sys.argv:
        args = sys.argv[sys.argv.index("--") + 1:]
    bpy.ops.wm.read_factory_settings(use_empty=True)
    os.makedirs(OUT, exist_ok=True)
    M = Materials()
    parts = {}
    for make in (gripper, wrist_roll, wrist_yaw, limb, module, fixture, payload):
        obj = make(M)
        parts[obj.name] = obj
        export(obj)
    assemble(parts, q_deg=[20, 25, 50, -100, 50, -25, 0])
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(HERE, "era_arm.blend"))
    if "--preview" in args:
        preview(args[args.index("--preview") + 1])


main()
