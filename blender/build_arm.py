"""
3D parts of the ERA-like arm, made to look like the real European Robotic Arm (from photos and
drawings of ESA). Vibe-coded with AI, outside the course: the parts are only drawn, the control
does not use them.

Run it with Blender, not with the Python of the project:

    /Applications/Blender.app/Contents/MacOS/Blender -b --python blender/build_arm.py
    ... --python blender/build_arm.py -- --preview some/folder    # also renders some pictures

It writes one .glb file per part into ../meshes: gripper, wrist_roll, wrist_yaw, limb, elbow.
Every part is in meters, in the frame of its body (see era_arm.py): the origin is on the joint
that moves the body and z goes along the body. The second half of the arm uses the same parts,
turned by half a turn about y.

How the real arm is made, and how it is copied here:
- every joint is one drum, and the two bodies that it connects are fixed on its two sides;
- the two limbs are side by side along the axis of the elbow (so they can fold flat): each limb
  is beside its drums, on the -x side, and holds them with a knuckle (a thick plate with a round
  end around the joint axis);
- the elbow drum is a part of its own (elbow.glb), drawn with one limb only: it is round and the
  same on both sides, so it looks the same whichever limb carries it, also after a change of base;
- near both ends a limb has a box (electronics, with a radiator and a handrail), in the middle a
  thin tube under a white blanket, with handrails, a dark band and a camera and lighting unit;
- the end effector is a box with a radiator, handrails and a camera and lighting unit, above the
  round latching interface.
The lengths between the joints are the ones of the model (A, B, C, L): the parts are made to fit
them. The roll joint turns about z, so the two parts can meet anywhere along z: the box of the
end effector goes above the roll joint (up to EE_TOP), as on the real arm.
"""

# region AI-generated, outside the course: 3D meshes of the arm, built in Blender

import math
import os
import sys

import bmesh
import bpy
from mathutils import Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.normpath(os.path.join(HERE, "..", "meshes"))

# Lengths between the joints [m]: keep them equal to era_arm.py
A = 0.3    # latching face of the gripper -> roll joint
B = 0.5    # roll joint -> yaw joint
C = 0.5    # yaw joint -> pitch joint
L = 4.3    # pitch joint -> elbow

# Sizes of the parts [m]
DRUM_W = 0.15       # the elbow and pitch drums go from -DRUM_W to +DRUM_W along their axis (x)
BOX_X = 0.17        # half sizes of the boxes at the ends of a limb
BOX_Y = 0.19
XT = -0.185         # a limb is beside its drums, on the -x side: its boxes go from x = -0.355
                    # to -0.015, the knuckle that holds the drum from x = -0.355 to -DRUM_W
KNUCKLE_X = XT - BOX_X      # outer side of the knuckles
ELBOW_R = 0.20      # radius of the elbow drum
PITCH_R = 0.17      # radius of the pitch drums
KNUCKLE_R = 0.19    # radius of the round end of a knuckle
YAW_R = 0.15        # radius of the yaw drums
YAW_W = 0.13        # the yaw drums go from -YAW_W to +YAW_W along their axis (y)
YAW_LUG = 0.10      # thickness of the plate of the wrist on the side of the yaw drum
RT = 0.105          # radius of the tube of a limb
EE = 0.26           # half size of the box of the end effector
EE_TOP = 0.56       # top of the box of the end effector (the roll joint meets it there)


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
        self.blanket = material("blanket", (0.84, 0.83, 0.78), 0.0, 0.8)
        self.seam = material("blanket seam", (0.66, 0.66, 0.63), 0.0, 0.8)
        self.joint = material("joint", (0.74, 0.75, 0.76), 0.3, 0.45)
        self.metal = material("aluminium", (0.55, 0.57, 0.60), 0.6, 0.35)
        self.gold = material("handrail gold", (0.86, 0.60, 0.13), 0.6, 0.35)
        self.radiator = material("radiator", (0.78, 0.81, 0.86), 0.7, 0.25)
        self.dark = material("dark", (0.05, 0.05, 0.06), 0.2, 0.5)
        self.band = material("band", (0.16, 0.16, 0.18), 0.1, 0.6)
        self.lens = material("lens", (0.005, 0.005, 0.008), 0.0, 0.08)
        self.lamp = material("lamp", (1.0, 0.97, 0.88), 0.0, 0.2)


# ---------------------------------------------------------------------------- modelling helpers
def rot(axis, deg):
    """4 x 4 rotation of `deg` degrees about the axis "X", "Y" or "Z"."""
    return Matrix.Rotation(math.radians(deg), 4, axis)


def frame(origin, normal, along):
    """4 x 4 frame at `origin`, with z along `normal` and x along `along` (perpendicular to it)."""
    z = Vector(normal).normalized()
    x = Vector(along).normalized()
    y = z.cross(x)
    m = Matrix((x, y, z)).transposed().to_4x4()
    m.translation = Vector(origin)
    return m


class Part:
    """A rigid body made of simple solids, joined in one object at the end."""

    def __init__(self, name):
        self.name = name
        self.objects = []

    def _add(self, mat, bevel, turn=None):
        """Finish the solid just created: move it, give it a material, round its edges."""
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

    def frustum(self, z0, z1, half0, half1, mat, at=(0.0, 0.0), bevel=0.0):
        """Box that tapers along z: half sizes (x, y) half0 at z0 and half1 at z1."""
        verts = []
        for z, (hx, hy) in ((z0, half0), (z1, half1)):
            verts.append((at[0] - hx, at[1] - hy, z))
            verts.append((at[0] + hx, at[1] - hy, z))
            verts.append((at[0] + hx, at[1] + hy, z))
            verts.append((at[0] - hx, at[1] + hy, z))
        faces = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
        me = bpy.data.meshes.new("frustum")
        me.from_pydata(verts, [], faces)
        bm = bmesh.new()
        bm.from_mesh(me)
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)    # outwards, whatever the order of z0, z1
        bm.to_mesh(me)
        bm.free()
        obj = bpy.data.objects.new("frustum", me)
        bpy.context.collection.objects.link(obj)
        bpy.ops.object.select_all(action="DESELECT")
        obj.select_set(True)
        bpy.context.view_layer.objects.active = obj
        self._add(mat, bevel)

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


# ---------------------------------------------------------------------------- details
# Each detail is modelled on a surface z = 0 (z = out of the surface) and put in place by `place`.
def radiator(p, M, place, w, h, nu, nv):
    """Radiator: a dark plate w x h (w along x) with nu x nv silver tiles."""
    p.box((-w / 2, -h / 2, -0.004), (w / 2, h / 2, 0.006), M.dark, bevel=0, turn=place)
    gap = 0.014
    tw = (w - gap * (nu + 1)) / nu
    th = (h - gap * (nv + 1)) / nv
    for i in range(nu):
        for j in range(nv):
            x0 = -w / 2 + gap + i * (tw + gap)
            y0 = -h / 2 + gap + j * (th + gap)
            p.box((x0, y0, 0.004), (x0 + tw, y0 + th, 0.012), M.radiator, bevel=0, turn=place)


def handrail(p, M, place, length, height=0.08, t=0.028):
    """Gold handrail along x: a bar `height` above the surface, on two posts."""
    p.box((-length / 2, -t / 2, height - t), (length / 2, t / 2, height), M.gold, bevel=0.006, turn=place)
    for e in (-1, 1):
        x = e * (length / 2 - t / 2)
        p.box((x - t / 2, -t / 2, 0.0), (x + t / 2, t / 2, height), M.gold, bevel=0.006, turn=place)


def camera_unit(p, M, place):
    """Camera and lighting unit on a short bracket, looking along x, with a handrail on top."""
    p.box((-0.06, -0.06, -0.01), (0.06, 0.06, 0.05), M.metal, bevel=0.005, turn=place)    # bracket
    p.box((-0.15, -0.12, 0.05), (0.15, 0.12, 0.25), M.blanket, bevel=0.015, turn=place)   # body
    p.cyl("x", 0.058, 0.145, 0.165, M.dark, at=(-0.045, 0.15), verts=32, bevel=0.004, turn=place)
    p.cyl("x", 0.042, 0.16, 0.172, M.lens, at=(-0.045, 0.15), verts=32, bevel=0.003, turn=place)
    p.box((0.145, 0.025, 0.10), (0.162, 0.10, 0.20), M.lamp, bevel=0.003, turn=place)     # light
    handrail(p, M, place @ Matrix.Translation((0, 0, 0.25)), 0.22, height=0.06)


# ---------------------------------------------------------------------------- the parts
def gripper(M):
    """Body 0, the end effector: latching face at z = 0 (looking down), box up to EE_TOP."""
    p = Part("gripper")
    # latching interface: ring, gold rim, dark centre, four guide petals
    p.cyl("z", 0.20, 0.0, 0.13, M.metal, verts=64)
    p.cyl("z", 0.207, 0.0, 0.03, M.gold, verts=64, bevel=0.004)
    p.cyl("z", 0.15, -0.004, 0.002, M.dark, verts=64, bevel=0)
    for k in range(4):
        p.box((0.165, -0.035, -0.02), (0.215, 0.035, 0.08), M.metal, bevel=0.008, turn=rot("Z", 45 + 90 * k))
    # the box, with a radiator, two handrails and the camera and lighting unit (looking down)
    p.box((-EE, -EE, 0.12), (EE, EE, EE_TOP), M.blanket, bevel=0.025)
    radiator(p, M, frame((EE, 0, 0.34), (1, 0, 0), (0, 1, 0)), 0.40, 0.33, 3, 3)
    for e in (-1, 1):
        handrail(p, M, frame((0, e * EE, 0.34), (0, e, 0), (0, 0, 1)), 0.34)
    camera_unit(p, M, frame((-EE, 0, 0.31), (-1, 0, 0), (0, 0, -1)))
    # fixed side of the roll joint
    p.cyl("z", 0.19, EE_TOP - 0.01, EE_TOP + 0.05, M.joint, verts=64)
    return p.build()


def wrist_roll(M):
    """Body 1: turning side of the roll joint, a neck, the yaw drum (axis y, at z = B)."""
    p = Part("wrist_roll")
    z0 = EE_TOP + 0.05 - A          # where it meets the end effector, in this frame
    p.cyl("z", 0.183, z0 - 0.004, z0 + 0.008, M.dark, verts=64, bevel=0)     # seam of the joint
    p.cyl("z", 0.175, z0, z0 + 0.09, M.joint, verts=64)
    p.box((-0.13, -0.115, z0 + 0.06), (0.13, 0.115, B), M.blanket, bevel=0.02)
    p.cyl("y", YAW_R, -YAW_W, YAW_W, M.joint, at=(0, B), verts=64)
    p.cyl("y", 0.10, -YAW_W - 0.025, -YAW_W, M.metal, at=(0, B), verts=48)   # cap
    p.cyl("y", 0.05, -YAW_W - 0.035, -YAW_W - 0.02, M.joint, at=(0, B), verts=32, bevel=0.004)
    return p.build()


def wrist_yaw(M):
    """Body 2: plate on the +y side of the yaw drum, up to the pitch drum (axis x, at z = C)."""
    p = Part("wrist_yaw")
    y0 = YAW_W
    y1 = YAW_W + YAW_LUG
    p.cyl("y", YAW_R, y0, y1, M.joint, at=(0, 0), verts=64)                  # on the yaw drum
    p.box((-0.12, y0 + 0.003, 0.0), (0.12, y1 - 0.003, C), M.blanket, bevel=0.015)   # plate
    p.cyl("y", 0.09, y1, y1 + 0.02, M.metal, at=(0, 0), verts=48)            # cap of the yaw joint
    handrail(p, M, frame((0, y1, C / 2 + 0.03), (0, 1, 0), (0, 0, 1)), 0.22, height=0.06)
    p.cyl("x", PITCH_R, -DRUM_W, DRUM_W, M.joint, at=(0, C), verts=64)       # pitch drum
    p.cyl("x", PITCH_R + 0.005, -0.015, 0.015, M.seam, at=(0, C), verts=64, bevel=0)
    p.cyl("x", 0.11, DRUM_W, DRUM_W + 0.025, M.metal, at=(0, C), verts=48)   # cap (the limb is on -x)
    p.cyl("x", 0.05, DRUM_W + 0.025, DRUM_W + 0.04, M.joint, at=(0, C), verts=32, bevel=0.004)
    return p.build()


def limb_end(p, M, z_joint, sign):
    """One end of a limb: the knuckle on the -x side of the drum at z_joint, then the box.

    sign = +1 at the pitch end (the limb goes up from there), -1 at the elbow end.
    """
    # knuckle: a thick plate with a round end around the joint axis, and a cap outside
    x0 = KNUCKLE_X
    x1 = -DRUM_W
    p.cyl("x", KNUCKLE_R, x0, x1, M.joint, at=(0, z_joint), verts=64)
    z_a = z_joint
    z_b = z_joint + sign * 0.34
    p.box((x0 + 0.003, -KNUCKLE_R + 0.003, min(z_a, z_b)), (x1 - 0.003, KNUCKLE_R - 0.003, max(z_a, z_b)),
          M.blanket, bevel=0.012)
    p.cyl("x", 0.11, x0 - 0.022, x0, M.metal, at=(0, z_joint), verts=48)
    p.cyl("x", 0.05, x0 - 0.035, x0 - 0.02, M.joint, at=(0, z_joint), verts=32, bevel=0.004)
    # the box, from 0.30 to 1.18 m from the joint, then it tapers to the tube
    z_a = z_joint + sign * 0.30
    z_b = z_joint + sign * 1.18
    lo = min(z_a, z_b)
    hi = max(z_a, z_b)
    mid = (lo + hi) / 2
    p.box((XT - BOX_X, -BOX_Y, lo), (XT + BOX_X, BOX_Y, hi), M.blanket, bevel=0.022)
    p.frustum(z_b - sign * 0.01, z_b + sign * 0.15, (BOX_X - 0.025, BOX_Y - 0.025), (RT + 0.02, RT + 0.02),
              M.blanket, at=(XT, 0))
    radiator(p, M, frame((XT, BOX_Y, mid), (0, 1, 0), (0, 0, 1)), hi - lo - 0.18, 2 * BOX_X - 0.08, 3, 2)
    for side in (-1, 1):
        radiator(p, M, frame((XT + side * BOX_X, 0, mid), (side, 0, 0), (0, 0, 1)), hi - lo - 0.30,
                 2 * BOX_Y - 0.12, 2, 2)
    handrail(p, M, frame((XT, -BOX_Y, mid), (0, -1, 0), (0, 0, 1)), hi - lo - 0.26)


def limb(M):
    """Body 3: from the pitch drum (z = 0) to the elbow (z = L), beside the drums (x = XT)."""
    p = Part("limb")
    limb_end(p, M, 0.0, +1)
    limb_end(p, M, L, -1)
    # the tube, under a white blanket
    z_lo = 1.30
    z_hi = L - 1.30
    p.cyl("z", RT, z_lo - 0.03, z_hi + 0.03, M.blanket, at=(XT, 0), verts=40, bevel=0)
    for z in (z_lo, z_hi - 0.10):                                            # end fittings
        p.cyl("z", RT + 0.02, z, z + 0.10, M.metal, at=(XT, 0), verts=40)
    z = z_lo + 0.35
    while z < z_hi - 0.3:                                                    # seams of the blanket
        p.cyl("z", RT + 0.004, z, z + 0.016, M.seam, at=(XT, 0), verts=40, bevel=0)
        z += 0.42
    p.cyl("z", RT + 0.007, 2.02, 2.16, M.band, at=(XT, 0), verts=40, bevel=0)  # dark band
    for zc in (1.60, 2.42):
        handrail(p, M, frame((XT, -RT, zc), (0, -1, 0), (0, 0, 1)), 0.44, height=0.09)
    # camera and lighting unit, on the outer side, looking towards the wrist
    camera_unit(p, M, frame((XT - RT, 0, L - 1.62), (-1, 0, 0), (0, 0, -1)))
    return p.build()


def elbow(M):
    """The elbow drum, axis x, centred on the joint, with two rings (the same on both sides)."""
    p = Part("elbow")
    p.cyl("x", ELBOW_R, -DRUM_W, DRUM_W, M.joint, verts=64)
    for x in (-0.085, 0.085):
        p.cyl("x", ELBOW_R + 0.006, x - 0.012, x + 0.012, M.metal, verts=64, bevel=0)
    p.cyl("x", ELBOW_R + 0.004, -0.02, 0.02, M.seam, verts=64, bevel=0)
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
        if i == 3:    # the elbow drum goes with the first limb
            drum = parts["elbow"].copy()
            bpy.context.collection.objects.link(drum)
            drum.matrix_world = T @ Matrix.Translation((0, 0, L))
    for name in parts:
        parts[name].hide_render = True
        parts[name].hide_set(True)


def preview(folder, views):
    """Pictures of the assembled arm: views = {name: (eye, target, lens in mm)}."""
    scene = bpy.context.scene
    try:
        scene.render.engine = "BLENDER_EEVEE"
    except Exception:
        pass
    scene.render.resolution_x = 1000
    scene.render.resolution_y = 750
    world = bpy.data.worlds.new("space")
    world.use_nodes = True
    world.node_tree.nodes["Background"].inputs[0].default_value = (0.05, 0.09, 0.13, 1)
    world.node_tree.nodes["Background"].inputs[1].default_value = 3.0
    scene.world = world
    sun = bpy.data.objects.new("sun", bpy.data.lights.new("sun", "SUN"))
    sun.data.energy = 4
    sun.rotation_euler = (math.radians(55), 0, math.radians(35))
    scene.collection.objects.link(sun)
    fill = bpy.data.objects.new("fill", bpy.data.lights.new("fill", "SUN"))
    fill.data.energy = 1.2
    fill.rotation_euler = (math.radians(70), 0, math.radians(-140))
    scene.collection.objects.link(fill)
    cam = bpy.data.objects.new("camera", bpy.data.cameras.new("camera"))
    scene.collection.objects.link(cam)
    scene.camera = cam
    for name in views:
        eye, target, lens = views[name]
        cam.location = eye
        cam.data.lens = lens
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
    for make in (gripper, wrist_roll, wrist_yaw, limb, elbow):
        obj = make(M)
        parts[obj.name] = obj
        export(obj)
    if "--preview" in args:
        # posture of a step of the walk: the arm is an upside-down V, both grippers look down
        assemble(parts, q_deg=[0, 0, 20, 140, 20, 0, 0])
        elbow_at = (0, -1.471, 5.341)
        free_wrist = (0, -2.94, 0.8)
        views = {
            "arm": ((10.5, -8.5, 4.5), (0, -1.47, 2.7), 50),
            "side": ((13.0, -1.47, 2.7), (0, -1.47, 2.7), 50),
            "elbow": ((1.6, -0.2, 6.0), elbow_at, 50),
            "wrist": ((2.0, 1.4, 1.5), (0, 0, 0.75), 50),
            "free_wrist": ((-2.0, -4.6, 1.6), free_wrist, 50),
        }
        preview(args[args.index("--preview") + 1], views)


main()

# endregion
