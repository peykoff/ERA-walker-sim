"""
Converts a 3D model of the International Space Station (ISS_stationary.usdz) into
../meshes/iss.glb, the backdrop that the Swift viewer shows with --iss.

Run it with Blender, not with the Python of the project:

    /Applications/Blender.app/Contents/MacOS/Blender -b --python blender/build_iss.py -- path/to/ISS_stationary.usdz
    ... -- path/to/ISS_stationary.usdz --preview some/folder    # also renders two pictures

What it does:

1. Imports the model. It is the station of 2019: Nauka (the module of ERA, launched in 2021)
   is not there, and its port (the one of Zvezda that looks at the Earth) is still taken by Pirs.
2. Removes Pirs, as it was done in orbit in 2021 to make room for Nauka.
3. Brings the model to real size. It comes in its own units (3.0 from tip to tip of the truss).
4. Moves it into the frame of our module (era/station.py), placed where Nauka is: docked to
   that port of Zvezda and pointing to the Earth. Our module is not in the file: the viewer
   draws it as before, and it lands under the port.
5. Adds a short docking collar between the port and our module. Without it the wide end of
   our module would go into the hull of Zvezda (the real Nauka has a narrow neck there).
"""

import math
import os
import sys

import bpy
from mathutils import Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.normpath(os.path.join(HERE, "..", "meshes", "iss.glb"))

# ---- size of the model
# The truss of the real station is 108.5 m from tip to tip, in the file it is 3.0 units.
# Check: with this number Zarya comes out 12.8 m long and 4.1 m wide (real: 12.6 and 4.1 m).
METERS_PER_UNIT = 108.5 / 3.0

# ---- where things are in the file [units]: x = port side, y = aft, z = away from the Earth
PIRS = "_3_Pirs_Docking_Compartment__DC__and_Airlock"
PORT = Vector((0.0, 0.535, -0.0114))     # the port of Zvezda where Pirs was (and Nauka is)

# ---- our module (keep equal to era/station.py and to era/viewer.py)
STATION_RADIUS = 2.1
STATION_LENGTH = 13.0
# Axes of the module frame written in the axes of the file: the module x axis (its length)
# points to the Earth, its z axis (fixtures at phi = 90) aft, its y axis (phi = 0) starboard.
MODULE_AXES = Matrix(((0, -1, 0), (0, 0, 1), (-1, 0, 0)))
# [m] docking collar between the port and our module
COLLAR_LENGTH = 0.6
COLLAR_RADIUS = 0.9


def module_frame_in_station():
    """Pose of the frame of our module in the frame of the file, in meters."""
    center = PORT * METERS_PER_UNIT + Vector((0, 0, -COLLAR_LENGTH - STATION_LENGTH / 2))
    return Matrix.Translation(center) @ MODULE_AXES.to_4x4()


def remove_tree(obj):
    """Delete an object and all its children."""
    for child in list(obj.children):
        remove_tree(child)
    bpy.data.objects.remove(obj, do_unlink=True)


def load(path):
    """Import the model, remove Pirs, scale it to meters and move it into the frame of our module."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.wm.usd_import(filepath=path)
    remove_tree(bpy.data.objects[PIRS])
    to_module = module_frame_in_station().inverted() @ Matrix.Scale(METERS_PER_UNIT, 4)
    for obj in bpy.context.scene.objects:
        if obj.parent is None:    # the children follow their parent
            obj.matrix_world = to_module @ obj.matrix_world
    bpy.context.view_layer.update()


def add_collar():
    """A plain cylinder from the port to the end of our module (module frame: along x)."""
    x = -STATION_LENGTH / 2 - COLLAR_LENGTH / 2
    bpy.ops.mesh.primitive_cylinder_add(vertices=48, radius=COLLAR_RADIUS, depth=COLLAR_LENGTH,
                                        location=(x, 0, 0), rotation=(0, math.pi / 2, 0))
    collar = bpy.context.object
    collar.name = "docking_collar"
    metal = bpy.data.materials.new("collar_metal")
    metal.use_nodes = True
    shader = metal.node_tree.nodes["Principled BSDF"]
    shader.inputs["Base Color"].default_value = (0.55, 0.56, 0.58, 1)
    shader.inputs["Metallic"].default_value = 0.6
    shader.inputs["Roughness"].default_value = 0.5
    collar.data.materials.append(metal)


def mesh_objects():
    """All the mesh objects of the scene."""
    meshes = []
    for obj in bpy.context.scene.objects:
        if obj.type == "MESH":
            meshes.append(obj)
    return meshes


def export():
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    bpy.ops.export_scene.gltf(filepath=OUT, export_format="GLB", export_yup=False, export_apply=True)
    size_mb = os.path.getsize(OUT) / 1e6
    print(f"exported {OUT}: {len(mesh_objects())} meshes, {size_mb:.1f} MB")


def save_points(path):
    """Writes the vertices of the station (module frame, meters), to check distances from the arm."""
    import numpy as np
    points = []
    for obj in mesh_objects():
        for vertex in obj.data.vertices:
            points.append(obj.matrix_world @ vertex.co)
    np.save(path, np.array(points, dtype=np.float32))
    print(f"saved {len(points)} points in {path}")


def preview(folder):
    """Two pictures of the station with a plain cylinder in the place of our module."""
    scene = bpy.context.scene
    bpy.ops.mesh.primitive_cylinder_add(radius=STATION_RADIUS, depth=STATION_LENGTH, rotation=(0, math.pi / 2, 0))
    paint = bpy.data.materials.new("module")
    paint.diffuse_color = (0.9, 0.35, 0.1, 1)
    bpy.context.object.data.materials.append(paint)
    scene.render.resolution_x = 1100
    scene.render.resolution_y = 800
    world = bpy.data.worlds.new("grey")
    world.use_nodes = True
    world.node_tree.nodes["Background"].inputs[0].default_value = (0.25, 0.26, 0.28, 1)
    scene.world = world
    sun = bpy.data.objects.new("sun", bpy.data.lights.new("sun", "SUN"))
    sun.data.energy = 4
    sun.rotation_euler = (math.radians(120), 0, math.radians(200))
    scene.collection.objects.link(sun)
    cam = bpy.data.objects.new("camera", bpy.data.cameras.new("camera"))
    cam.data.clip_end = 1000
    scene.collection.objects.link(cam)
    scene.camera = cam
    views = {                         # name: (eye, target)
        "module": ((6, -26, 26), (-4, 0, 0)),
        "station": ((60, -45, 75), (-10, 5, -15)),
    }
    for name in views:
        eye, target = views[name]
        cam.location = eye
        cam.rotation_euler = (Vector(target) - Vector(eye)).to_track_quat("-Z", "Y").to_euler()
        scene.render.filepath = os.path.join(folder, f"iss_{name}.png")
        bpy.ops.render.render(write_still=True)


def main():
    # the arguments after "--" are for this script, the ones before are for Blender
    args = []
    if "--" in sys.argv:
        args = sys.argv[sys.argv.index("--") + 1:]
    if len(args) == 0 or args[0].startswith("--"):
        raise SystemExit("give the path of ISS_stationary.usdz after --")
    load(args[0])
    add_collar()
    export()
    if "--points" in args:
        save_points(args[args.index("--points") + 1])
    if "--preview" in args:
        preview(args[args.index("--preview") + 1])


main()
