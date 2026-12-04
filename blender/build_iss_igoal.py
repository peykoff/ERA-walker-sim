"""
Converts the 3D model of the International Space Station made by NASA IGOAL
("International Space Station (ISS) (D) (IGOAL).glb", NASA 3D Resources) into
../meshes/iss.glb, the station that the Swift scene draws around the module.
Vibe-coded with AI, outside the course: the station is only drawn, the control does not use it.

Run it with Blender, not with the Python of the project:

    /Applications/Blender.app/Contents/MacOS/Blender -b --python blender/build_iss_igoal.py -- path/to/model.glb
    ... -- path/to/model.glb --preview some/folder    # also renders two pictures

What it does:

1. Imports the model. It is in meters and it has Nauka, the module of ERA (material "MLM").
2. Makes it lighter for Swift: fewer triangles on the parts far from Nauka (the truss above
   all), textures at most 1024 pixels, and no Draco compression (Swift cannot read it).
3. Moves it into the frame of our module (era/model/station.py), centered on the main body of
   Nauka (10 m long, 2.9 to 4.1 m wide): its axis along x, its center at the origin, Zvezda on
   the -x side and the Earth on the +x side. The rest of the station is behind it (-y) and the
   truss stands up (z).
4. Removes Nauka, to put our module in its place: our cylinder (13 m long, 4.2 m wide) goes
   from the nadir port of Zvezda to Prichal, as the whole Nauka with its ports. Removed: all of
   "MLM" (hull, solar panels, radiators and the ERA of the model, folded on it) and the parts of
   other materials mounted on its hull (the airlock and the radiator moved there from Rassvet,
   handrails, antennas), which would float around or inside our module.
"""

# region AI-generated, outside the course: ISS model for Swift, converted in Blender

import os
import sys

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.normpath(os.path.join(HERE, "..", "meshes", "iss.glb"))

# ---- the main body of Nauka in the model, as Blender imports it [m] (z up, away from the Earth)
# Measured on the vertices of the material "MLM": its axis is along z, it is 10.05 m long.
NAUKA_AXIS = Vector((-23.699, 0.002))       # x, y of its axis
NAUKA_TOP = -6.259                           # z of its end on the side of Zvezda
NAUKA_BOTTOM = -16.312                       # z of its end on the side of the Earth (Prichal)

# ---- what is removed with Nauka, in the module frame [m]: the parts of the other materials all
# inside this region (between the ends of Nauka, near its axis). Zvezda (x < -5.6, its nadir
# port at -6.5) and Prichal (x > 6.9) go past it, so they stay.
NAUKA_REGION_X = (-5.6, 6.7)
NAUKA_REGION_RADIUS = 7.0

# Axes of the model written in the module frame (module = MODULE_AXES @ model): the model z
# (to Zvezda) becomes -x, the model x (the rest of the station) becomes -y, the model y
# (the truss) becomes z.
MODULE_AXES = Matrix(((0, 0, -1), (-1, 0, 0), (0, 1, 0)))

# ---- lighter model
# Parts near Nauka keep all their triangles, the truss and the logistics carriers keep few
KEEP = ("Zvezda.SM", "Russian Docking Module", "Node.MRM1", "Node.MRM2", "Zarya")
FEW = {"Truss": 0.08, "ELC_Base": 0.08}
OTHERS = 0.25
MAX_TEXTURE = 1024


def model_to_module():
    """Transform from the model frame to the module frame (both in meters)."""
    center = Vector((NAUKA_AXIS.x, NAUKA_AXIS.y, (NAUKA_TOP + NAUKA_BOTTOM) / 2))
    return MODULE_AXES.to_4x4() @ Matrix.Translation(-center)


def material_of(obj):
    """Name of the material used by a mesh made of one material only."""
    if len(obj.data.polygons) == 0:
        return None
    slot = obj.material_slots[obj.data.polygons[0].material_index]
    if slot.material is None:
        return None
    return slot.material.name


def split_by_material(obj):
    """Split the single mesh of the model into one object per material."""
    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_all(action="SELECT")
    bpy.ops.mesh.separate(type="MATERIAL")
    bpy.ops.object.mode_set(mode="OBJECT")


def make_lighter():
    """Fewer triangles far from Nauka (applied when exporting) and smaller textures."""
    for obj in bpy.context.scene.objects:
        if obj.type != "MESH":
            continue
        name = material_of(obj)
        if name in KEEP:
            continue
        ratio = OTHERS
        if name in FEW:
            ratio = FEW[name]
        decimate = obj.modifiers.new("lighter", "DECIMATE")
        decimate.decimate_type = "COLLAPSE"
        decimate.ratio = ratio
    for image in bpy.data.images:
        width, height = image.size
        biggest = max(width, height)
        if biggest > MAX_TEXTURE:
            factor = MAX_TEXTURE / biggest
            image.scale(max(1, round(width * factor)), max(1, round(height * factor)))


def keep_used_attributes():
    """Remove the UV maps and vertex colors that no material uses (most of the size of the file).

    The textures use the first UV map and the materials the first vertex colors (multiplied by
    the base color). Returns True if those colors are all white, so they can be left out too.
    """
    white = True
    for obj in bpy.context.scene.objects:
        if obj.type != "MESH":
            continue
        mesh = obj.data
        while len(mesh.uv_layers) > 1:
            mesh.uv_layers.remove(mesh.uv_layers[-1])
        while len(mesh.color_attributes) > 1:
            mesh.color_attributes.remove(mesh.color_attributes[-1])
        if len(mesh.color_attributes) == 1:
            values = [0.0] * (len(mesh.color_attributes[0].data) * 4)
            mesh.color_attributes[0].data.foreach_get("color", values)
            if len(values) > 0 and min(values) < 0.99:
                white = False
    return white


def move_to_module_frame():
    """Bake the transform to the module frame into the vertices."""
    transform = model_to_module()
    bpy.ops.object.select_all(action="DESELECT")
    for obj in bpy.context.scene.objects:
        if obj.type == "MESH":
            obj.matrix_world = transform @ obj.matrix_world
            obj.select_set(True)
            bpy.context.view_layer.objects.active = obj
    bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)


def remove_nauka():
    """Delete Nauka (all of "MLM") and the parts mounted on it (see NAUKA_REGION_X).

    Works on the vertices in the module frame (after move_to_module_frame), before the lighter
    mesh is applied. Returns how many faces of other materials it deleted.
    """
    meshes = []
    for obj in bpy.context.scene.objects:
        if obj.type == "MESH":
            meshes.append(obj)
    removed = 0
    for obj in meshes:
        if material_of(obj) == "MLM":
            bpy.data.objects.remove(obj)
        else:
            removed = removed + remove_parts_on_nauka(obj.data)
    return removed


def remove_parts_on_nauka(mesh):
    """Delete the parts of a mesh all inside the region of Nauka. Returns how many faces."""
    co = np.empty(len(mesh.vertices) * 3)
    mesh.vertices.foreach_get("co", co)
    co = co.reshape(-1, 3)
    # the import splits a vertex where the texture has a seam: same place, same point
    unique, point = np.unique(np.round(co * 1000).astype(np.int64), axis=0, return_inverse=True)
    point = point.ravel()
    mesh.calc_loop_triangles()
    corners = np.empty(len(mesh.loop_triangles) * 3, dtype=np.int64)
    mesh.loop_triangles.foreach_get("vertices", corners)
    triangles = point[corners.reshape(-1, 3)]
    # parts = groups of points joined by triangles: every point takes the smallest label around it
    label = np.arange(len(unique))
    changed = True
    while changed:
        smallest = np.minimum(np.minimum(label[triangles[:, 0]], label[triangles[:, 1]]), label[triangles[:, 2]])
        new = label.copy()
        for k in range(3):
            np.minimum.at(new, triangles[:, k], smallest)
        new = new[new]
        changed = not np.array_equal(new, label)
        label = new
    position = np.zeros((len(unique), 3))
    position[point] = co
    parts = len(unique)
    low = np.full(parts, np.inf)        # smallest x of each part
    high = np.full(parts, -np.inf)      # largest x
    farthest = np.zeros(parts)          # largest distance from the axis
    np.minimum.at(low, label, position[:, 0])
    np.maximum.at(high, label, position[:, 0])
    np.maximum.at(farthest, label, np.hypot(position[:, 1], position[:, 2]))
    on_nauka = (low > NAUKA_REGION_X[0]) & (high < NAUKA_REGION_X[1]) & (farthest < NAUKA_REGION_RADIUS)
    polygons = set()
    triangle_part = label[triangles[:, 0]]
    for t in np.nonzero(on_nauka[triangle_part])[0]:
        polygons.add(mesh.loop_triangles[int(t)].polygon_index)
    if not polygons:
        return 0
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bm.faces.ensure_lookup_table()
    doomed = []
    for index in polygons:
        doomed.append(bm.faces[index])
    bmesh.ops.delete(bm, geom=doomed, context="FACES")
    bm.to_mesh(mesh)
    bm.free()
    return len(doomed)


def render_previews(folder):
    """Two pictures: from where the Swift camera looks, and the whole station."""
    scene = bpy.context.scene
    scene.render.engine = "BLENDER_WORKBENCH"
    scene.display.shading.light = "STUDIO"
    scene.display.shading.color_type = "TEXTURE"
    scene.render.resolution_x = 1200
    scene.render.resolution_y = 900
    camera_data = bpy.data.cameras.new("preview")
    camera_data.clip_end = 1000
    camera = bpy.data.objects.new("preview", camera_data)
    scene.collection.objects.link(camera)
    scene.camera = camera
    views = {
        "near": ((7.5, 12.0, 8.5), (0.0, 0.0, 3.0), 24),
        "far": ((70.0, 80.0, 45.0), (-10.0, -20.0, 0.0), 35),
    }
    for name in views:
        position, target, lens = views[name]
        camera.location = position
        camera.rotation_euler = (Vector(target) - Vector(position)).to_track_quat("-Z", "Y").to_euler()
        camera_data.lens = lens
        scene.render.filepath = os.path.join(folder, f"iss_{name}.png")
        bpy.ops.render.render(write_still=True)


def count_triangles():
    """Triangles of the exported model (decimation included)."""
    depsgraph = bpy.context.evaluated_depsgraph_get()
    total = 0
    for obj in bpy.context.scene.objects:
        if obj.type == "MESH":
            mesh = obj.evaluated_get(depsgraph).to_mesh()
            mesh.calc_loop_triangles()
            total = total + len(mesh.loop_triangles)
            obj.evaluated_get(depsgraph).to_mesh_clear()
    return total


def main():
    args = sys.argv[sys.argv.index("--") + 1:]
    source = args[0]
    preview = None
    if "--preview" in args:
        preview = args[args.index("--preview") + 1]

    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=source)
    meshes = []
    for obj in bpy.context.scene.objects:
        if obj.type == "MESH":
            meshes.append(obj)
    for obj in meshes:
        split_by_material(obj)
    make_lighter()
    white = keep_used_attributes()
    print("vertex colors all white:", white)
    move_to_module_frame()
    print("Nauka removed, and faces mounted on it:", remove_nauka())
    print("triangles", count_triangles())

    colors = "MATERIAL"
    if white:
        colors = "NONE"
    # glTF axes as Blender ones (z up): Swift reads the file that way
    bpy.ops.export_scene.gltf(filepath=OUT, export_format="GLB", export_yup=False, export_apply=True,
                              export_draco_mesh_compression_enable=False, export_image_format="AUTO",
                              export_vertex_color=colors, export_all_vertex_colors=False)
    print("written", OUT, round(os.path.getsize(OUT) / 1e6, 1), "MB")
    if preview is not None:
        render_previews(preview)


if __name__ == "__main__":
    main()

# endregion
