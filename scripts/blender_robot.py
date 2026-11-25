"""Blender side of scripts/make_robot_model.py: place the parts, export STL, save, render.

  blender -b -P scripts/blender_robot.py -- <poses.json> <out_dir>

Writes to out_dir:
  end_module_retracted.stl, end_module_extended.stl   foot + wrist + gripper (stowed / out)
  robot_standing.stl, robot_reaching.stl                the whole arm in two poses
  orbis_robot.blend                                     all four assemblies, with materials
  *.jpg                                                 preview renders, including half-section
                                                        views of the foot (unless disabled)

STL files from this script are in millimetres. The single parts in assets/station/stl are
in metres, in the frames the simulator uses.
"""

import json
import math
import sys
from pathlib import Path

import bmesh
import bpy
from mathutils import Matrix, Quaternion, Vector

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import station_assets as SA  # noqa: E402

argv = sys.argv[sys.argv.index("--") + 1 :]
spec = json.loads(Path(argv[0]).read_text())
OUT = Path(argv[1])
ASSETS = HERE.parent / "assets" / "station" / "station_parts.blend"
ROBOT_PARTS = ("foot", "wrist", "link_a", "link_b", "wrist", "foot")

bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
with bpy.data.libraries.load(str(ASSETS), link=False) as (src, dst):
    dst.objects = list(src.objects)
PARTS = {obj.name: obj for obj in dst.objects}


def pose_matrix(pose):
    m = Quaternion(pose[3:]).to_matrix().to_4x4()
    m.translation = Vector(pose[:3])
    return m


def place(collection, part, matrix, name):
    obj = bpy.data.objects.new(name, PARTS[part].data)
    collection.objects.link(obj)
    obj.matrix_world = matrix
    return obj


def new_collection(name):
    col = bpy.data.collections.new(name)
    scene.collection.children.link(col)
    return col


def gripper_stage(extension):
    """Fingers stay folded while the carriage moves out, then swing open (as in the video)."""
    return "gripper" if extension < 0.55 else "gripper_half" if extension < 0.8 else "gripper_open"


def end_module(name, extension, offset=(0.0, 0.0, 0.0), col=None):
    col = col or new_collection(name)
    shift = Matrix.Translation(offset)
    place(col, "foot", shift, f"{name}_foot")
    place(col, "wrist", shift @ Matrix.Translation((0.0, 0.0, SA.FOOT_H)), f"{name}_wrist")
    place(col, gripper_stage(extension), shift @ Matrix.Translation((0.0, 0.0, -SA.TOOL_STROKE * extension)),
          f"{name}_gripper")
    return col


def arm(name, poses, extensions):
    col = new_collection(name)
    for j, (part, pose) in enumerate(zip(ROBOT_PARTS, poses)):
        place(col, part, pose_matrix(pose), f"{name}_{j}_{part}")
    for foot, ext in enumerate(extensions):
        sole = pose_matrix(poses[0 if foot == 0 else 5])
        place(col, gripper_stage(ext), sole @ Matrix.Translation((0.0, 0.0, -SA.TOOL_STROKE * ext)),
              f"{name}_gripper_{'ab'[foot]}")
    return col


assemblies = {
    "end_module_retracted": end_module("end_module_retracted", 0.0),
    "end_module_extended": end_module("end_module_extended", 1.0),
    "robot_standing": arm("robot_standing", spec["standing"], (0.0, 0.0)),
    "robot_reaching": arm("robot_reaching", spec["reaching"], (0.0, 1.0)),
}

OUT.mkdir(parents=True, exist_ok=True)
for name, col in assemblies.items():
    for obj in scene.objects:
        obj.select_set(obj.name in col.objects)
    path = OUT / f"{name}.stl"
    bpy.ops.wm.stl_export(
        filepath=str(path), export_selected_objects=True, ascii_format=False,
        apply_modifiers=True, global_scale=1000.0, forward_axis="Y", up_axis="Z",
    )
    lo = Vector([min((o.matrix_world @ Vector(c))[i] for o in col.objects for c in o.bound_box) for i in range(3)])
    hi = Vector([max((o.matrix_world @ Vector(c))[i] for o in col.objects for c in o.bound_box) for i in range(3)])
    size = (hi - lo) * 1000.0
    print(f"{name}: {path.stat().st_size / 1024:.0f} kB, size {size.x:.0f} x {size.y:.0f} x {size.z:.0f} mm")

# ---------------------------------------------------------------- half-section views

def cutaway(name, extension):
    """Foot, wrist and gripper cut along the plane y = 0. Each cut face takes the material of
    the shell it closes (steel poles, copper coil, white housing), so the section reads."""
    col = new_collection(name)
    pieces = (("foot", Matrix.Identity(4)), ("wrist", Matrix.Translation((0.0, 0.0, SA.FOOT_H))),
              (gripper_stage(extension), Matrix.Translation((0.0, 0.0, -SA.TOOL_STROKE * extension))))
    for part, matrix in pieces:
        mesh = PARTS[part].data.copy()
        mesh.transform(matrix)
        bm = bmesh.new()
        bm.from_mesh(mesh)
        result = bmesh.ops.bisect_plane(bm, geom=bm.verts[:] + bm.edges[:] + bm.faces[:], dist=1e-7,
                                        plane_co=(0.0, 0.0, 0.0), plane_no=(0.0, 1.0, 0.0), clear_inner=True)
        edges = [e for e in result["geom_cut"] if isinstance(e, bmesh.types.BMEdge) and e.is_valid and e.is_boundary]
        faces = bmesh.ops.holes_fill(bm, edges=edges, sides=0)["faces"]
        for f in faces:
            neighbours = [g.material_index for e in f.edges for g in e.link_faces if g is not f]
            if neighbours:
                f.material_index = max(set(neighbours), key=neighbours.count)
            f.smooth = False
            if f.normal.y > 0:
                f.normal_flip()
        bm.to_mesh(mesh)
        bm.free()
        obj = bpy.data.objects.new(f"{name}_{part}", mesh)
        col.objects.link(obj)
    return col


views = dict(assemblies)
views["section_retracted"] = cutaway("section_retracted", 0.0)
views["section_extended"] = cutaway("section_extended", 1.0)
sequence = new_collection("unfold_sequence")
for k, ext in enumerate((0.0, 0.6, 1.0)):
    end_module(f"sequence_{k}", ext, (0.26 * k, 0.0, 0.0), sequence)
views["unfold_sequence"] = sequence

# ---------------------------------------------------------------- staging for renders

world = bpy.data.worlds.new("studio")
scene.world = world
if world.node_tree is None:
    world.use_nodes = True
world.node_tree.nodes["Background"].inputs[0].default_value = (0.62, 0.65, 0.69, 1.0)
world.node_tree.nodes["Background"].inputs[1].default_value = 0.55

stage = new_collection("stage")
floor_mat = bpy.data.materials.new("studio_floor")
floor_mat.use_nodes = True
floor_mat.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (0.34, 0.35, 0.37, 1.0)
floor_mat.node_tree.nodes["Principled BSDF"].inputs["Roughness"].default_value = 0.6
bpy.ops.mesh.primitive_plane_add(size=6.0, location=(0.25, 0.0, -0.0005))
floor = bpy.context.active_object
floor.data.materials.append(floor_mat)
for c in floor.users_collection:
    c.objects.unlink(floor)
stage.objects.link(floor)
for x in (0.0, 0.5, 1.0, -0.5):
    place(stage, "disc", Matrix.Translation((x, 0.0, 0.0)), f"disc_{x}")


def light(name, kind, location, energy, size=1.0, target=(0.0, 0.0, 0.0)):
    data = bpy.data.lights.new(name, kind)
    data.energy = energy
    if kind == "AREA":
        data.size = size
    obj = bpy.data.objects.new(name, data)
    scene.collection.objects.link(obj)
    obj.location = location
    obj.rotation_euler = (Vector(target) - Vector(location)).to_track_quat("-Z", "Y").to_euler()
    return obj


light("key", "AREA", (1.4, -1.6, 1.9), 700.0, 1.6, (0.25, 0.0, 0.3))
light("fill", "AREA", (-1.2, 1.0, 1.0), 220.0, 2.0, (0.25, 0.0, 0.2))
light("under", "AREA", (0.3, -0.5, -0.6), 60.0, 1.0, (0.0, 0.0, 0.0))

cam_data = bpy.data.cameras.new("camera")
cam_data.lens = 55
cam = bpy.data.objects.new("camera", cam_data)
scene.collection.objects.link(cam)
scene.camera = cam

scene.render.engine = "BLENDER_EEVEE"
scene.eevee.taa_render_samples = 48
scene.render.resolution_x, scene.render.resolution_y = 1400, 1050
scene.render.film_transparent = False
scene.view_settings.view_transform = "AgX"
scene.render.image_settings.file_format = "JPEG"
scene.render.image_settings.quality = 92


def shoot(name, show, location, target, lens=55, floor_on=True):
    for key, col in views.items():
        col.hide_render = key != show
    stage.hide_render = not floor_on
    cam.location = location
    cam.rotation_euler = (Vector(target) - Vector(location)).to_track_quat("-Z", "Y").to_euler()
    cam_data.lens = lens
    scene.render.filepath = str(OUT / f"{name}.jpg")
    bpy.ops.render.render(write_still=True)
    print("rendered", scene.render.filepath)


if spec.get("render", True):
    shoot("end_module_face", "end_module_retracted", (0.22, -0.30, -0.26), (0.0, 0.0, 0.02), 70, floor_on=False)
    shoot("end_module_gripper_out", "end_module_extended", (0.32, -0.40, -0.16), (0.0, 0.0, -0.01), 70, floor_on=False)
    shoot("robot_reaching", "robot_reaching", (1.55, -1.75, 0.95), (0.3, 0.0, 0.32), 50)
    shoot("robot_standing", "robot_standing", (1.45, -1.8, 0.85), (0.25, 0.0, 0.3), 50)
    shoot("gripper_closeup", "end_module_extended", (0.16, -0.20, -0.15), (0.0, 0.0, -0.045), 70, floor_on=False)
    shoot("unfold_sequence", "unfold_sequence", (0.26, -0.95, -0.22), (0.26, 0.0, 0.065), 40, floor_on=False)
    shoot("section_stowed", "section_retracted", (0.16, -0.48, -0.06), (0.0, 0.0, 0.05), 60, floor_on=False)
    shoot("section_out", "section_extended", (0.16, -0.55, -0.12), (0.0, 0.0, 0.01), 60, floor_on=False)

# ---------------------------------------------------------------- Blender file for editing

for k, (key, col) in enumerate(views.items()):
    col.hide_render = False
    for obj in col.objects:
        obj.matrix_world = Matrix.Translation((0.0, 1.0 * k, 0.0)) @ obj.matrix_world
bpy.context.preferences.filepaths.save_version = 0
bpy.ops.wm.save_as_mainfile(filepath=str(OUT / "orbis_robot.blend"), compress=True)
print("saved", OUT / "orbis_robot.blend")
