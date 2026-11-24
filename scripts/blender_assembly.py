"""Render an exported assembly trajectory in Blender.

Run headless:
  blender -b -P scripts/blender_assembly.py -- trajectory.json out_dir [--samples 16] [--every 2]
Then join frames with ffmpeg. This only replays a simulation; it adds no physics.
"""

import json
import math
import sys
from pathlib import Path

import bpy
from mathutils import Vector

argv = sys.argv[sys.argv.index("--") + 1 :]
source, out_dir = Path(argv[0]), Path(argv[1])
every = int(argv[argv.index("--every") + 1]) if "--every" in argv else 2
samples = int(argv[argv.index("--samples") + 1]) if "--samples" in argv else 16
data = json.loads(source.read_text())
frames = data["frames"][::every]

bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.render.engine = "BLENDER_EEVEE"
scene.render.resolution_x, scene.render.resolution_y = 1280, 720
scene.render.image_settings.file_format = "PNG"
scene.frame_start, scene.frame_end = 1, len(frames)
if hasattr(scene, "eevee") and hasattr(scene.eevee, "taa_render_samples"):
    scene.eevee.taa_render_samples = samples

world = bpy.data.worlds.new("space")
scene.world = world
world.use_nodes = True
world.node_tree.nodes["Background"].inputs[0].default_value = (0.03, 0.035, 0.06, 1.0)
world.node_tree.nodes["Background"].inputs[1].default_value = 1.0


def material(name, color, metallic=0.0, roughness=0.5, emission=0.0):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes["Principled BSDF"]
    bsdf.inputs["Base Color"].default_value = (*color, 1.0)
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = roughness
    if emission:
        bsdf.inputs["Emission Color"].default_value = (*color, 1.0)
        bsdf.inputs["Emission Strength"].default_value = emission
    return mat


truss = material("truss", (0.62, 0.64, 0.68), metallic=0.85, roughness=0.35)
colors = {
    "transport": material("flyer", (0.95, 0.55, 0.12), emission=0.6),
    "manipulate": material("manipulator", (0.2, 0.5, 0.95), emission=0.6),
    "inspect": material("inspector", (0.3, 0.85, 0.4), emission=0.6),
}
panel = material("component", (0.95, 0.8, 0.25), metallic=0.5, roughness=0.3)

for lo_hi in data["boxes"]:
    lo, hi = Vector(lo_hi[:3]), Vector(lo_hi[3:])
    bpy.ops.mesh.primitive_cube_add(location=(lo + hi) / 2)
    cube = bpy.context.object
    cube.scale = (hi - lo) / 2
    cube.data.materials.append(truss)

robots = []
for spec in data["robots"]:
    role = next((c for c in ("transport", "manipulate", "inspect") if c in spec["capabilities"]), "inspect")
    bpy.ops.mesh.primitive_uv_sphere_add(radius=spec["radius"], segments=32, ring_count=16)
    sphere = bpy.context.object
    sphere.data.materials.append(colors[role])
    bpy.ops.object.shade_smooth()
    robots.append(sphere)

components = []
for _ in frames[0]["components"]:
    bpy.ops.mesh.primitive_cube_add(size=1.0)
    plate = bpy.context.object
    plate.scale = (0.45, 0.45, 0.12)
    plate.data.materials.append(panel)
    components.append(plate)

for index, frame in enumerate(frames, start=1):
    for sphere, position in zip(robots, frame["robots"]):
        sphere.location = position
        sphere.keyframe_insert("location", frame=index)
    for plate, position in zip(components, frame["components"]):
        plate.location = position
        plate.keyframe_insert("location", frame=index)

boxes = [Vector(b[:3]) for b in data["boxes"]] + [Vector(b[3:]) for b in data["boxes"]]
low = Vector((min(v.x for v in boxes), min(v.y for v in boxes), min(v.z for v in boxes)))
high = Vector((max(v.x for v in boxes), max(v.y for v in boxes), max(v.z for v in boxes)))
center, span = (low + high) / 2, max(high - low)

sun = bpy.data.lights.new("sun", "SUN")
sun.energy = 3.5
sun_object = bpy.data.objects.new("sun", sun)
sun_object.rotation_euler = (math.radians(50), math.radians(10), math.radians(35))
scene.collection.objects.link(sun_object)
fill = bpy.data.lights.new("fill", "SUN")
fill.energy = 1.2
fill_object = bpy.data.objects.new("fill", fill)
fill_object.rotation_euler = (math.radians(-60), math.radians(-20), math.radians(-150))
scene.collection.objects.link(fill_object)

camera_data = bpy.data.cameras.new("camera")
camera_data.lens = 28
camera = bpy.data.objects.new("camera", camera_data)
scene.collection.objects.link(camera)
scene.camera = camera
target = bpy.data.objects.new("target", None)
target.location = center
scene.collection.objects.link(target)
track = camera.constraints.new("TRACK_TO")
track.target = target
radius = 1.05 * span + 6.0
for index in range(1, len(frames) + 1, 10):
    angle = math.radians(135 + 40 * index / len(frames))
    camera.location = center + Vector((radius * math.cos(angle), radius * math.sin(angle), 0.7 * radius))
    camera.keyframe_insert("location", frame=index)

scene.render.filepath = str(out_dir / "frame_")
out_dir.mkdir(parents=True, exist_ok=True)
bpy.ops.render.render(animation=True)
