"""Render a Phase 6 station-corridor trajectory in Blender.

Run headless:
  blender -b -P scripts/blender_station.py -- trajectory.json frames_dir \
      [--every N] [--samples S] [--engine eevee|cycles] [--width W --height H] \
      [--still K] [--start I --end J] [--resume] [--camera auto|forward|backward] \
      [--follow LABEL --back METERS] [--no-caption] [--assets assets/station/station_parts.blend]

Writes frames_dir/frame_0001.png ... (or still_K.png with --still). Join them with ffmpeg.
--start/--end index the frames left after --every, so long renders can be split or resumed.
The camera sits near the corridor axis and follows the working robots (or one robot with
--follow), looking along the corridor; --back sets how far behind the focus it stays.
Captions, the clock, and the robot legend are drawn in-scene in front of the camera.
The corridor (panels, discs, sites, tool racks, lights, hatches) is built procedurally from
the trajectory's "scene"; robot parts, tools, and units come from station_parts.blend, made
by scripts/station_assets.py. This replays a simulation; it adds no physics.
"""

import json
import math
import random
import sys
import time
from pathlib import Path

import bpy
from mathutils import Matrix, Quaternion, Vector

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import station_assets as SA  # noqa: E402

argv = sys.argv[sys.argv.index("--") + 1 :]
source, out_dir = Path(argv[0]), Path(argv[1])


def option(name, default, cast=str):
    return cast(argv[argv.index(name) + 1]) if name in argv else default


EVERY = option("--every", 1, int)
SAMPLES = option("--samples", 32, int)
ENGINE = option("--engine", "eevee")
WIDTH = option("--width", 1280, int)
HEIGHT = option("--height", 720, int)
STILL = option("--still", None, int)
START = option("--start", 0, int)
END = option("--end", None, int)
CAMERA_MODE = option("--camera", "auto")
FOLLOW = option("--follow", None)
BACK = option("--back", 3.0, float)
ASSETS = Path(option("--assets", str(HERE.parent / "assets" / "station" / "station_parts.blend")))
RESUME = "--resume" in argv
CAPTIONS = "--no-caption" not in argv

data = json.loads(source.read_text())
scene_spec = data["scene"]
frames = data["frames"][::EVERY]
L, W, H = scene_spec["length"], scene_spec["width"], scene_spec["height"]

bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene

# ---------------------------------------------------------------- materials

with bpy.data.libraries.load(str(ASSETS), link=False) as (src, dst):
    dst.objects = [n for n in src.objects]
PARTS = {obj.name: obj for obj in dst.objects}
for obj in PARTS.values():
    obj.use_fake_user = True

ENV = {
    "env_panel_a": ((0.80, 0.80, 0.78), 0.0, 0.55, {}),
    "env_panel_b": ((0.72, 0.73, 0.72), 0.0, 0.6, {}),
    "env_panel_c": ((0.64, 0.67, 0.71), 0.05, 0.5, {}),
    "env_deck": ((0.40, 0.42, 0.44), 0.1, 0.62, {}),
    "env_backing": ((0.025, 0.025, 0.03), 0.2, 0.8, {}),
    "env_metal": ((0.56, 0.57, 0.59), 0.9, 0.35, {}),
    "env_rail": ((0.24, 0.38, 0.60), 0.3, 0.35, {"coat": 0.3}),
    "env_strip": ((1.0, 0.96, 0.88), 0.0, 0.3, {"emit": 9.0}),
    "env_diffuser": ((0.95, 0.95, 0.93), 0.0, 0.25, {"emit": 2.5}),
    "env_cable_dark": ((0.05, 0.05, 0.055), 0.0, 0.55, {}),
    "env_cable_light": ((0.78, 0.78, 0.74), 0.0, 0.5, {}),
    "env_cable_red": ((0.55, 0.1, 0.07), 0.0, 0.5, {}),
    "env_cable_blue": ((0.12, 0.22, 0.48), 0.0, 0.5, {}),
    "env_label_w": ((0.93, 0.93, 0.9), 0.0, 0.5, {}),
    "env_hatch": ((0.70, 0.72, 0.74), 0.6, 0.4, {}),
    "env_stripe": ((0.95, 0.75, 0.08), 0.0, 0.5, {}),
}
for name, spec in {**SA.MATERIALS, **ENV}.items():
    SA.make_material(name, spec)


def weather(name, scale=9.0, amount=0.06):
    """Break up flat CG panels: low-frequency color and roughness variation."""
    mat = bpy.data.materials[name]
    nodes, links = mat.node_tree.nodes, mat.node_tree.links
    bsdf = nodes["Principled BSDF"]
    coord = nodes.new("ShaderNodeTexCoord")
    noise = nodes.new("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value = scale
    noise.inputs["Detail"].default_value = 6.0
    links.new(coord.outputs["Object"], noise.inputs["Vector"])
    base = bsdf.inputs["Base Color"].default_value[:]
    ramp = nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].color = tuple(c * (1 - amount) for c in base[:3]) + (1.0,)
    ramp.color_ramp.elements[1].color = tuple(min(1.0, c * (1 + amount * 0.5)) for c in base[:3]) + (1.0,)
    links.new(noise.outputs["Fac"], ramp.inputs["Fac"])
    links.new(ramp.outputs["Color"], bsdf.inputs["Base Color"])
    rough = nodes.new("ShaderNodeMapRange")
    rough.inputs["To Min"].default_value = bsdf.inputs["Roughness"].default_value - 0.12
    rough.inputs["To Max"].default_value = bsdf.inputs["Roughness"].default_value + 0.12
    links.new(noise.outputs["Fac"], rough.inputs["Value"])
    links.new(rough.outputs["Result"], bsdf.inputs["Roughness"])


for name in ("env_panel_a", "env_panel_b", "env_panel_c", "env_deck", "unit_white"):
    weather(name)


BAND_COLORS = [
    (0.07, 0.36, 0.84), (0.12, 0.55, 0.22), (0.80, 0.13, 0.38), (0.42, 0.25, 0.88),
    (0.02, 0.60, 0.45), (0.85, 0.15, 0.15), (0.10, 0.68, 0.80), (0.45, 0.70, 0.05),
    (0.65, 0.22, 0.78), (0.95, 0.68, 0.0), (0.20, 0.30, 0.78), (0.60, 0.33, 0.18),
]
STATUS_COLORS = {
    "pending": (1.0, 0.50, 0.03),
    "inspected": (0.10, 0.65, 1.0),
    "installed": (0.45, 0.35, 1.0),
    "verified": (0.10, 1.0, 0.25),
}


def emission_material(name, color, strength=1.0):
    mat = bpy.data.materials.new(name)
    if mat.node_tree is None:
        mat.use_nodes = True
    nodes, links = mat.node_tree.nodes, mat.node_tree.links
    nodes.clear()
    out = nodes.new("ShaderNodeOutputMaterial")
    emit = nodes.new("ShaderNodeEmission")
    emit.inputs["Color"].default_value = (*color, 1.0)
    emit.inputs["Strength"].default_value = strength
    links.new(emit.outputs[0], out.inputs[0])
    return mat


# ---------------------------------------------------------------- geometry helpers

SURFACE_MATRIX = {
    "deck": Matrix.Identity(4),
    "overhead": Matrix.Translation((0, W, H)) @ Matrix.Rotation(math.pi, 4, "X"),
    "port": Matrix.Translation((0, 0, H)) @ Matrix.Rotation(-math.pi / 2, 4, "X"),
    "starboard": Matrix.Translation((0, W, 0)) @ Matrix.Rotation(math.pi / 2, 4, "X"),
}
SURFACE_SPAN = {"deck": W, "overhead": W, "port": H, "starboard": H}


def oriented(pos, normal, along=(1.0, 0.0, 0.0)):
    z = Vector(normal).normalized()
    x = Vector(along) - z * z.dot(Vector(along))
    if x.length < 1e-6:
        x = Vector((0.0, 1.0, 0.0)) - z * z[1]
    x.normalize()
    y = z.cross(x)
    m = Matrix((x, y, z)).transposed().to_4x4()
    m.translation = Vector(pos)
    return m


def link_object(name, part_name, matrix=None):
    obj = bpy.data.objects.new(name, PARTS[part_name].data)
    scene.collection.objects.link(obj)
    if matrix is not None:
        obj.matrix_world = matrix
    return obj


class Builder(SA.Part):
    """Part builder that applies a placement matrix to every primitive."""

    def __init__(self, name, matrix):
        super().__init__(name)
        self.m = matrix

    def box(self, lo, hi, material, bevel=0.0, segments=2, placement=None):
        return super().box(lo, hi, material, bevel, segments, self.m @ (placement or Matrix.Identity(4)))

    def revolve(self, profile, material, segments=48, matrix=None, closed=True):
        return super().revolve(profile, material, segments, self.m @ (matrix or Matrix.Identity(4)), closed)

    def text(self, body, size, matrix, material, depth=0.0004):
        return super().text(body, size, self.m @ matrix, material, depth)



# ---------------------------------------------------------------- corridor shell

rng = random.Random(7)
CELL = scene_spec["pitch"]
occupied = {}
for kind in ("sites", "tool_slots"):
    for spot in scene_spec[kind]:
        occupied.setdefault(spot["surface"], []).append(spot["pos"])


def local_uv(surface, pos):
    inv = SURFACE_MATRIX[surface].inverted()
    p = inv @ Vector(pos)
    return p.x, p.y


def build_surface(surface):
    b = Builder(f"shell_{surface}", SURFACE_MATRIX[surface])
    span = SURFACE_SPAN[surface]
    deck = surface == "deck"
    b.box((-0.02, -0.02, -0.05), (L + 0.02, span + 0.02, -0.03), "env_backing")
    cells_u = int(round(L / CELL))
    cells_v = int(round(span / CELL))
    gap = 0.0045
    u = 0
    while u < cells_u:
        width = 2 if u + 1 < cells_u and rng.random() < 0.7 else 1
        v = 0
        while v < cells_v:
            height = 2 if v + 1 < cells_v and rng.random() < 0.45 else 1
            u0, u1 = u * CELL + gap, (u + width) * CELL - gap
            v0, v1 = v * CELL + gap, (v + height) * CELL - gap
            inset = 0.0 if rng.random() < 0.7 else 0.0025
            mat = "env_deck" if deck else rng.choice(["env_panel_a", "env_panel_a", "env_panel_b", "env_panel_c"])
            b.box((u0, v0, -0.03), (u1, v1, -0.0008 - inset), mat, bevel=0.004, segments=2)
            # Hardware at the panel's grid intersections, between discs.
            for iu in range(u, u + width + 1):
                for iv in range(v, v + height + 1):
                    if iu in (u, u + width) and iv in (v, v + height):
                        cu, cv = iu * CELL + (0.035 if iu == u else -0.035), iv * CELL + (0.035 if iv == v else -0.035)
                        b.revolve([(0.0, -0.001), (0.006, -0.001), (0.006, 0.0005), (0.0, 0.0012)], "env_metal", 10,
                                  Matrix.Translation((cu, cv, -0.0008 - inset)))
                        continue
                    cu, cv = iu * CELL, iv * CELL
                    roll = rng.random()
                    if roll < 0.3:
                        b.box((cu - 0.05, cv - 0.016, -0.001), (cu + 0.05, cv + 0.016, 0.0006), "env_label_w", bevel=0.0015)
                        code = f"{surface[0].upper()}{iu:02d}-{iv}{rng.choice('ABCDEF')}"
                        spin = Matrix.Rotation(math.pi, 4, "Z") if surface == "port" else Matrix.Identity(4)
                        b.text(code, 0.014, Matrix.Translation((cu, cv, 0.0007)) @ spin, "orb_text", depth=0.0002)
                    elif roll < 0.45 and not deck:
                        for k in range(5):
                            b.box((cu - 0.06, cv - 0.04 + k * 0.018, -0.0015), (cu + 0.06, cv - 0.032 + k * 0.018, 0.001), "env_backing")
                    elif roll < 0.6:
                        b.box((cu - 0.03, cv - 0.022, -0.001), (cu + 0.03, cv + 0.022, 0.004), "env_metal", bevel=0.002)
                        b.revolve([(0.0, 0.0035), (0.008, 0.0035), (0.008, 0.009), (0.0, 0.009)], "orb_dark", 16,
                                  Matrix.Translation((cu - 0.012, cv, 0.0)))
                        b.revolve([(0.0, 0.0035), (0.008, 0.0035), (0.008, 0.009), (0.0, 0.009)], "orb_dark", 16,
                                  Matrix.Translation((cu + 0.012, cv, 0.0)))
            v += height
        u += width
    # Handrails on the walls, centered between disc rows.
    if surface in ("port", "starboard"):
        for bay in range(int(L)):
            if rng.random() > 0.35:
                continue
            v_rail = 1.0
            u0, u1 = bay + 0.18, bay + 0.82
            if any(abs(local_uv(surface, p)[0] - (u0 + u1) / 2) < 0.6 and abs(local_uv(surface, p)[1] - v_rail) < 0.4
                   for p in occupied.get(surface, [])):
                continue
            for uu in (u0, u1):
                b.revolve([(0.0, -0.001), (0.014, -0.001), (0.014, 0.004), (0.009, 0.01), (0.009, 0.05), (0.0, 0.05)], "env_rail", 20,
                          Matrix.Translation((uu, v_rail, 0.0)))
            b.revolve([(0.0, u0 - 0.004), (0.012, u0 - 0.004), (0.012, u1 + 0.004), (0.0, u1 + 0.004)], "env_rail", 20,
                      Matrix.Translation((0.0, v_rail, 0.056)) @ Matrix.Rotation(math.pi / 2, 4, "Y"))
    return b.build()


def build_corners():
    """Chamfered corner runs: light fixtures overhead, cable trays at deck level."""
    b = Builder("corners", Matrix.Identity(4))
    leg = 0.12
    corners = {
        "deck_port": ((0.0, 0.0), (1, 1)),
        "deck_starboard": ((W, 0.0), (-1, 1)),
        "overhead_port": ((0.0, H), (1, -1)),
        "overhead_starboard": ((W, H), (-1, -1)),
    }
    for name, ((cy, cz), (sy, sz)) in corners.items():
        outline = [(cy, cz), (cy + sy * leg, cz), (cy, cz + sz * leg)]
        start = len(b.bm.verts)
        bm = b.bm
        front = [bm.verts.new((0.0, y, z)) for y, z in outline]
        back = [bm.verts.new((L, y, z)) for y, z in outline]
        faces = [bm.faces.new(front), bm.faces.new(back[::-1])]
        faces += [bm.faces.new((front[k], back[k], back[(k + 1) % 3], front[(k + 1) % 3])) for k in range(3)]
        b._faces(faces, "env_panel_b")
        # Normal of the chamfer face, pointing into the corridor.
        n = Vector((0.0, sy, sz)).normalized()
        mid = Vector((0.0, cy + sy * leg / 2, cz + sz * leg / 2))
        if name.startswith("overhead"):
            for seg in range(int(L // 2)):
                x0, x1 = seg * 2.0 + 0.2, seg * 2.0 + 1.8
                m = Matrix.Translation(mid + n * 0.001) @ oriented((0, 0, 0), n, (1.0, 0.0, 0.0))
                b.m = m
                b.box((x0, -0.028, 0.0), (x1, 0.028, 0.012), "env_metal", bevel=0.003)
                b.box((x0 + 0.01, -0.02, 0.012), (x1 - 0.01, 0.02, 0.016), "env_diffuser", bevel=0.002)
                b.m = Matrix.Identity(4)
        else:
            m = Matrix.Translation(mid + n * 0.001) @ oriented((0, 0, 0), n, (1.0, 0.0, 0.0))
            b.m = m
            b.box((0.0, -0.04, 0.0), (L, 0.04, 0.008), "env_backing")
            mats = ["env_cable_dark", "env_cable_light", "env_cable_blue", "env_cable_red", "env_cable_dark"]
            for k, (off, r) in enumerate(((-0.026, 0.009), (-0.008, 0.007), (0.008, 0.0065), (0.022, 0.006), (0.0, 0.011))):
                height = 0.016 if k < 4 else 0.03
                b.revolve([(0.0, 0.0), (r, 0.0), (r, L), (0.0, L)], mats[k], 14,
                          Matrix.Translation((0.0, off, height)) @ Matrix.Rotation(math.pi / 2, 4, "Y"))
            for x in [0.25 + 0.5 * k for k in range(int(L / 0.5))]:
                b.box((x - 0.008, -0.044, 0.0), (x + 0.008, 0.044, 0.045), "orb_dark", bevel=0.002)
            b.m = Matrix.Identity(4)
    return b.build()


def build_end_wall(x, facing):
    """End bulkhead with a square hatch. facing = +1 means the wall faces +x."""
    rotation = Matrix.Rotation(math.pi / 2, 4, "Y") if facing > 0 else Matrix.Rotation(-math.pi / 2, 4, "Y")
    # Local frame: z along the wall normal, x/y in the wall plane (y = world y, x = +/- world z).
    m = Matrix.Translation((x, 0.0, 0.0)) @ rotation
    b = Builder(f"bulkhead_{x:.0f}", m)
    def wz(z):  # world z -> local x
        return -z if facing > 0 else z
    zlo, zhi = sorted((wz(0.0), wz(H)))
    b.box((zlo, 0.0, -0.05), (zhi, W, -0.002), "env_panel_b", bevel=0.004)
    hz0, hz1 = sorted((wz(0.43), wz(1.57)))
    # Hatch frame and door.
    b.box((hz0 - 0.07, 0.43 - 0.07, -0.002), (hz1 + 0.07, 1.57 + 0.07, 0.05), "env_hatch", bevel=0.03, segments=4)
    b.box((hz0, 0.43, 0.04), (hz1, 1.57, 0.06), "env_panel_a", bevel=0.02, segments=3)
    win = Matrix.Translation((wz(1.27), 1.0, 0.06))
    b.revolve([(0.0, 0.0), (0.13, 0.0), (0.13, 0.012), (0.115, 0.016), (0.0, 0.016)], "env_hatch", 48, win)
    b.revolve([(0.0, 0.004), (0.105, 0.004), (0.105, 0.017), (0.0, 0.017)], "env_diffuser", 48, win)
    hx = wz(0.78)
    for y in (0.86, 1.14):
        b.revolve([(0.0, 0.0), (0.01, 0.0), (0.01, 0.05), (0.0, 0.05)], "env_rail", 16, Matrix.Translation((hx, y, 0.055)))
    b.box((hx - 0.014, 0.85, 0.095), (hx + 0.014, 1.15, 0.112), "env_rail", bevel=0.006)
    # Warning stripes along the hatch sill.
    s0, s1 = sorted((wz(0.335), wz(0.36)))
    for k in range(10):
        y0 = 0.43 + k * 0.114
        b.box((s0, y0, 0.05), (s1, y0 + 0.057, 0.052), "env_stripe")
    return b.build()


def join(objects, name):
    """Merge static copies into one object so each frame syncs fewer objects."""
    if not objects:
        return None
    for obj in scene.objects:
        obj.select_set(False)
    for obj in objects:
        obj.select_set(True)
    bpy.context.view_layer.objects.active = objects[0]
    bpy.ops.object.make_single_user(type="SELECTED_OBJECTS", object=True, obdata=True)
    bpy.ops.object.join()
    merged = bpy.context.view_layer.objects.active
    merged.name = name
    return merged


def build_fixtures():
    # Discs, install sites, tool holders, stowage markings, tool-rack backplates.
    join([link_object(f"disc_{d['id']}", "disc", oriented(d["pos"], d["normal"])) for d in scene_spec["discs"]], "discs")
    sites = []
    for s in scene_spec["sites"]:
        obj = link_object(f"site_{s['id']}", "site", oriented(s["pos"], s["normal"]))
        index = list(obj.data.materials).index(bpy.data.materials["site_status"])
        obj.material_slots[index].link = "OBJECT"
        mat = emission_material(f"site_status_{s['id']}", STATUS_COLORS["pending"], 6.0)
        obj.material_slots[index].material = mat
        sites.append(mat)
    racks = Builder("tool_racks", Matrix.Identity(4))
    for end, slots in (("A", scene_spec["tool_slots"][:4]), ("B", scene_spec["tool_slots"][4:])):
        if not slots or any(abs(s["normal"][1] - 1.0) > 1e-6 for s in slots):
            continue  # backplates are drawn for port-wall racks, as in layout.build_corridor
        xs = [s["pos"][0] for s in slots]
        zs = [s["pos"][2] for s in slots]
        racks.m = Matrix.Identity(4)
        racks.box((min(xs) - 0.22, 0.0, min(zs) - 0.22), (max(xs) + 0.22, 0.005, max(zs) + 0.22), "orb_dark", bevel=0.004)
        racks.box((min(xs) - 0.2, 0.004, max(zs) + 0.12), (max(xs) + 0.2, 0.0065, max(zs) + 0.19), "env_stripe")
        facing_port = Matrix(((-1, 0, 0, 0), (0, 0, 1, 0), (0, 1, 0, 0), (0, 0, 0, 1)))  # reads along -x, faces +y
        racks.m = Matrix.Translation(((min(xs) + max(xs)) / 2, 0.0068, max(zs) + 0.155)) @ facing_port
        racks.text(f"TOOLS {end}", 0.045, Matrix.Identity(4), "orb_text", depth=0.0003)
        racks.m = Matrix.Identity(4)
    racks.build()
    holders = []
    join([link_object(f"holder_{s['id']}", "tool_holder", oriented(s["pos"], s["normal"])) for s in scene_spec["tool_slots"]], "tool_holders")
    for s in scene_spec["tool_slots"]:
        tools = {}
        for tool in ("camera", "fastener", "gripper"):
            n = Vector(s["normal"])
            m = oriented(Vector(s["pos"]) + n * 0.068, -n)
            tools[tool] = link_object(f"slot_{s['id']}_{tool}", tool, m)
        holders.append(tools)
    stow = Builder("stowage", Matrix.Identity(4))
    for i in scene_spec["unit_discs"]:
        d = scene_spec["discs"][i]
        stow.m = oriented(d["pos"], d["normal"])
        half = 0.21
        for lo, hi in (((-half, -half), (half, -half + 0.02)), ((-half, half - 0.02), (half, half)),
                       ((-half, -half), (-half + 0.02, half)), ((half - 0.02, -half), (half, half))):
            stow.box((lo[0], lo[1], -0.0006), (hi[0], hi[1], 0.0006), "env_stripe")
    stow.m = Matrix.Identity(4)
    stow.build()
    return sites, holders


for surface in SURFACE_MATRIX:
    build_surface(surface)
build_corners()
build_end_wall(0.0, +1)
build_end_wall(L, -1)
site_materials, slot_tools = build_fixtures()

# ---------------------------------------------------------------- robots and units

ROBOT_PARTS = ("foot", "wrist", "link_a", "link_b", "wrist", "foot")
robots = []
for k, spec in enumerate(data["robots"]):
    band = SA.make_material(f"band_{k}", (BAND_COLORS[k % len(BAND_COLORS)], 0.0, 0.35, {"coat": 0.3}))
    objs = []
    for j, part in enumerate(ROBOT_PARTS):
        obj = link_object(f"{spec['id']}_{j}_{part}", part)
        obj.rotation_mode = "QUATERNION"
        names = [m.name for m in obj.data.materials]
        if "orb_band" in names:
            slot = obj.material_slots[names.index("orb_band")]
            slot.link = "OBJECT"
            slot.material = band
        objs.append(obj)
    tools = []
    for foot in range(2):
        per = {}
        for tool in ("camera", "fastener", "gripper", "gripper_half", "gripper_open"):
            obj = link_object(f"{spec['id']}_tool{foot}_{tool}", tool)
            obj.rotation_mode = "QUATERNION"
            per[tool] = obj
        tools.append(per)
    robots.append((objs, tools))

units = []
for k in range(len(frames[0]["units"])):
    obj = link_object(f"unit_{k}", "unit")
    obj.rotation_mode = "QUATERNION"
    units.append(obj)


def place(obj, pose):
    obj.location = pose[:3]
    obj.rotation_quaternion = Quaternion(pose[3:])


# ---------------------------------------------------------------- lights, world, camera

world = bpy.data.worlds.new("module")
scene.world = world
if world.node_tree is None:
    world.use_nodes = True
world.node_tree.nodes["Background"].inputs[0].default_value = (0.05, 0.052, 0.056, 1.0)
world.node_tree.nodes["Background"].inputs[1].default_value = 1.0

for side, y in (("port", 0.06), ("starboard", W - 0.06)):
    for seg in range(int(L // 2)):
        light = bpy.data.lights.new(f"strip_{side}_{seg}", "AREA")
        light.shape = "RECTANGLE"
        light.size, light.size_y = 1.6, 0.05
        light.energy = 42.0
        light.color = (1.0, 0.96, 0.9)
        obj = bpy.data.objects.new(light.name, light)
        scene.collection.objects.link(obj)
        n = Vector((0.0, 1.0 if side == "port" else -1.0, -1.0)).normalized()
        # Just in front of the fixture diffuser on the corner chamfer.
        obj.matrix_world = oriented(Vector((seg * 2.0 + 1.0, y, H - 0.06)) + n * 0.03, -n)
fill = bpy.data.lights.new("fill", "AREA")
fill.size, fill.energy = 1.5, 20.0
fill_obj = bpy.data.objects.new("fill", fill)
scene.collection.objects.link(fill_obj)

camera_data = bpy.data.cameras.new("camera")
camera_data.lens = 17.0
camera_data.clip_start = 0.01
camera = bpy.data.objects.new("camera", camera_data)
scene.collection.objects.link(camera)
scene.camera = camera


FOLLOW_INDEX = None
if FOLLOW is not None:
    labels = [r.get("label", r["id"]) for r in data["robots"]]
    FOLLOW_INDEX = labels.index(FOLLOW) if FOLLOW in labels else int(FOLLOW)


def focus_series():
    focus = []
    for f in frames:
        if FOLLOW_INDEX is not None:
            active = [f["robots"][FOLLOW_INDEX]]
        else:
            active = [r for r in f["robots"] if r.get("state", "idle") != "idle"] or f["robots"]
        pts = [Vector(r["parts"][j][:3]) for r in active for j in (0, 2, 3, 5)]
        focus.append(sum(pts, Vector()) / len(pts))
    dt = max(1e-3, (frames[-1]["t"] - frames[0]["t"]) / max(1, len(frames) - 1))
    alpha = 1.0 - math.exp(-dt / 6.0)
    smooth = [v.copy() for v in focus]
    for k in range(1, len(smooth)):
        smooth[k] = smooth[k - 1] + alpha * (focus[k] - smooth[k - 1])
    for k in range(len(smooth) - 2, -1, -1):
        smooth[k] = smooth[k + 1] + alpha * (smooth[k] - smooth[k + 1])
    return smooth


FOCUS = focus_series()
mean_focus = sum(v.x for v in FOCUS) / len(FOCUS)


def direction_series():
    """Which way the camera looks along the corridor, per frame.

    Fixed for --camera forward/backward. In auto mode the camera stays on the side of the
    action with more room, switching only when the focus crosses well past the middle, so
    the view never gets pinned against an end wall.
    """
    fixed = {"forward": 1, "backward": -1}.get(CAMERA_MODE)
    if fixed is not None:
        return [fixed] * len(FOCUS)
    current = 1 if FOCUS[0].x > L / 2 else -1
    series = []
    for v in FOCUS:
        if v.x < L / 2 - 1.5:
            current = -1
        elif v.x > L / 2 + 1.5:
            current = 1
        series.append(current)
    return series


DIRECTIONS = direction_series()


def place_camera(k):
    focus = FOCUS[k]
    fx = focus.x
    DIRECTION = DIRECTIONS[k]
    cx = min(max(fx - DIRECTION * BACK, 0.3), L - 0.3)
    position = Vector((cx, 0.95, 1.1))  # near the corridor axis, clear of robots on every surface
    if FOLLOW_INDEX is not None:
        # Aim at the followed robot, but keep the view roughly along the corridor.
        target = Vector((fx + DIRECTION * 0.3, 0.6 * focus.y + 0.4, 0.6 * focus.z + 0.4))
    else:
        target = Vector((fx + DIRECTION * 0.8, 1.0, 0.95))
    camera.location = position
    camera.rotation_mode = "QUATERNION"
    camera.rotation_quaternion = (target - position).to_track_quat("-Z", "Y")
    fill_obj.matrix_world = oriented(position + Vector((DIRECTION * 0.3, 0.2, 0.3)), -(target - position).normalized())


# ---------------------------------------------------------------- caption overlay

caption = legend = clock = None
if CAPTIONS:
    depth = 0.05
    half_w = depth * 18.0 / camera_data.lens
    half_h = half_w * HEIGHT / WIDTH
    white = emission_material("caption_white", (1.0, 1.0, 1.0), 1.0)
    panel = emission_material("caption_panel", (0.01, 0.012, 0.016), 1.0)

    def text_object(name, size, location, mat, align="LEFT"):
        curve = bpy.data.curves.new(name, type="FONT")
        curve.size = size
        curve.align_x = align
        obj = bpy.data.objects.new(name, curve)
        obj.data.materials.append(mat)
        scene.collection.objects.link(obj)
        obj.parent = camera
        obj.location = location
        return obj

    bpy.ops.mesh.primitive_plane_add(size=1.0)
    plate = bpy.context.object
    plate.data.materials.append(panel)
    plate.parent = camera
    plate.scale = (2.2 * half_w, 0.17 * half_h, 1.0)
    plate.location = (0.0, -half_h + 0.085 * half_h, -depth - 0.001)
    caption = text_object("caption", 0.068 * half_h, (-half_w + 0.03 * half_w, -half_h + 0.06 * half_h, -depth), white)
    clock = text_object("clock", 0.068 * half_h, (half_w - 0.03 * half_w, -half_h + 0.06 * half_h, -depth), white, "RIGHT")
    title = text_object("title", 0.06 * half_h, (-half_w + 0.03 * half_w, half_h - 0.11 * half_h, -depth), white)
    title.data.body = "ORBİS · station corridor · simulation replay"
    bpy.ops.mesh.primitive_plane_add(size=1.0)
    top = bpy.context.object
    top.data.materials.append(panel)
    top.parent = camera
    top.scale = (2.2 * half_w, 0.15 * half_h, 1.0)
    top.location = (0.0, half_h - 0.075 * half_h, -depth - 0.001)
    legend = []
    for k, spec in enumerate(data["robots"]):
        mat = emission_material(f"legend_{k}", BAND_COLORS[k % len(BAND_COLORS)], 3.0)
        x = half_w - 0.03 * half_w - (len(data["robots"]) - 1 - k) * 0.09 * half_w
        obj = text_object(f"legend_{k}", 0.065 * half_h, (x, half_h - 0.11 * half_h, -depth), mat, "RIGHT")
        obj.data.body = spec.get("label", spec["id"])
        legend.append(obj)
    for obj in camera.children:
        # Overlay only: no shadows, reflections, or light interaction with the scene.
        for attr in ("visible_shadow", "visible_diffuse", "visible_glossy", "visible_transmission", "visible_volume_scatter"):
            if hasattr(obj, attr):
                setattr(obj, attr, False)

# ---------------------------------------------------------------- render settings

scene.render.resolution_x, scene.render.resolution_y = WIDTH, HEIGHT
scene.render.image_settings.file_format = "PNG"
scene.view_settings.view_transform = "AgX"
scene.view_settings.exposure = -0.2
if ENGINE == "cycles":
    scene.render.engine = "CYCLES"
    prefs = bpy.context.preferences.addons["cycles"].preferences
    prefs.compute_device_type = "OPTIX"
    prefs.get_devices()
    for device in prefs.devices:
        device.use = device.type == "OPTIX"
    scene.cycles.device = "GPU"
    scene.cycles.samples = SAMPLES
    scene.cycles.use_denoising = True
    scene.cycles.denoiser = "OPTIX"
    scene.cycles.max_bounces = 6
    scene.render.use_persistent_data = True
    scene.view_settings.exposure = -0.8
else:
    scene.render.engine = "BLENDER_EEVEE"
    scene.eevee.taa_render_samples = SAMPLES
    scene.eevee.use_raytracing = True
    scene.eevee.use_shadows = True
    if hasattr(scene.eevee, "use_fast_gi"):
        scene.eevee.use_fast_gi = True


def apply(k, frame):
    for (objs, tools), state in zip(robots, frame["robots"]):
        for obj, pose in zip(objs, state["parts"]):
            place(obj, pose)
        for foot, (tool, ext) in enumerate(state["tools"]):
            sole = state["parts"][0 if foot == 0 else 5]
            q = Quaternion(sole[3:])
            shift = q @ Vector((0.0, 0.0, -0.06 * float(ext)))
            if tool == "gripper":  # fingers stay folded while the carriage moves out, then swing open
                tool = "gripper" if ext < 0.55 else "gripper_half" if ext < 0.8 else "gripper_open"
            for name, obj in tools[foot].items():
                obj.hide_render = name != tool
                if name == tool:
                    obj.location = Vector(sole[:3]) + shift
                    obj.rotation_quaternion = q
    for obj, pose in zip(units, frame["units"]):
        place(obj, pose)
    for tools, content in zip(slot_tools, frame.get("slots", [])):
        for name, obj in tools.items():
            obj.hide_render = name != content
    for mat, status in zip(site_materials, frame.get("sites", [])):
        color = STATUS_COLORS.get(status, STATUS_COLORS["pending"])
        mat.node_tree.nodes["Emission"].inputs["Color"].default_value = (*color, 1.0)
    place_camera(k)
    if caption is not None:
        caption.data.body = frame.get("caption", "")
        t = frame["t"]
        clock.data.body = f"t = {int(t // 60):02d}:{t % 60:04.1f}"


out_dir.mkdir(parents=True, exist_ok=True)
if STILL is not None:
    started = time.time()
    apply(STILL, frames[STILL])
    scene.render.filepath = str(out_dir / f"still_{STILL:04d}.png")
    bpy.ops.render.render(write_still=True)
    print(f"rendered still_{STILL:04d}.png in {time.time() - started:.2f} s", flush=True)
else:
    # Render as one animation job: Blender keeps the render engine alive between frames.
    last = [time.time()]

    def on_frame(scn, depsgraph=None):
        apply(scn.frame_current - 1, frames[scn.frame_current - 1])

    def on_written(scn, depsgraph=None):
        now = time.time()
        print(f"rendered frame_{scn.frame_current:04d}.png in {now - last[0]:.2f} s", flush=True)
        last[0] = now

    bpy.app.handlers.frame_change_pre.append(on_frame)
    bpy.app.handlers.render_write.append(on_written)
    scene.frame_start = START + 1
    scene.frame_end = END if END is not None else len(frames)
    scene.render.use_overwrite = not RESUME
    scene.render.filepath = str(out_dir / "frame_")
    bpy.ops.render.render(animation=True)
