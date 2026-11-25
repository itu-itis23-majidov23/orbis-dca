"""Build the 3D parts of the ORBİS walking arm and station fixtures, then export STL.

Run headless:
  blender -b -P scripts/station_assets.py -- [out_dir]      (default assets/station)

Writes <out_dir>/stl/<part>.stl (binary, meters) and <out_dir>/station_parts.blend, which
holds the same parts with materials for rendering. Every part is modeled in the frame that
src/orbis_dca/station/kinematics.py places it in:

  foot     sole frame: magnetic face at z = 0, body up to z = FOOT_H (0.06); an annular
           electromagnet (r 0.058-0.09) around an open bore (r BORE_R)
  wrist    yaw end at z = 0, pitch knuckle at z = WRIST_L (0.10), pitch axis along y
  link_a   proximal fork at z = 0, elbow actuator at z = LINK_L (0.59)       (link1)
  link_b   proximal fork at z = 0, distal fork at z = LINK_L                  (link2)
  camera, fastener, gripper (fingers folded), gripper_half, gripper_open
           tool heads on the actuator carriage, in the sole frame, retracted inside the bore
           (head from z = 0 to 0.047; screw and rods run up to 0.13, inside the wrist); a
           renderer shifts them by -TOOL_STROKE * extension along the sole z axis
  unit     equipment unit, origin at the back-plate center, z out of the back plate
  disc     surface disc, surface at z = 0, normal +z
  site     install receptacle, surface at z = 0
  tool_holder
           wall cup that stores one tool

The geometry is a plausible concept design for visualization, not a validated mechanical
design. Joint clearances match the kinematic model's link radii.
"""

import math
import sys
from pathlib import Path

import bmesh
import bpy
from mathutils import Matrix, Vector

FOOT_H, WRIST_L, LINK_L = 0.06, 0.10, 0.59
BORE_R = 0.0555  # open bore through the magnetic ring
TOOL_STROKE = 0.06  # tool travel out of the face; scripts/blender_station.py uses the same
ARGS = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
OUT = Path(ARGS[0]) if ARGS else Path(__file__).resolve().parent.parent / "assets" / "station"

MATERIALS = {
    # name: (base color, metallic, roughness, extra)
    "orb_white": ((0.86, 0.87, 0.88), 0.0, 0.32, {"coat": 0.35}),
    "orb_accent": ((0.93, 0.36, 0.05), 0.0, 0.38, {"coat": 0.25}),
    "orb_dark": ((0.055, 0.058, 0.065), 0.75, 0.38, {}),
    "orb_steel": ((0.63, 0.64, 0.66), 1.0, 0.27, {"aniso": 0.4}),
    "orb_disc": ((0.66, 0.67, 0.69), 0.8, 0.42, {"aniso": 0.5}),
    "orb_copper": ((0.86, 0.46, 0.27), 1.0, 0.30, {}),
    "orb_rubber": ((0.025, 0.025, 0.025), 0.0, 0.85, {}),
    "orb_glass": ((0.02, 0.03, 0.04), 0.0, 0.03, {"glass": True}),
    "orb_led": ((0.55, 0.85, 1.0), 0.0, 0.4, {"emit": 6.0}),
    "orb_band": ((0.93, 0.36, 0.05), 0.0, 0.35, {"coat": 0.3}),
    "orb_label": ((0.92, 0.78, 0.12), 0.0, 0.5, {}),
    "orb_text": ((0.02, 0.02, 0.02), 0.0, 0.6, {}),
    "unit_white": ((0.78, 0.79, 0.77), 0.0, 0.55, {}),
    "unit_panel": ((0.55, 0.57, 0.6), 0.3, 0.45, {}),
    "site_status": ((1.0, 0.62, 0.1), 0.0, 0.4, {"emit": 4.0}),
}


def make_material(name, spec):
    color, metallic, roughness, extra = spec
    mat = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    if mat.node_tree is None:
        mat.use_nodes = True
    bsdf = mat.node_tree.nodes["Principled BSDF"]
    bsdf.inputs["Base Color"].default_value = (*color, 1.0)
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = roughness
    if extra.get("coat"):
        bsdf.inputs["Coat Weight"].default_value = extra["coat"]
        bsdf.inputs["Coat Roughness"].default_value = 0.08
    if extra.get("aniso"):
        bsdf.inputs["Anisotropic"].default_value = extra["aniso"]
    if extra.get("glass"):
        bsdf.inputs["Transmission Weight"].default_value = 1.0
        bsdf.inputs["IOR"].default_value = 1.5
    if extra.get("emit"):
        bsdf.inputs["Emission Color"].default_value = (*color, 1.0)
        bsdf.inputs["Emission Strength"].default_value = extra["emit"]
    mat.diffuse_color = (*color, 1.0)
    return mat


class Part:
    """Accumulates geometry for one part in a bmesh, with named materials."""

    def __init__(self, name):
        self.name = name
        self.bm = bmesh.new()
        self.materials: list[str] = []

    def mat(self, name):
        if name not in self.materials:
            self.materials.append(name)
        return self.materials.index(name)

    def _faces(self, faces, material):
        index = self.mat(material)
        for f in faces:
            f.material_index = index

    def revolve(self, profile, material, segments=48, matrix=None, closed=True):
        """Revolve an (r, z) profile about z. Points with r = 0 become poles."""
        bm, m = self.bm, matrix or Matrix.Identity(4)
        angles = [2 * math.pi * k / segments for k in range(segments)]
        rings = []
        for r, z in profile:
            if r < 1e-9:
                rings.append([bm.verts.new(m @ Vector((0.0, 0.0, z)))])
            else:
                rings.append([bm.verts.new(m @ Vector((r * math.cos(a), r * math.sin(a), z))) for a in angles])
        pairs = list(zip(rings, rings[1:]))
        if closed:
            pairs.append((rings[-1], rings[0]))
        faces = []
        for a, b in pairs:
            if len(a) == 1 and len(b) == 1:
                continue
            if len(a) == 1:
                faces += [bm.faces.new((a[0], b[k], b[(k + 1) % segments])) for k in range(segments)]
            elif len(b) == 1:
                faces += [bm.faces.new((a[k], a[(k + 1) % segments], b[0])) for k in range(segments)]
            else:
                faces += [
                    bm.faces.new((a[k], a[(k + 1) % segments], b[(k + 1) % segments], b[k]))
                    for k in range(segments)
                ]
        self._faces(faces, material)
        return faces

    def cylinder(self, r, z0, z1, material, segments=48, matrix=None, chamfer=0.0):
        c = min(chamfer, r * 0.4, (z1 - z0) * 0.4)
        if c > 0:
            profile = [(0, z0), (r - c, z0), (r, z0 + c), (r, z1 - c), (r - c, z1), (0, z1)]
        else:
            profile = [(0, z0), (r, z0), (r, z1), (0, z1)]
        return self.revolve(profile, material, segments, matrix)

    def ring(self, r0, r1, z0, z1, material, segments=48, matrix=None):
        return self.revolve([(r0, z0), (r1, z0), (r1, z1), (r0, z1)], material, segments, matrix)

    def prism(self, outline, y0, y1, material, bevel=0.0, matrix=None):
        """Extrude a closed (x, z) outline between y0 and y1, optionally placed by `matrix`."""
        bm, m = self.bm, matrix or Matrix.Identity(4)
        front = [bm.verts.new(m @ Vector((x, y0, z))) for x, z in outline]
        back = [bm.verts.new(m @ Vector((x, y1, z))) for x, z in outline]
        n = len(outline)
        faces = [bm.faces.new(front[::-1]), bm.faces.new(back)]
        faces += [bm.faces.new((front[k], front[(k + 1) % n], back[(k + 1) % n], back[k])) for k in range(n)]
        self._faces(faces, material)
        if bevel:
            edges = [e for e in {e for f in faces for e in f.edges} if e.calc_face_angle(0.0) > 0.6]
            out = bmesh.ops.bevel(bm, geom=edges, offset=bevel, segments=2, affect="EDGES", profile=0.5, clamp_overlap=True)
            self._faces(out["faces"], material)
        return faces

    def box(self, lo, hi, material, bevel=0.0, segments=2, placement=None):
        """Axis-aligned box from lo to hi, optionally moved by a rigid `placement` matrix."""
        bm = self.bm
        center = [(a + b) / 2 for a, b in zip(lo, hi)]
        size = [b - a for a, b in zip(lo, hi)]
        matrix = (placement or Matrix.Identity(4)) @ Matrix.Translation(center) @ Matrix.Diagonal((*size, 1.0))
        result = bmesh.ops.create_cube(bm, size=1.0, matrix=matrix)
        verts = result["verts"]
        faces = list({f for v in verts for f in v.link_faces})
        self._faces(faces, material)
        if bevel:
            edges = list({e for v in verts for e in v.link_edges})
            out = bmesh.ops.bevel(
                bm, geom=edges, offset=min(bevel, min(size) * 0.45), segments=segments,
                affect="EDGES", profile=0.5, clamp_overlap=True,
            )
            self._faces(out["faces"], material)
        return faces

    def text(self, body, size, matrix, material, depth=0.0004):
        curve = bpy.data.curves.new("tmp_text", type="FONT")
        curve.body = body
        curve.size = size
        curve.extrude = depth
        curve.align_x = "CENTER"
        curve.align_y = "CENTER"
        obj = bpy.data.objects.new("tmp_text", curve)
        bpy.context.scene.collection.objects.link(obj)
        depsgraph = bpy.context.evaluated_depsgraph_get()
        mesh = bpy.data.meshes.new_from_object(obj.evaluated_get(depsgraph))
        index = self.mat(material)
        lookup = [self.bm.verts.new(matrix @ v.co) for v in mesh.vertices]
        for poly in mesh.polygons:
            try:
                f = self.bm.faces.new([lookup[i] for i in poly.vertices])
                f.material_index = index
            except ValueError:
                pass
        bpy.data.objects.remove(obj)
        bpy.data.curves.remove(curve)
        bpy.data.meshes.remove(mesh)

    def bolts(self, count, radius, z, material, r=0.0035, h=0.003, matrix=None, phase=0.0):
        m = matrix or Matrix.Identity(4)
        for k in range(count):
            a = phase + 2 * math.pi * k / count
            place = m @ Matrix.Translation((radius * math.cos(a), radius * math.sin(a), 0.0))
            self.cylinder(r, z, z + h, material, segments=6, matrix=place)

    def build(self):
        bm = self.bm
        bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-7)
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        for f in bm.faces:
            f.smooth = True
        for e in bm.edges:
            if not e.is_manifold or e.calc_face_angle(math.pi) > math.radians(38):
                e.smooth = False
        mesh = bpy.data.meshes.new(self.name)
        bm.to_mesh(mesh)
        bm.free()
        for name in self.materials:
            mesh.materials.append(bpy.data.materials[name])
        obj = bpy.data.objects.new(self.name, mesh)
        bpy.context.scene.collection.objects.link(obj)
        return obj


def rot(axis, angle):
    return Matrix.Rotation(angle, 4, axis)


def at(x=0.0, y=0.0, z=0.0):
    return Matrix.Translation((x, y, z))


Y_AXIS = rot("X", -math.pi / 2)  # maps local z onto +y


def foot():
    """Magnetic foot: an annular electromagnet around an open bore.

    The electromagnet is a pot core seen end-on: an outer and an inner steel pole ring with
    the coil between them. Flux closes through the steel disc under the ring, so the centre
    carries no magnetic load and stays open. A tool carriage on a lead-screw linear actuator
    runs in the bore and pushes the tool out through the face (stroke TOOL_STROKE)."""
    p = Part("foot")
    # Pole rings and coil: the magnetic face is the annulus from r = 0.058 m to the rim.
    p.revolve([(0.078, 0.0), (0.0875, 0.0), (0.09, 0.0025), (0.09, 0.016), (0.078, 0.016)], "orb_dark", 72)
    p.revolve([(0.058, 0.0), (0.066, 0.0), (0.066, 0.016), (0.058, 0.016)], "orb_dark", 72)
    p.ring(0.066, 0.078, 0.0015, 0.016, "orb_copper", 72)
    for r in (0.0688, 0.0718, 0.0748):
        p.ring(r, r + 0.0007, 0.0009, 0.0016, "orb_dark", 72)  # winding layers seen through the potting
    # Housing with an accent stripe and bolts.
    p.revolve([(0.058, 0.016), (0.0885, 0.016), (0.0885, 0.05), (0.083, 0.058), (0.058, 0.058)], "orb_white", 72)
    p.ring(0.0885, 0.0893, 0.026, 0.034, "orb_accent", 72)
    p.bolts(8, 0.074, 0.058, "orb_steel", phase=math.pi / 8)
    # Open bore: liner, the actuator deck with the screw bushing, and the top plate that
    # carries the J1 yaw drive. The motor and nut sit in the yaw drive above the deck.
    p.ring(BORE_R, 0.0585, 0.0, 0.05, "orb_dark", 64)
    p.ring(0.011, 0.0585, 0.05, 0.058, "orb_dark", 64)
    p.ring(0.011, 0.016, 0.046, 0.05, "orb_steel", 32)
    for x in (-0.017, 0.017):
        p.ring(0.0045, 0.0075, 0.047, 0.05, "orb_steel", 20, at(x, 0.0, 0.0))  # guide-rod bushings
    for k in range(6):  # bore lights for the palm camera
        a = 2 * math.pi * k / 6 + math.pi / 6
        p.cylinder(0.0025, 0.0, 0.002, "orb_led", 12, at(0.047 * math.cos(a), 0.047 * math.sin(a), 0.048))
    p.ring(0.011, 0.068, 0.058, 0.06, "orb_dark", 64)
    # Side connector with a status light.
    p.box((0.083, -0.013, 0.021), (0.097, 0.013, 0.039), "orb_dark", bevel=0.002)
    p.cylinder(0.004, 0.0, 0.004, "orb_led", 16, at(0.097, 0.0, 0.030) @ rot("Y", math.pi / 2))
    p.cylinder(0.0035, 0.0, 0.005, "orb_steel", 12, at(0.097, -0.007, 0.030) @ rot("Y", math.pi / 2))
    p.cylinder(0.0035, 0.0, 0.005, "orb_steel", 12, at(0.097, 0.007, 0.030) @ rot("Y", math.pi / 2))
    return p


def wrist():
    p = Part("wrist")
    p.revolve([(0.0, 0.0), (0.064, 0.0), (0.064, 0.008), (0.061, 0.011), (0.0, 0.011)], "orb_dark", 64)
    p.revolve([(0.0, 0.011), (0.0585, 0.011), (0.0585, 0.034), (0.052, 0.044), (0.03, 0.05), (0.0, 0.05)], "orb_white", 64)
    p.ring(0.0585, 0.0592, 0.017, 0.023, "orb_accent", 64)
    p.bolts(6, 0.061, 0.008, "orb_steel", r=0.003, h=0.0025)
    p.cylinder(0.026, 0.045, 0.08, "orb_dark", 32)
    # Pitch knuckle: rounded drum along y, centered at z = WRIST_L. Compact so it clears
    # the fork plates of the next link at any lateral tilt (J5).
    knuckle = at(0, 0, WRIST_L) @ Y_AXIS
    p.revolve([(0.0, -0.030), (0.039, -0.030), (0.046, -0.023), (0.046, 0.023), (0.039, 0.030), (0.0, 0.030)], "orb_white", 56, knuckle)
    p.ring(0.0465, 0.0472, -0.006, 0.006, "orb_accent", 56, knuckle)
    for side in (-1, 1):
        cap = at(0, 0, WRIST_L) @ Y_AXIS @ at(0, 0, side * 0.030)
        p.cylinder(0.026, -0.004, 0.004, "orb_dark", 40, cap, chamfer=0.0015)
        p.bolts(6, 0.019, 0.003 if side > 0 else -0.006, "orb_steel", r=0.0025, h=0.003, matrix=cap)
    return p


def fork(p, z_center, direction):
    """Clevis around a pitch joint at z_center; plates extend toward +z if direction > 0."""
    s = direction
    arc = [(0.05 * math.cos(a), z_center - s * 0.05 * math.sin(a)) for a in [math.pi * k / 16 for k in range(17)]]
    outline = [(0.05, z_center + s * 0.078)] + arc + [(-0.05, z_center + s * 0.078)]
    if s < 0:
        outline = outline[::-1]
    for y0, y1 in ((0.055, 0.068), (-0.068, -0.055)):
        p.prism(outline, y0, y1, "orb_white", bevel=0.002)
    for side in (-1, 1):
        cap = at(0, 0, z_center) @ Y_AXIS @ at(0, 0, side * 0.068)
        p.cylinder(0.023, -0.0001 if side > 0 else -0.005, 0.005 if side > 0 else 0.0001, "orb_dark", 40, cap, chamfer=0.0015)
        p.bolts(5, 0.016, 0.004 if side > 0 else -0.008, "orb_steel", r=0.0022, h=0.003, matrix=cap)
    lo, hi = sorted((z_center + s * 0.066, z_center + s * 0.092))
    p.box((-0.05, -0.068, lo), (0.05, 0.068, hi), "orb_white", bevel=0.006, segments=3)
    collar = [(0.0, z_center + s * 0.090), (0.05, z_center + s * 0.090), (0.05, z_center + s * 0.099), (0.043, z_center + s * 0.112), (0.0, z_center + s * 0.112)]
    p.revolve(collar if s > 0 else collar[::-1], "orb_dark", 48)


def tube(p, z0, z1):
    p.cylinder(0.042, z0, z1, "orb_white", 48)
    for z in (z0 + 0.02, z1 - 0.03):
        p.ring(0.0418, 0.0428, z, z + 0.008, "orb_accent", 48)
    mid = (z0 + z1) / 2
    p.ring(0.0418, 0.0432, mid - 0.045, mid + 0.045, "orb_band", 48)
    # Harness along the tube with clips.
    p.cylinder(0.0055, z0 + 0.01, z1 - 0.01, "orb_dark", 12, at(-0.047, 0.0, 0.0))
    for z in [z0 + 0.04 + k * 0.09 for k in range(int((z1 - z0 - 0.06) / 0.09) + 1)]:
        p.box((-0.054, -0.009, z - 0.006), (-0.041, 0.009, z + 0.006), "orb_steel", bevel=0.0015)
    # Label plate with the project name.
    p.box((0.0395, -0.012, mid + 0.06), (0.044, 0.012, mid + 0.15), "orb_dark", bevel=0.0012)
    along_tube = Matrix(((0, 0, 1, 0), (0, -1, 0, 0), (1, 0, 0, 0), (0, 0, 0, 1)))  # text x -> +z, face -> +x
    p.text("ORBİS", 0.016, at(0.0445, 0.0, mid + 0.105) @ along_tube, "orb_white")


def link_a():
    p = Part("link_a")
    fork(p, 0.0, +1)
    tube(p, 0.112, LINK_L - 0.04)
    knuckle = at(0, 0, LINK_L) @ Y_AXIS
    p.revolve([(0.0, -0.047), (0.042, -0.047), (0.048, -0.041), (0.048, 0.041), (0.042, 0.047), (0.0, 0.047)], "orb_white", 56, knuckle)
    for side in (-1, 1):
        cap = knuckle @ at(0, 0, side * 0.047)
        p.cylinder(0.031, -0.003, 0.003, "orb_dark", 40, cap, chamfer=0.001)
        p.ring(0.031, 0.037, -0.0025 if side < 0 else -0.0005, 0.0025 if side > 0 else 0.0005, "orb_accent", 40, cap)
    return p


def link_b():
    p = Part("link_b")
    fork(p, 0.0, +1)
    tube(p, 0.112, LINK_L - 0.112)
    fork(p, LINK_L, -1)
    return p


def carriage(p):
    """Tool carriage on the foot's linear actuator. Retracted, its plate sits just under the
    actuator deck and the lead screw and two guide rods run up through the deck into the
    wrist; extended by TOOL_STROKE, the plate clears the magnetic face. Every tool head mounts
    under this plate."""
    p.revolve([(0.0, 0.038), (0.050, 0.038), (0.052, 0.040), (0.052, 0.045), (0.050, 0.047), (0.0, 0.047)], "orb_white", 64)
    p.ring(0.0522, 0.0528, 0.0405, 0.0445, "orb_accent", 64)
    p.cylinder(0.012, 0.047, 0.052, "orb_dark", 32)  # lead-screw nut
    p.cylinder(0.007, 0.052, 0.13, "orb_steel", 24)  # lead screw
    for x in (-0.017, 0.017):
        p.cylinder(0.004, 0.047, 0.13, "orb_steel", 16, at(x, 0.0, 0.0))  # guide rods


def camera():
    p = Part("camera")
    carriage(p)
    p.revolve([(0.0, 0.006), (0.033, 0.006), (0.034, 0.012), (0.034, 0.036), (0.031, 0.038), (0.0, 0.038)], "orb_dark", 48)
    p.ring(0.021, 0.033, 0.0, 0.0065, "orb_steel", 48)
    p.revolve([(0.0, 0.0012), (0.009, 0.0018), (0.016, 0.0042), (0.0205, 0.0075), (0.0, 0.0075)], "orb_glass", 48)
    for k in range(8):
        a = 2 * math.pi * k / 8 + math.pi / 8
        p.cylinder(0.0028, -0.0004, 0.002, "orb_led", 12, at(0.027 * math.cos(a), 0.027 * math.sin(a), 0.0))
    return p


def fastener():
    p = Part("fastener")
    carriage(p)
    p.revolve([(0.0, 0.018), (0.032, 0.018), (0.033, 0.024), (0.033, 0.036), (0.03, 0.038), (0.0, 0.038)], "orb_dark", 48)
    p.ring(0.0332, 0.0338, 0.026, 0.031, "orb_accent", 48)
    p.revolve([(0.0, 0.007), (0.017, 0.007), (0.031, 0.018), (0.0, 0.018)], "orb_steel", 48)
    p.cylinder(0.0135, 0.0004, 0.0075, "orb_steel", 6, chamfer=0.0008)
    p.cylinder(0.0075, -0.0002, 0.0006, "orb_text", 6)
    return p


FINGER_L = 0.040  # hinge to fingertip
HINGE_X, HINGE_Z = 0.044, 0.017  # finger hinge axes (along y), retracted frame


def gripper_part(name, fold):
    """Two-finger parallel gripper with folding fingers, on the tool carriage.

    Both jaws ride one rail under the carriage and close symmetrically (a left- and right-hand
    screw in the rail housing). Each finger hangs from a hinge at the outer end of its jaw.
    Stowed, the fingers fold flat under the rail, pointing at the centre, so their length is
    set by the bore's diameter rather than the foot's height. Once the carriage has pushed the
    hinges out of the face, each hinge motor swings its finger 90 degrees down. The sweep stays
    inside the bore's footprint. fold = 1 is stowed, 0 is open; shown with the jaws fully open
    (72 mm between the pads). A palm camera between the jaws lines up the grasp."""
    p = Part(name)
    carriage(p)
    p.box((-0.041, -0.016, 0.032), (0.041, 0.016, 0.038), "orb_dark", bevel=0.0018)  # rail housing
    p.box((-0.039, -0.0045, 0.0315), (0.039, 0.0045, 0.0322), "orb_steel")  # rail
    p.cylinder(0.0085, 0.0305, 0.0322, "orb_dark", 24)
    p.revolve([(0.0, 0.0298), (0.0055, 0.0302), (0.0068, 0.0315), (0.0, 0.0315)], "orb_glass", 24)
    for s in (-1, 1):
        x0, x1 = sorted((s * 0.024, s * 0.048))
        p.box((x0, -0.015, 0.0265), (x1, 0.015, 0.0322), "orb_steel", bevel=0.0015)  # jaw carriage
        c0, c1 = sorted((s * 0.038, s * 0.0495))
        for y0, y1 in ((-0.015, -0.0125), (0.0125, 0.015)):
            p.box((c0, y0, 0.0125), (c1, y1, 0.0268), "orb_steel", bevel=0.0008)  # hinge cheeks
        hinge = at(s * HINGE_X, 0.0, HINGE_Z) @ rot("Y", s * fold * math.pi / 2)
        p.cylinder(0.0028, -0.015, 0.015, "orb_dark", 16, at(s * HINGE_X, 0.0, HINGE_Z) @ Y_AXIS)  # hinge pin
        p.cylinder(0.0045, -0.012, 0.012, "orb_dark", 24, hinge @ Y_AXIS)  # finger knuckle with its motor
        # Finger in its hinge frame: hanging down (-z), inner face toward the centre.
        outline = [(-0.008, 0.0), (0.0, 0.0), (0.0, -FINGER_L + 0.008), (-0.003, -FINGER_L), (-0.008, -FINGER_L)]
        if s < 0:
            outline = [(-x, z) for x, z in outline][::-1]
        p.prism(outline, -0.012, 0.012, "orb_white", bevel=0.0012, matrix=hinge)
        pad0, pad1 = sorted((s * -0.0093, s * -0.008))
        p.box((pad0, -0.0105, -FINGER_L + 0.004), (pad1, 0.0105, -0.010), "orb_rubber", bevel=0.0004, placement=hinge)
        a0, a1 = sorted((0.0, s * 0.0005))
        p.box((a0, -0.005, -0.022), (a1, 0.005, -0.012), "orb_accent", placement=hinge)
    return p


def gripper():
    return gripper_part("gripper", 1.0)


def gripper_half():
    return gripper_part("gripper_half", 0.5)


def gripper_open():
    return gripper_part("gripper_open", 0.0)


def unit():
    p = Part("unit")
    p.box((-0.15, -0.15, 0.0), (0.15, 0.15, 0.011), "orb_dark", bevel=0.004)
    p.box((-0.16, -0.16, 0.010), (0.16, 0.16, 0.150), "unit_white", bevel=0.009, segments=3)
    # Seams around the body.
    for z in (0.045, 0.115):
        p.box((-0.1615, -0.1615, z), (0.1615, 0.1615, z + 0.003), "unit_panel")
    p.box((-0.14, -0.14, 0.149), (0.14, 0.14, 0.154), "unit_panel", bevel=0.002)
    # Handle, grapple disc, connectors, label, bolts.
    for x in (-0.085, 0.085):
        p.cylinder(0.008, 0.153, 0.171, "orb_steel", 20, at(x, 0.095, 0.0))
    p.cylinder(0.0085, -0.095, 0.095, "orb_steel", 24, at(0.0, 0.095, 0.171) @ rot("Y", math.pi / 2))
    p.revolve([(0.0, 0.153), (0.042, 0.153), (0.042, 0.158), (0.039, 0.161), (0.0, 0.161)], "orb_disc", 48, at(0.0, -0.025, 0.0))
    p.ring(0.044, 0.048, 0.153, 0.158, "orb_dark", 48, at(0.0, -0.025, 0.0))
    p.box((0.06, -0.125, 0.153), (0.13, -0.065, 0.158), "orb_dark", bevel=0.002)
    for k in range(3):
        p.cylinder(0.0085, 0.157, 0.168, "orb_steel", 20, at(0.075 + 0.025 * k, -0.095, 0.0), chamfer=0.001)
    p.box((-0.13, -0.132, 0.153), (-0.03, -0.1, 0.1545), "orb_label")
    p.text("ORBİS CU-1", 0.012, at(-0.08, -0.116, 0.1547), "orb_text", depth=0.0002)
    for x in (-0.125, 0.125):
        for y in (-0.125, 0.125):
            p.cylinder(0.0045, 0.153, 0.157, "orb_steel", 6, at(x, y, 0.0))
    return p


def disc():
    p = Part("disc")
    p.revolve([(0.0745, 0.0), (0.085, 0.0), (0.085, 0.0006), (0.082, 0.0012), (0.0745, 0.0012)], "orb_dark", 64)
    p.revolve([(0.0, 0.0), (0.0745, 0.0), (0.0745, 0.001), (0.072, 0.0015), (0.0, 0.0015)], "orb_disc", 64)
    p.ring(0.010, 0.0135, 0.0014, 0.0019, "orb_dark", 32)
    p.bolts(4, 0.0795, 0.0011, "orb_steel", r=0.0028, h=0.0008, phase=math.pi / 4)
    return p


def site():
    p = Part("site")
    p.box((-0.2, -0.2, 0.0), (0.2, 0.2, 0.008), "orb_dark", bevel=0.003)
    p.box((-0.165, -0.165, 0.007), (0.165, 0.165, 0.0105), "unit_panel", bevel=0.0015)
    for sx in (-1, 1):
        for sy in (-1, 1):
            x0, y0 = sx * 0.166, sy * 0.166
            p.box((min(x0, x0 + sx * 0.022), min(y0 - sy * 0.06, y0), 0.008), (max(x0, x0 + sx * 0.022), max(y0 - sy * 0.06, y0), 0.042), "orb_accent", bevel=0.003)
            p.box((min(x0 - sx * 0.06, x0), min(y0, y0 + sy * 0.022), 0.008), (max(x0 - sx * 0.06, x0), max(y0, y0 + sy * 0.022), 0.042), "orb_accent", bevel=0.003)
    p.box((-0.05, -0.03, 0.01), (0.05, 0.03, 0.026), "orb_dark", bevel=0.002)
    for x in (-0.03, -0.01, 0.01, 0.03):
        p.cylinder(0.0035, 0.025, 0.034, "orb_copper", 12, at(x, 0.0, 0.0))
    p.box((-0.1, 0.172, 0.008), (0.1, 0.186, 0.0135), "site_status", bevel=0.001)
    for x in (-0.19, 0.19):
        p.box((x - 0.006, -0.19, 0.008), (x + 0.006, 0.19, 0.0088), "orb_label")
    return p


def tool_holder():
    p = Part("tool_holder")
    p.box((-0.08, -0.08, 0.0), (0.08, 0.08, 0.006), "orb_dark", bevel=0.002)
    p.revolve([(0.0545, 0.006), (0.0625, 0.006), (0.0625, 0.067), (0.0605, 0.07), (0.0565, 0.07), (0.0545, 0.067)], "orb_white", 56)
    p.cylinder(0.0545, 0.005, 0.01, "orb_dark", 56)
    p.box((-0.065, -0.077, 0.0055), (0.065, -0.064, 0.0068), "orb_label")
    return p


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    for name, spec in MATERIALS.items():
        make_material(name, spec)
    builders = [foot, wrist, link_a, link_b, camera, fastener, gripper, gripper_half, gripper_open, unit, disc,
                site, tool_holder]
    objects = [b().build() for b in builders]
    stl_dir = OUT / "stl"
    stl_dir.mkdir(parents=True, exist_ok=True)
    for obj in objects:
        for other in objects:
            other.select_set(other is obj)
        bpy.context.view_layer.objects.active = obj
        path = stl_dir / f"{obj.name}.stl"
        bpy.ops.wm.stl_export(
            filepath=str(path), export_selected_objects=True, ascii_format=False,
            apply_modifiers=True, global_scale=1.0, forward_axis="Y", up_axis="Z",
        )
        tris = sum(len(p.vertices) - 2 for p in obj.data.polygons)
        print(f"{obj.name}: {tris} triangles, {path.stat().st_size / 1024:.0f} kB")
    for obj in objects:
        obj.use_fake_user = True
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=str(OUT / "station_parts.blend"), compress=True)
    print("saved", OUT / "station_parts.blend")


if __name__ == "__main__":
    main()
