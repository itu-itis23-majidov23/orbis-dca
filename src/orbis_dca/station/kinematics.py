"""Kinematics of the dual-ended magnetic walking arm.

The arm is 1.50 m long when straight. Both ends are identical magnetic feet with a tool
socket in the middle. Joints, from foot A to foot B:

    J1 yaw about foot A's normal
    J2 pitch (shoulder A)
    J3 pitch (elbow)
    J4 pitch (shoulder B)
    J5 lateral tilt (shoulder B, same point as J4)
    J6 yaw about foot B's normal

Frames. A sole frame has its origin at the center of the magnetic face and its z axis along
the surface normal, pointing away from the surface into the arm. A latched foot's sole frame
z axis therefore equals the disc normal. Body frames, used for rendering, chain as:

    foot_a    = sole A
    wrist_a   = foot_a  * T(0, 0, FOOT_H) * Rz(q1)
    link1     = wrist_a * T(0, 0, WRIST_L) * Ry(q2)
    link2     = link1   * T(0, 0, LINK_L) * Ry(q3)
    wrist_b1  = link2   * T(0, 0, LINK_L) * Ry(q4)
    wrist_b   = wrist_b1 * Rx(q5)
    foot_b    = wrist_b * T(0, 0, WRIST_L) * Rz(q6)
    sole B    = foot_b  * T(0, 0, FOOT_H) * Rx(pi)

Each body's geometry extends along its local +z. The shoulder points (J2 and J4) sit
SHOULDER_H = FOOT_H + WRIST_L above their soles along the normal.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

FOOT_H = 0.06
WRIST_L = 0.10
LINK_L = 0.59
SHOULDER_H = FOOT_H + WRIST_L
ARM_LENGTH = 2 * (FOOT_H + WRIST_L + LINK_L)

FOOT_R = 0.09
WRIST_R = 0.06
LINK_R = 0.05

PITCH_LIMIT = np.radians(125.0)
ELBOW_LIMIT = np.radians(155.0)
TILT_LIMIT = np.radians(90.0)

MIN_SPAN = 2 * LINK_L * np.sin((np.pi - ELBOW_LIMIT) / 2) + 0.02  # shoulder-to-shoulder
MAX_SPAN = 2 * LINK_L - 0.06
STEP_MAX = 1.12  # planner limit on shoulder distance between latched feet, with margin
STEP_MIN = 0.34

BODIES = ("foot_a", "wrist_a", "link1", "link2", "wrist_b1", "wrist_b", "foot_b")
EYE = np.eye(3)


def rot_x(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rot_y(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rot_z(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


FLIP = rot_x(np.pi)


def unit(v: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(v))
    return v / n if n > 1e-12 else v


def frame(normal: np.ndarray, heading: np.ndarray) -> np.ndarray:
    """Rotation with z along `normal` and x along `heading` projected onto the surface."""
    z = unit(np.asarray(normal, dtype=float))
    x = np.asarray(heading, dtype=float) - z * float(np.dot(heading, z))
    if np.linalg.norm(x) < 1e-9:
        helper = np.array([1.0, 0.0, 0.0]) if abs(z[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
        x = helper - z * float(np.dot(helper, z))
    x = unit(x)
    return np.column_stack((x, np.cross(z, x), z))


@dataclass(frozen=True)
class Pose:
    R: np.ndarray
    p: np.ndarray

    def __matmul__(self, other: "Pose") -> "Pose":
        return Pose(self.R @ other.R, self.p + self.R @ other.p)

    def inverse(self) -> "Pose":
        return Pose(self.R.T, -self.R.T @ self.p)


def _t(z: float) -> Pose:
    return Pose(EYE, np.array([0.0, 0.0, z]))


def _r(R: np.ndarray) -> Pose:
    return Pose(R, np.zeros(3))


def forward(q: np.ndarray, base: Pose) -> tuple[list[Pose], Pose]:
    """Body poses (in BODIES order) and the sole B frame, with foot A at `base`."""
    foot_a = base
    wrist_a = foot_a @ _t(FOOT_H) @ _r(rot_z(q[0]))
    link1 = wrist_a @ _t(WRIST_L) @ _r(rot_y(q[1]))
    link2 = link1 @ _t(LINK_L) @ _r(rot_y(q[2]))
    wrist_b1 = link2 @ _t(LINK_L) @ _r(rot_y(q[3]))
    wrist_b = wrist_b1 @ _r(rot_x(q[4]))
    foot_b = wrist_b @ _t(WRIST_L) @ _r(rot_z(q[5]))
    sole_b = foot_b @ _t(FOOT_H) @ _r(FLIP)
    return [foot_a, wrist_a, link1, link2, wrist_b1, wrist_b, foot_b], sole_b


def solve(base: Pose, sole_b: np.ndarray, normal_b: np.ndarray, q6: float = 0.0) -> np.ndarray | None:
    """Joint angles that put foot B's sole at `sole_b` facing `normal_b`, foot A at `base`.

    Elbow points away from the surfaces. Returns None outside reach or joint limits.
    """
    shoulder_b = base.R.T @ (sole_b + SHOULDER_H * unit(normal_b) - base.p)
    v = shoulder_b - np.array([0.0, 0.0, SHOULDER_H])
    q1 = float(np.arctan2(v[1], v[0]))
    u_t, w_t = float(np.hypot(v[0], v[1])), float(v[2])
    span = float(np.hypot(u_t, w_t))
    if not MIN_SPAN - 1e-6 <= span <= MAX_SPAN + 1e-6:
        return None
    cos3 = np.clip((span * span - 2 * LINK_L * LINK_L) / (2 * LINK_L * LINK_L), -1.0, 1.0)
    q3 = float(np.arccos(cos3))
    q2 = float(np.arctan2(u_t, w_t) - np.arctan2(LINK_L * np.sin(q3), LINK_L * (1.0 + cos3)))
    # Wrist B must point from the shoulder into the surface: direction -normal_b, in the arm plane frame.
    plane = rot_z(q1).T @ base.R.T
    d = plane @ (-unit(normal_b))
    tilt = float(np.arcsin(np.clip(-d[1], -1.0, 1.0)))
    beta = float(np.arctan2(d[0], d[2]))
    q4 = float(np.arctan2(np.sin(beta - q2 - q3), np.cos(beta - q2 - q3)))
    q = np.array([q1, q2, q3, q4, tilt, q6])
    if abs(q2) > PITCH_LIMIT or q3 > ELBOW_LIMIT or abs(q4) > PITCH_LIMIT or abs(tilt) > TILT_LIMIT:
        return None
    return q


def heading_toward(sole: np.ndarray, normal: np.ndarray, other_shoulder: np.ndarray) -> np.ndarray:
    """Foot yaw that points the foot's x axis at the other shoulder, along the surface."""
    return frame(normal, other_shoulder - (sole + SHOULDER_H * unit(normal)))


def solve_from_b(
    sole_b: Pose, sole_a: np.ndarray, normal_a: np.ndarray
) -> tuple[Pose, np.ndarray] | None:
    """Configuration with foot B latched at `sole_b` and foot A's sole at `sole_a`, `normal_a`.

    Foot A's yaw follows the arm (J1 near zero). J6 is set so foot B keeps its latched yaw.
    """
    shoulder_b = sole_b.p + SHOULDER_H * sole_b.R[:, 2]
    base = Pose(heading_toward(sole_a, normal_a, shoulder_b), np.asarray(sole_a, dtype=float))
    q = solve(base, sole_b.p, sole_b.R[:, 2])
    if q is None:
        return None
    _, reached = forward(q, base)
    x_now, x_want = reached.R[:, 0], sole_b.R[:, 0]
    # Rotating J6 by +a turns foot B's x axis by -a about its normal, because of the flip.
    q[5] = float(np.arctan2(np.dot(np.cross(x_want, x_now), sole_b.R[:, 2]), np.dot(x_now, x_want)))
    return base, q


def configure(
    anchor: str, anchor_pose: Pose, free_sole: np.ndarray, free_normal: np.ndarray
) -> tuple[Pose, np.ndarray] | None:
    """Base pose of foot A and joints, given which foot is latched and where the free foot is."""
    if anchor == "a":
        q = solve(anchor_pose, free_sole, free_normal)
        return None if q is None else (anchor_pose, q)
    return solve_from_b(anchor_pose, free_sole, free_normal)


def reachable(anchor: str, anchor_pose: Pose, soles: np.ndarray, normals: np.ndarray) -> np.ndarray:
    """Vectorized check that `configure` would succeed for each (sole, normal) of the free foot.

    Same geometry as `solve` / `solve_from_b`, evaluated for many samples at once.
    """
    soles = np.atleast_2d(np.asarray(soles, dtype=float))
    normals = np.atleast_2d(np.asarray(normals, dtype=float))
    normals = normals / np.linalg.norm(normals, axis=1, keepdims=True)
    n_anchor = anchor_pose.R[:, 2]
    s_anchor = anchor_pose.p + SHOULDER_H * n_anchor
    s_free = soles + SHOULDER_H * normals
    if anchor == "a":
        # Foot A fixed: the free foot is B. Work in foot A's frame.
        v = (s_free - s_anchor) @ anchor_pose.R
        q1 = np.arctan2(v[:, 1], v[:, 0])
        u_t, w_t = np.hypot(v[:, 0], v[:, 1]), v[:, 2]
        c1, s1 = np.cos(q1), np.sin(q1)
        d_local = (-normals) @ anchor_pose.R
        d = np.column_stack((c1 * d_local[:, 0] + s1 * d_local[:, 1], -s1 * d_local[:, 0] + c1 * d_local[:, 1], d_local[:, 2]))
    else:
        # Foot B fixed: the free foot is A, whose yaw follows the arm (J1 = 0).
        n_a = normals
        rel = s_anchor - s_free
        w_t = (rel * n_a).sum(axis=1)
        horizontal = rel - w_t[:, None] * n_a
        u_t = np.linalg.norm(horizontal, axis=1)
        x = horizontal / np.maximum(u_t, 1e-12)[:, None]
        y = np.cross(n_a, x)
        nb = -n_anchor
        d = np.column_stack(((x * nb).sum(axis=1), (y * nb).sum(axis=1), (n_a * nb).sum(axis=1)))
    span = np.hypot(u_t, w_t)
    ok = (span >= MIN_SPAN - 1e-6) & (span <= MAX_SPAN + 1e-6)
    cos3 = np.clip((span * span - 2 * LINK_L * LINK_L) / (2 * LINK_L * LINK_L), -1.0, 1.0)
    q3 = np.arccos(cos3)
    q2 = np.arctan2(u_t, w_t) - q3 / 2.0
    tilt = np.arcsin(np.clip(-d[:, 1], -1.0, 1.0))
    beta = np.arctan2(d[:, 0], d[:, 2])
    q4 = np.arctan2(np.sin(beta - q2 - q3), np.cos(beta - q2 - q3))
    return ok & (np.abs(q2) <= PITCH_LIMIT) & (q3 <= ELBOW_LIMIT) & (np.abs(q4) <= PITCH_LIMIT) & (np.abs(tilt) <= TILT_LIMIT)


def elbows(anchor: str, anchor_pose: Pose, soles: np.ndarray, normals: np.ndarray) -> np.ndarray:
    """Elbow positions for many free-foot samples (same solution as `configure`)."""
    soles = np.atleast_2d(np.asarray(soles, dtype=float))
    normals = np.atleast_2d(np.asarray(normals, dtype=float))
    normals = normals / np.linalg.norm(normals, axis=1, keepdims=True)
    n_anchor = anchor_pose.R[:, 2]
    s_anchor = anchor_pose.p + SHOULDER_H * n_anchor
    s_free = soles + SHOULDER_H * normals
    if anchor == "a":
        root, up, rel = np.broadcast_to(s_anchor, s_free.shape), np.broadcast_to(n_anchor, s_free.shape), s_free - s_anchor
    else:
        root, up, rel = s_free, normals, s_anchor - s_free
    w_t = (rel * up).sum(axis=1)
    horizontal = rel - w_t[:, None] * up
    u_t = np.linalg.norm(horizontal, axis=1)
    u_hat = horizontal / np.maximum(u_t, 1e-12)[:, None]
    span = np.hypot(u_t, w_t)
    cos3 = np.clip((span * span - 2 * LINK_L * LINK_L) / (2 * LINK_L * LINK_L), -1.0, 1.0)
    q2 = np.arctan2(u_t, w_t) - np.arccos(cos3) / 2.0
    return root + LINK_L * (np.sin(q2)[:, None] * u_hat + np.cos(q2)[:, None] * up)


def shoulder(sole: np.ndarray, normal: np.ndarray) -> np.ndarray:
    return np.asarray(sole, dtype=float) + SHOULDER_H * unit(np.asarray(normal, dtype=float))


def slerp(a: np.ndarray, b: np.ndarray, t: float) -> np.ndarray:
    a, b = unit(a), unit(b)
    dot = float(np.clip(np.dot(a, b), -1.0, 1.0))
    angle = np.arccos(dot)
    if angle < 1e-6:
        return a
    return unit((np.sin((1 - t) * angle) * a + np.sin(t * angle) * b) / np.sin(angle))


def slerp_many(a: np.ndarray, b: np.ndarray, ts: np.ndarray) -> np.ndarray:
    a, b = unit(np.asarray(a, dtype=float)), unit(np.asarray(b, dtype=float))
    angle = float(np.arccos(np.clip(np.dot(a, b), -1.0, 1.0)))
    if angle < 1e-6:
        return np.tile(a, (len(ts), 1))
    if angle > np.pi - 1e-3:  # opposite: turn through a perpendicular direction
        mid = frame(a, np.array([1.0, 0.0, 0.0]))[:, 0]
        first = ts <= 0.5
        out = np.empty((len(ts), 3))
        out[first] = slerp_many(a, mid, ts[first] * 2.0)
        out[~first] = slerp_many(mid, b, ts[~first] * 2.0 - 1.0)
        return out
    out = (np.outer(np.sin((1 - ts) * angle), a) + np.outer(np.sin(ts * angle), b)) / np.sin(angle)
    return out / np.linalg.norm(out, axis=1, keepdims=True)


@dataclass(frozen=True)
class Swing:
    """A free-foot move around the latched foot, sampled for execution and rendering."""

    anchor: str
    anchor_pose: Pose
    soles: np.ndarray  # (k, 3) free sole positions
    normals: np.ndarray  # (k, 3) free sole normals
    duration_s: float

    def at(self, t: float) -> tuple[np.ndarray, np.ndarray]:
        x = np.clip(t / self.duration_s, 0.0, 1.0) * (len(self.soles) - 1)
        i = min(int(x), len(self.soles) - 2)
        f = x - i
        return (1 - f) * self.soles[i] + f * self.soles[i + 1], unit(
            (1 - f) * self.normals[i] + f * self.normals[i + 1]
        )


SWING_SPEED = 0.35  # m/s along the free shoulder's path
SWING_LIFT = 0.18
SWING_LIFT_HIGH = 0.40
SWING_SAMPLES = 24


def plan_swing(
    anchor: str,
    anchor_pose: Pose,
    start_sole: np.ndarray,
    start_normal: np.ndarray,
    end_sole: np.ndarray,
    end_normal: np.ndarray,
    clear: callable | None = None,
    accept: callable | None = None,
) -> Swing | None:
    """Swing the free foot around the latched foot's normal, lifting it clear of the surface.

    The free shoulder's offset from the latched shoulder is interpolated in cylindrical
    coordinates about the latched normal. Both turning directions and two lift heights are
    tried, shortest first. `clear(shoulders, soles)` can reject a path that hits the
    environment; `accept(swing)` can reject one for any other reason (other robots).
    """
    n_a = anchor_pose.R[:, 2]
    s_a = anchor_pose.p + SHOULDER_H * n_a
    v0 = shoulder(start_sole, start_normal) - s_a
    v1 = shoulder(end_sole, end_normal) - s_a
    e1 = anchor_pose.R[:, 0]
    e2 = anchor_pose.R[:, 1]

    def cyl(v: np.ndarray) -> tuple[float, float, float]:
        x, y = float(np.dot(v, e1)), float(np.dot(v, e2))
        return float(np.hypot(x, y)), float(np.arctan2(y, x)), float(np.dot(v, n_a))

    r0, a0, h0 = cyl(v0)
    r1, a1, h1 = cyl(v1)
    turn = float(np.arctan2(np.sin(a1 - a0), np.cos(a1 - a0)))
    turns = [turn] if abs(turn) < 1e-3 else [turn, turn - np.sign(turn) * 2 * np.pi]
    options = [(sweep, lift) for lift in (SWING_LIFT, SWING_LIFT_HIGH) for sweep in turns]
    for sweep, lift in options:
        ts = np.linspace(0.0, 1.0, SWING_SAMPLES)
        angle = a0 + sweep * ts
        radius = r0 + (r1 - r0) * ts
        bump = np.sin(np.pi * ts)
        height = h0 + (h1 - h0) * ts + lift * bump
        shoulders = (
            s_a
            + np.outer(radius * np.cos(angle), e1)
            + np.outer(radius * np.sin(angle), e2)
            + np.outer(height, n_a)
        )
        normals = slerp_many(start_normal, end_normal, ts)
        # Tilt the free foot slightly toward the latched foot at mid-swing so the sole clears.
        soles = shoulders - SHOULDER_H * normals
        if not reachable(anchor, anchor_pose, soles, normals).all():
            continue
        if clear is not None and not clear(np.vstack((shoulders, elbows(anchor, anchor_pose, soles, normals))), soles):
            continue
        length = float(np.linalg.norm(np.diff(shoulders, axis=0), axis=1).sum())
        swing = Swing(anchor, anchor_pose, soles, normals, 0.8 + length / SWING_SPEED)
        if accept is not None and not accept(swing):
            continue
        return swing
    return None


PARTS = ("foot", "wrist", "link", "link", "wrist", "foot")


def part_poses(bodies: list[Pose], sole_b: Pose) -> list[Pose]:
    """Where to place each rendered part mesh, in PARTS order.

    Both feet use the sole frame (sole face at z = 0, body toward +z). Both wrists use a
    frame with the yaw joint at z = 0 and the pitch joint at z = WRIST_L. Links start at
    their proximal pitch joint (z = 0) and end at the next joint (z = LINK_L).
    """
    foot_a, wrist_a, link1, link2, _, wrist_b, _ = bodies
    return [foot_a, wrist_a, link1, link2, wrist_b @ _t(WRIST_L) @ _r(FLIP), sole_b]


def quaternion(R: np.ndarray) -> np.ndarray:
    """Rotation matrix to unit quaternion (w, x, y, z)."""
    w = np.sqrt(max(0.0, 1.0 + R[0, 0] + R[1, 1] + R[2, 2])) / 2.0
    x = np.sqrt(max(0.0, 1.0 + R[0, 0] - R[1, 1] - R[2, 2])) / 2.0
    y = np.sqrt(max(0.0, 1.0 - R[0, 0] + R[1, 1] - R[2, 2])) / 2.0
    z = np.sqrt(max(0.0, 1.0 - R[0, 0] - R[1, 1] + R[2, 2])) / 2.0
    x = np.copysign(x, R[2, 1] - R[1, 2])
    y = np.copysign(y, R[0, 2] - R[2, 0])
    z = np.copysign(z, R[1, 0] - R[0, 1])
    return np.array([w, x, y, z])


def capsules(bodies: list[Pose], sole_b: Pose) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Collision capsules: start points, end points, radii."""
    foot_a, wrist_a, link1, link2, wrist_b1, wrist_b, foot_b = bodies
    sole_a = foot_a.p
    starts = np.array([sole_a, wrist_a.p, link1.p, link2.p, wrist_b1.p, foot_b.p])
    ends = np.array([wrist_a.p, link1.p, link2.p, wrist_b1.p, foot_b.p, sole_b.p])
    radii = np.array([FOOT_R, WRIST_R, LINK_R, LINK_R, WRIST_R, FOOT_R])
    return starts, ends, radii


def segment_distances(a0: np.ndarray, a1: np.ndarray, b0: np.ndarray, b1: np.ndarray) -> np.ndarray:
    """Pairwise minimum distances between segments a (n) and b (m): (n, m)."""
    a0, a1, b0, b1 = (np.asarray(x, dtype=float) for x in (a0, a1, b0, b1))
    d1 = (a1 - a0)[:, None, :]
    d2 = (b1 - b0)[None, :, :]
    r = a0[:, None, :] - b0[None, :, :]
    a = (d1 * d1).sum(-1)
    e = (d2 * d2).sum(-1)
    f = (d2 * r).sum(-1)
    c = (d1 * r).sum(-1)
    b = (d1 * d2).sum(-1)
    denom = a * e - b * b
    with np.errstate(divide="ignore", invalid="ignore"):
        s = np.where(denom > 1e-12, np.clip((b * f - c * e) / denom, 0.0, 1.0), 0.0)
        t = np.where(e > 1e-12, (b * s + f) / e, 0.0)
        t = np.clip(t, 0.0, 1.0)
        s = np.where(a > 1e-12, np.clip((b * t - c) / a, 0.0, 1.0), 0.0)
    closest = r + d1 * s[..., None] - d2 * t[..., None]
    return np.sqrt((closest * closest).sum(-1))
