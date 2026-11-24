"""Ground truth for the station corridor: arms, discs, units, sites, tool racks, faults.

Robots act through primitives. A primitive has a duration and preconditions that are checked
against the truth when it starts; if they fail, the primitive fails and the robot is told why.
The world never chooses what a robot does.

Invariant: an arm always has at least one foot latched. `release` is refused otherwise.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .kinematics import (
    FOOT_R,
    Pose,
    Swing,
    _segment_core,
    capsule_gap,
    capsules,
    configure,
    forward,
    frame,
)
from .layout import TOOL_STANDOFF, UNIT_SIZE, UNIT_STANDOFF, Layout

LATCH_S = 0.6
RELEASE_S = 0.6
OP_S = {"inspect": 12.0, "prep": 18.0, "fasten": 20.0, "verify": 10.0, "pick": 3.0, "place": 3.0,
        "deposit": 6.0, "mount": 6.0}
OP_TOOL = {"inspect": "camera", "verify": "camera", "prep": "fastener", "fasten": "fastener",
           "pick": "gripper", "place": "gripper", "hold": "gripper"}
CAMERA_STANDOFF = 0.40
FLANGE_OFFSET = 0.27  # fastener works on a side flange, clear of the holder's foot
UNIT_RADIUS = 0.2  # bounding sphere used for clearance checks
UNIT_FOOT_MARGIN = 0.02  # a foot may not latch closer than this to a unit standing still
OTHER = {"a": "b", "b": "a"}


@dataclass
class Primitive:
    kind: str  # release | move | latch | op | hold | wait
    foot: str = "a"
    disc: int | None = None
    swing: Swing | None = None
    op: str | None = None  # inspect, prep, fasten, verify, pick, place, deposit, mount
    site: int | None = None
    unit: int | None = None
    slot: int | None = None
    place_disc: int | None = None
    duration: float = 0.0


@dataclass
class Arm:
    name: str
    index: int
    soles: dict  # foot -> Pose of the sole when latched (or current free pose)
    latched: dict  # foot -> disc id or None
    tools: dict  # foot -> tool name or ""
    tool_ok: dict = field(default_factory=lambda: {"a": True, "b": True})
    holding: dict = field(default_factory=lambda: {"a": None, "b": None})
    base: Pose | None = None
    q: np.ndarray | None = None
    alive: bool = True
    prim: Primitive | None = None
    prim_start: float = 0.0
    events: list = field(default_factory=list)
    steps: int = 0
    swaps: int = 0
    # Short-range "make way" light: (index of the arm in the way, since when), or None.
    # Arms within sensing range see it; it does not use the radio.
    beacon: tuple | None = None

    def anchor(self) -> str | None:
        latched = [f for f in "ab" if self.latched[f] is not None]
        return latched[0] if len(latched) == 1 else None

    def free_foot(self) -> str | None:
        free = [f for f in "ab" if self.latched[f] is None]
        return free[0] if free else None

    def kinematics(self) -> tuple[list[Pose], Pose]:
        """Body poses and sole B, cached until the configuration changes (q is replaced, never mutated)."""
        if getattr(self, "_fk_q", None) is not self.q or getattr(self, "_fk_base", None) is not self.base:
            self._fk = forward(self.q, self.base)
            self._fk_q, self._fk_base = self.q, self.base
            bodies = self._fk[0]
            self._center = 0.5 * (bodies[2].p + bodies[4].p)
        return self._fk

    def center(self) -> np.ndarray:
        self.kinematics()
        return self._center


@dataclass
class Unit:
    index: int
    where: str  # disc | held | site
    ref: tuple  # (disc,) | (robot, foot) | (site,)
    pose: Pose


@dataclass
class SiteState:
    inspected: bool = False
    prep_needed: bool = False
    prepped: bool = False
    held_by: tuple | None = None  # (robot, foot) holding a unit in place
    installed: bool = False
    verified: bool = False

    @property
    def ready(self) -> bool:
        return self.inspected and (self.prepped or not self.prep_needed)

    def label(self) -> str:
        if self.verified:
            return "verified"
        if self.installed:
            return "installed"
        if self.inspected:
            return "inspected"
        return "pending"


@dataclass(frozen=True)
class Faults:
    bad_discs: frozenset[int]
    prep_sites: frozenset[int]
    tool_fault: tuple[float, int, str] | None  # time, robot, foot
    robot_fault: tuple[float, int] | None  # time, robot


def unit_pose_on(pos: np.ndarray, normal: np.ndarray) -> Pose:
    return Pose(frame(normal, np.array([1.0, 0.0, 0.0])), np.asarray(pos, dtype=float))


def held_unit_pose(sole: Pose) -> Pose:
    return Pose(sole.R, sole.p - UNIT_STANDOFF * sole.R[:, 2])


UNIT_HALF_DEPTH = UNIT_SIZE[2] / 2
UNIT_INSET = UNIT_SIZE[0] / 2 - UNIT_HALF_DEPTH


def unit_box_capsules(origins: np.ndarray, rotations: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """A unit box as four capsules around a square in its mid-plane (covers the box but its corners).

    `origins` (m, 3) are unit poses (center of the face that rests on a surface), `rotations`
    (m, 3, 3) their frames. Returns starts (4m, 3), ends (4m, 3), radii (4m,).
    """
    origins = np.asarray(origins, dtype=float).reshape(-1, 3)
    rotations = np.asarray(rotations, dtype=float).reshape(-1, 3, 3)
    center = origins + UNIT_HALF_DEPTH * rotations[:, :, 2]
    x, y = UNIT_INSET * rotations[:, :, 0], UNIT_INSET * rotations[:, :, 1]
    corners = np.stack((center + x + y, center - x + y, center - x - y, center + x - y), axis=1)
    starts = corners.reshape(-1, 3)
    ends = np.roll(corners, -1, axis=1).reshape(-1, 3)
    return starts, ends, np.full(len(starts), UNIT_HALF_DEPTH)


def merge_capsules(*sets) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    sets = [c for c in sets if c is not None and len(c[0])]
    if not sets:
        return np.zeros((0, 3)), np.zeros((0, 3)), np.zeros(0)
    return tuple(np.concatenate([c[i] for c in sets]) for i in range(3))


VIEW_OFFSET = 0.30  # a camera can also look at a site from this far to either side


def work_point(layout: Layout, op: str, site: int | None = None, disc: int | None = None,
               slot: int | None = None, side: int = 0) -> tuple[np.ndarray, np.ndarray]:
    """Where the free sole goes for an operation, and the direction it faces.

    `side` picks between equivalent work points along the corridor axis: a unit has a
    fastening flange on each side (+1 or -1; 0 means +1), and a camera can look at a site
    straight on (0) or from VIEW_OFFSET to either side.
    """
    if slot is not None:
        s = layout.tool_slots[slot]
        return s.pos + TOOL_STANDOFF * s.normal, s.normal
    if disc is not None:
        d = layout.discs[disc]
        return d.pos + UNIT_STANDOFF * d.normal, d.normal
    s = layout.sites[site]
    axis = frame(s.normal, np.array([1.0, 0.0, 0.0]))[:, 0]
    if op in ("inspect", "verify"):
        return s.pos + CAMERA_STANDOFF * s.normal + side * VIEW_OFFSET * axis, s.normal
    if op == "fasten":
        return s.pos + (TOOL_STANDOFF + 0.04) * s.normal + (side or 1) * FLANGE_OFFSET * axis, s.normal
    if op in ("place", "hold"):
        return s.pos + UNIT_STANDOFF * s.normal, s.normal
    return s.pos + TOOL_STANDOFF * s.normal, s.normal  # prep


class StationWorld:
    def __init__(self, layout: Layout, arms: list[Arm], faults: Faults, rng: np.random.Generator) -> None:
        self.layout = layout
        self.arms = arms
        self.faults = faults
        self.rng = rng
        self.t = 0.0
        self.sites = [SiteState(prep_needed=k in faults.prep_sites) for k in range(len(layout.sites))]
        self.slots = list(layout.tool_slot_contents)
        self.units = [
            Unit(k, "disc", (d,), unit_pose_on(layout.discs[d].pos, layout.discs[d].normal))
            for k, d in enumerate(layout.unit_discs)
        ]
        self.disc_owner = np.full(len(layout.discs), -1, dtype=int)  # -1 free, robot index, or -2 unit
        for unit in self.units:
            self.disc_owner[unit.ref[0]] = -2
        for arm in arms:
            for foot in "ab":
                if arm.latched[foot] is not None:
                    self.disc_owner[arm.latched[foot]] = arm.index
        self.robot_collisions = 0
        self.structure_contacts = 0
        self.min_clearance = np.inf
        self._touching: set = set()
        self.collision_log: list = []
        self.structure_log: list = []
        self._wall_touching: set = set()
        self.release_refused = 0
        self.failed_latches = 0
        self.hold_wait_s = 0.0
        self.robot_fault_at: float | None = None  # when the injected robot fault took effect

    # ------------------------------------------------------------------ geometry
    def capsules_of(self, arm: Arm) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        bodies, sole_b = arm.kinematics()
        return capsules(bodies, sole_b)

    def unit_blocked_discs(self) -> frozenset:
        """Discs where a latched foot would touch a unit standing on a disc or in a site.

        A foot there would end up inside the volume of whoever picks the unit up next, so
        robots do not step on them. Cached until a unit moves."""
        key = tuple((u.where, u.ref) for u in self.units)
        if getattr(self, "_ubd_key", None) != key:
            still = [u.pose for u in self.units if u.where != "held"]
            blocked: set = set()
            if still:
                s, e, r = unit_box_capsules(np.array([q.p for q in still]), np.array([q.R for q in still]))
                feet = self.layout.disc_pos + FOOT_R * self.layout.disc_normal
                d = _segment_core(feet[:, None, :], feet[:, None, :], s[None, :, :], e[None, :, :]) - r[None, :] - FOOT_R
                blocked = {int(i) for i in np.flatnonzero(d.min(axis=1) < UNIT_FOOT_MARGIN)}
            self._ubd_key, self._ubd = key, frozenset(blocked)
        return self._ubd

    def volume_of(self, arm: Arm, except_unit: int | None = None) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """The arm's capsules plus any unit it carries."""
        held = [self.units[arm.holding[f]].pose for f in "ab"
                if arm.holding[f] is not None and arm.holding[f] != except_unit]
        if not held:
            return self.capsules_of(arm)
        boxes = unit_box_capsules(np.array([h.p for h in held]), np.array([h.R for h in held]))
        return merge_capsules(self.capsules_of(arm), boxes)

    def sole_pose(self, arm: Arm, foot: str) -> Pose:
        bodies, sole_b = arm.kinematics()
        return bodies[0] if foot == "a" else sole_b

    def unit_centers(self, exclude_robot: int | None = None) -> np.ndarray:
        centers = []
        for unit in self.units:
            if unit.where == "held" and unit.ref[0] == exclude_robot:
                continue
            centers.append(unit.pose.p + 0.5 * UNIT_SIZE[2] * unit.pose.R[:, 2])
        return np.array(centers).reshape(-1, 3)

    # ------------------------------------------------------------------ stepping
    def step(self, dt: float) -> None:
        self._inject_faults(dt)
        for arm in self.arms:
            if arm.alive and arm.prim is not None:
                self._advance(arm, dt)
        self._update_units()
        self._check_contacts(dt)
        self.t += dt

    def start(self, arm: Arm, prim: Primitive) -> None:
        """Begin a primitive if its preconditions hold; otherwise report the failure."""
        if not arm.alive or arm.prim is not None:
            return
        reason = self._precondition(arm, prim)
        if reason:
            arm.events.append(("failed", prim, reason))
            return
        arm.prim = prim
        arm.prim_start = self.t
        if prim.kind == "release":
            prim.duration = RELEASE_S
        elif prim.kind == "latch":
            prim.duration = LATCH_S
            self.disc_owner[prim.disc] = arm.index  # reserve while latching
        elif prim.kind == "move":
            prim.duration = prim.swing.duration_s
        elif prim.kind == "op":
            prim.duration = OP_S[prim.op]
        elif prim.kind == "hold":
            prim.duration = np.inf
            self.sites[prim.site].held_by = (arm.index, prim.foot)
            unit = arm.holding[prim.foot]
            self.units[unit].where, self.units[unit].ref = "site", (prim.site,)
            arm.holding[prim.foot] = None
            self.units[unit].pose = unit_pose_on(self.layout.sites[prim.site].pos, self.layout.sites[prim.site].normal)

    def _precondition(self, arm: Arm, prim: Primitive) -> str:
        foot = prim.foot
        if prim.kind == "release":
            if arm.latched[foot] is None:
                return "not latched"
            if arm.latched[OTHER[foot]] is None:
                self.release_refused += 1
                return "would leave no foot latched"
            if arm.holding[foot] is not None:
                return "holding"
            return ""
        if prim.kind == "move":
            if arm.latched[foot] is not None or arm.latched[OTHER[foot]] is None:
                return "foot not free"
            return ""
        if prim.kind == "latch":
            if arm.latched[foot] is not None:
                return "already latched"
            if arm.holding[foot] is not None:
                return "holding"
            if self.disc_owner[prim.disc] != -1:
                return "disc occupied"
            sole = self.sole_pose(arm, foot)
            if np.linalg.norm(sole.p - self.layout.discs[prim.disc].pos) > 0.02:
                return "not at disc"
            return ""
        if prim.kind == "wait":
            return ""
        if arm.latched[foot] is not None:
            return "foot latched"
        tool = OP_TOOL.get(prim.op or "hold", "")
        if prim.kind == "op" and prim.op in ("deposit", "mount"):
            slot = self.slots[prim.slot]
            if prim.op == "deposit" and (slot or not arm.tools[foot]):
                return "slot full or no tool"
            if prim.op == "mount" and (not slot or arm.tools[foot]):
                return "slot empty or foot has tool"
            return ""
        # A failed gripper can still let go of what it holds; everything else needs a working tool.
        releasing = prim.kind == "hold" or prim.op == "place"
        if tool and (arm.tools[foot] != tool or (not arm.tool_ok[foot] and not releasing)):
            return f"needs working {tool}"
        site = self.sites[prim.site] if prim.site is not None else None
        if prim.kind == "hold":
            if arm.holding[foot] is None or not site.ready or site.installed or site.held_by:
                return "site not ready for unit"
            return ""
        if prim.op == "pick":
            unit = self.units[prim.unit]
            if arm.holding[foot] is not None or unit.where == "site":
                return "cannot pick"
            if unit.where == "held":
                holder = self.arms[unit.ref[0]]
                if holder.alive:
                    return "unit held"
            return ""
        if prim.op == "place":
            if arm.holding[foot] is None or self.disc_owner[prim.place_disc] != -1:
                return "cannot place"
            return ""
        if prim.op == "inspect":
            return "" if not site.inspected else "done"
        if prim.op == "prep":
            return "" if site.inspected and site.prep_needed and not site.prepped else "not needed"
        if prim.op == "fasten":
            return "" if site.held_by and not site.installed else "nothing held"
        if prim.op == "verify":
            return "" if site.installed and not site.verified else "not installed"
        return ""

    def _advance(self, arm: Arm, dt: float) -> None:
        prim = arm.prim
        elapsed = self.t + dt - arm.prim_start
        if prim.kind == "move":
            sole, normal = prim.swing.at(elapsed)
            config = configure(prim.swing.anchor, prim.swing.anchor_pose, sole, normal)
            if config is not None:
                arm.base, arm.q = config
        if prim.kind == "op" and prim.op == "fasten":
            holder = self.sites[prim.site].held_by
            if holder is None:
                arm.prim = None
                arm.events.append(("failed", prim, "holder left"))
                return
        if elapsed + 1e-9 < prim.duration:
            return
        arm.prim = None
        self._complete(arm, prim)

    def _complete(self, arm: Arm, prim: Primitive) -> None:
        foot = prim.foot
        if prim.kind == "release":
            self.disc_owner[arm.latched[foot]] = -1
            arm.latched[foot] = None
        elif prim.kind == "latch":
            if prim.disc in self.faults.bad_discs:
                self.disc_owner[prim.disc] = -1
                self.failed_latches += 1
                arm.events.append(("failed", prim, "bad disc"))
                return
            arm.latched[foot] = prim.disc
            arm.soles[foot] = self.sole_pose(arm, foot)
            arm.steps += 1
        elif prim.kind == "op":
            self._complete_op(arm, prim)
        arm.events.append(("done", prim, ""))

    def _complete_op(self, arm: Arm, prim: Primitive) -> None:
        foot, op = prim.foot, prim.op
        if op == "inspect":
            self.sites[prim.site].inspected = True
            arm.events.append(("found", prim.site, self.sites[prim.site].prep_needed))
        elif op == "prep":
            self.sites[prim.site].prepped = True
        elif op == "fasten":
            site = self.sites[prim.site]
            site.installed = True
            holder_index, holder_foot = site.held_by
            holder = self.arms[holder_index]
            if holder.prim is not None and holder.prim.kind == "hold":
                holder.prim = None
                holder.events.append(("done", Primitive("hold", holder_foot, site=prim.site), ""))
            site.held_by = None
        elif op == "verify":
            self.sites[prim.site].verified = True
        elif op == "pick":
            unit = self.units[prim.unit]
            if unit.where == "disc":
                self.disc_owner[unit.ref[0]] = -1
            elif unit.where == "held":
                self.arms[unit.ref[0]].holding[unit.ref[1]] = None
            unit.where, unit.ref = "held", (arm.index, foot)
            arm.holding[foot] = prim.unit
        elif op == "place":
            unit = self.units[arm.holding[foot]]
            arm.holding[foot] = None
            unit.where, unit.ref = "disc", (prim.place_disc,)
            disc = self.layout.discs[prim.place_disc]
            unit.pose = unit_pose_on(disc.pos, disc.normal)
            self.disc_owner[prim.place_disc] = -2
        elif op == "deposit":
            self.slots[prim.slot] = arm.tools[foot]
            arm.tools[foot] = ""
            arm.tool_ok[foot] = True
            arm.swaps += 1
        elif op == "mount":
            arm.tools[foot] = self.slots[prim.slot]
            self.slots[prim.slot] = ""
            arm.tool_ok[foot] = True

    def _update_units(self) -> None:
        for unit in self.units:
            if unit.where == "held":
                arm = self.arms[unit.ref[0]]
                unit.pose = held_unit_pose(self.sole_pose(arm, unit.ref[1]))

    def _inject_faults(self, dt: float) -> None:
        f = self.faults
        if f.tool_fault and self.t <= f.tool_fault[0] < self.t + dt:
            _, robot, foot = f.tool_fault
            arm = self.arms[robot]
            if arm.tool_ok[foot] and arm.tools[foot]:
                arm.tool_ok[foot] = False
                arm.events.append(("tool_fault", foot, arm.tools[foot]))
                if arm.prim is not None and arm.prim.kind in ("op", "hold") and arm.prim.foot == foot:
                    if arm.prim.kind == "hold":
                        pass  # a broken gripper still clamps until the unit is fastened
                    else:
                        arm.events.append(("failed", arm.prim, "tool fault"))
                        arm.prim = None
        if f.robot_fault and self.robot_fault_at is None and self.t + dt > f.robot_fault[0]:
            # The arm's low-level safety layer brings it to a safe stop before it goes silent: it
            # finishes the step it is on (setting down a unit it carries) and stops with both feet
            # latched. An arm holding a unit in a site stops there, still clamping it for the fastener.
            arm = self.arms[f.robot_fault[1]]
            both = arm.latched["a"] is not None and arm.latched["b"] is not None
            clamped = arm.prim is not None and arm.prim.kind == "hold"
            if (both and not any(arm.holding[g] is not None for g in "ab")) or clamped:
                arm.alive = False
                arm.beacon = None
                self.robot_fault_at = self.t
                arm.prim = None

    # ------------------------------------------------------------------ outcome diagnosis
    def blocked_by_failed_arm(self) -> bool:
        """True if an unfinished site cannot be finished because the failed arm overlaps every
        posture for its next operation. Geometry only; used to explain failed runs."""
        dead = [a for a in self.arms if not a.alive]
        if not dead:
            return False
        obstacle = merge_capsules(*[self.volume_of(a) for a in dead])
        for k, site in enumerate(self.sites):
            if site.verified:
                continue
            unit = self.units[k]
            if site.installed:
                targets = [work_point(self.layout, "verify", site=k, side=s) for s in (0, 1, -1)]
            elif site.held_by is not None:
                targets = [work_point(self.layout, "fasten", site=k, side=s) for s in (1, -1)]
            elif unit.where == "disc":
                n = unit.pose.R[:, 2]
                targets = [(unit.pose.p + UNIT_STANDOFF * n, n)]
            elif unit.where == "held":
                continue
            else:
                targets = [work_point(self.layout, "hold", site=k)]
            if not any(self._posture_clear(point, normal, obstacle) for point, normal in targets):
                return True
        return False

    def _posture_clear(self, point: np.ndarray, normal: np.ndarray, obstacle: tuple) -> bool:
        for d in self.layout.anchors_for(point, normal):
            disc = self.layout.discs[int(d)]
            for foot in "ab":
                config = configure(foot, Pose(frame(disc.normal, point - disc.pos), disc.pos), point, normal)
                if config is not None and capsule_gap(capsules(*forward(config[1], config[0])), obstacle, 0.0) >= 0.0:
                    return True
        return False

    # ------------------------------------------------------------------ safety accounting
    def _check_contacts(self, dt: float) -> None:
        caps = [self.capsules_of(arm) for arm in self.arms]
        volumes = [self.volume_of(arm) for arm in self.arms]  # arms and the units they carry
        touching = set()
        for i in range(len(self.arms)):
            for j in range(i + 1, len(self.arms)):
                clearance = capsule_gap(volumes[i], volumes[j], 0.5)
                self.min_clearance = min(self.min_clearance, clearance)
                if clearance < 0.0:
                    touching.add((i, j))
        for pair in touching - self._touching:
            self.collision_log.append((round(self.t, 1), pair, self.arms[pair[0]].prim and self.arms[pair[0]].prim.kind,
                                       self.arms[pair[1]].prim and self.arms[pair[1]].prim.kind))
        self.robot_collisions += len(touching - self._touching)
        self._touching = touching
        # Links and wrists must stay inside the corridor; feet touch their discs by design.
        lo = np.array([0.0, 0.0, 0.0])
        hi = np.array([self.layout.length, self.layout.width, self.layout.height])
        still = [u.pose for u in self.units if u.where != "held"]
        boxes = unit_box_capsules(np.array([q.p for q in still]), np.array([q.R for q in still])) if still else None
        for arm, (s, e, r) in zip(self.arms, caps):
            pts = np.vstack((s[1:5], e[1:5]))
            rad = np.concatenate((r[1:5], r[1:5]))
            inside = np.minimum(pts - lo, hi - pts).min(axis=1) - rad
            # Wrists and links touching a stowed or installed unit count as structure contact too.
            unit_gap = capsule_gap((s[1:5], e[1:5], r[1:5]), boxes, 0.1) if boxes is not None else np.inf
            touching_wall = bool(min(inside.min(), unit_gap) < -0.02)
            if touching_wall and arm.index not in self._wall_touching:
                self.structure_contacts += 1
                self.structure_log.append((round(self.t, 1), arm.index, round(float(inside.min()), 3),
                                           int(inside.argmin()), arm.prim and arm.prim.kind))
            if touching_wall:
                self._wall_touching.add(arm.index)
            else:
                self._wall_touching.discard(arm.index)


def place_arm(layout: Layout, name: str, index: int, disc_a: int, disc_b: int, tools: tuple[str, str]) -> Arm:
    """An arm latched with foot A on `disc_a` and foot B on `disc_b`."""
    da, db = layout.discs[disc_a], layout.discs[disc_b]
    shoulder_b = db.pos + 0.16 * db.normal
    base = Pose(frame(da.normal, shoulder_b - (da.pos + 0.16 * da.normal)), da.pos.copy())
    config = configure("a", base, db.pos, db.normal)
    if config is None:
        raise ValueError(f"discs {disc_a} and {disc_b} are not one step apart")
    base, q = config
    bodies, sole_b = forward(q, base)
    return Arm(
        name=name, index=index, soles={"a": bodies[0], "b": sole_b}, latched={"a": disc_a, "b": disc_b},
        tools={"a": tools[0], "b": tools[1]}, base=base, q=q,
    )


def foot_clear_of_units(points: np.ndarray, centers: np.ndarray) -> bool:
    if not len(centers):
        return True
    d = np.linalg.norm(points[:, None, :] - centers[None, :, :], axis=2)
    return bool(d.min() > UNIT_RADIUS + FOOT_R)
