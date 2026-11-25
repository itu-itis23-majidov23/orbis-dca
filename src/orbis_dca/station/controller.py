"""Onboard skill controller shared by every policy.

A policy hands the controller a skill: do an operation at a work point with a given foot.
The controller walks (end over end, one disc at a time), reaches with the working foot,
and performs the operation. It plans on the disc graph with A*, replanning every step.

Safety does not depend on the radio. Before every release and every swing the controller
checks the swept volume against units it senses within SENSE_M and against every arm with
any part within SENSE_M of its own body, including swings other arms have already started.
If the swing is not clear it waits, and after a while it picks another disc.
"""

from __future__ import annotations

import heapq
from dataclasses import dataclass, field

import numpy as np

from .kinematics import (
    STEP_MAX,
    Pose,
    Swing,
    capsule_gap,
    capsules,
    chain_capsules,
    configure,
    forward,
    frame,
    plan_swing,
)
from .layout import UNIT_STANDOFF, Layout
from .world import (
    OTHER,
    Arm,
    Primitive,
    StationWorld,
    merge_capsules,
    unit_box_capsules,
    work_point,
)

SENSE_M = 3.0
CLEARANCE_M = 0.08
# Upper bound on how far the rest of any swing (with a carried unit) reaches beyond the arm's
# body at any moment of it; measured at 1.28 m and checked in tests/test_station.py.
SWING_REACH_M = 1.4
assert 2 * SWING_REACH_M + CLEARANCE_M < SENSE_M
CROWD_M = 0.8
CROWD_COST = 6.0
STEP_COST = 2.0
COST_PER_M = 8.0
DETOUR_AFTER_S = 6.0
AVOID_S = 30.0
WALL_MARGIN = 0.07
YIELD_AFTER_S = 10.0
BEACON_AFTER_S = 5.0  # blocked this long by a still arm: ask it to make way
NO_PATH_S = 20.0  # no path to any goal posture for this long: report the skill as failed
MAKE_WAY_WAIT_S = 20.0  # how long to wait for an arm asked to make way
YIELD_CLEAR_M = 1.8  # an arm making way latches on discs at least this far from the arm it clears
SETTLED_AVOID_S = 8.0  # how long a step blocked by a still arm stays out of the plan


@dataclass
class Skill:
    op: str  # inspect, prep, fasten, verify, pick, place, hold, deposit, mount, park
    foot: str
    site: int | None = None
    unit: int | None = None
    slot: int | None = None
    place_disc: int | None = None
    point: np.ndarray | None = None
    normal: np.ndarray | None = None
    anchors: frozenset = frozenset()
    keep_free: bool = False  # stay unlatched after the operation (e.g. holding a unit)
    tag: object = None  # the policy's task key
    side: int = 0  # which of the equivalent work points (see world.work_point)
    done: bool = False
    failed: str = ""


def make_skill(layout: Layout, op: str, foot: str, tag: object = None, site: int | None = None,
               unit_disc: int | None = None, unit: int | None = None, slot: int | None = None,
               place_disc: int | None = None, keep_free: bool = False, side: int = 0) -> Skill:
    if op in ("deposit", "mount"):
        point, normal = work_point(layout, op, slot=slot)
    elif op == "pick" and unit_disc is not None:
        point, normal = work_point(layout, op, disc=unit_disc)
    elif op == "place":
        point, normal = work_point(layout, op, disc=place_disc)
    else:
        point, normal = work_point(layout, op, site=site, side=side)
    anchors = frozenset(int(d) for d in layout.anchors_for(point, normal))
    return Skill(op, foot, site, unit, slot, place_disc, point, normal, anchors, keep_free, tag, side=side)


@dataclass
class Controller:
    layout: Layout
    index: int
    skill: Skill | None = None
    bad_discs: set = field(default_factory=set)
    avoid: dict = field(default_factory=dict)  # disc -> until time
    believed_occupied: set = field(default_factory=set)
    pending: int | None = None
    blocked_since: float | None = None
    wait_s: float = 0.0
    goal_hint: np.ndarray | None = None
    bad_edges: dict = field(default_factory=dict)  # (anchor disc, target disc) -> until time
    last_failure: str = ""
    blocker: int | None = None
    stuck_since: float | None = None  # first block since the last real progress
    detour: Skill | None = None
    detour_until: float = 0.0
    yields: int = 0
    no_path_since: float | None = None

    # ------------------------------------------------------------------ main loop
    def act(self, arm: Arm, world: StationWorld) -> Primitive | None:
        if not arm.alive:
            return None
        if arm.beacon is not None and (self.blocked_since is None or world.t - self.blocked_since > 30.0):
            arm.beacon = None  # no longer blocked (or long enough that it is stale)
        if arm.prim is not None:
            return None
        self._answer_beacons(arm, world)
        if self.detour is not None:
            if self.detour.done or self.detour.failed or world.t > self.detour_until:
                self.detour = None
            else:
                saved, self.skill = self.skill, self.detour
                try:
                    return self._act(arm, world)
                finally:
                    self.skill = saved
        return self._act(arm, world)

    def _act(self, arm: Arm, world: StationWorld) -> Primitive | None:
        skill = self.skill
        free = arm.free_foot()
        if skill is None or skill.done or skill.failed:
            if free is not None and arm.holding[free] is None:
                return self._relatch(arm, world, free, self.goal_hint)
            return None

        w, f = skill.foot, OTHER[skill.foot]
        if skill.op == "park":
            if free is not None:
                return self._relatch(arm, world, free, skill.point)
            if arm.latched[f] in skill.anchors or self._near(arm, skill.point):
                skill.done = True
                return None
            return self._walk(arm, world, skill.anchors, f, skill.point)

        if arm.latched[f] is not None and arm.latched[f] in skill.anchors:
            if arm.latched[w] is not None:
                if arm.holding[w] is not None:
                    skill.failed = "holding with a latched foot"
                    return None
                swing = self._swing(arm, world, w, skill.point, skill.normal, skill)
                if swing is None:
                    return self._reach_failed(arm, world, skill, f)
                self.blocked_since = None
                return Primitive("release", w)
            sole = world.sole_pose(arm, w)
            if np.linalg.norm(sole.p - skill.point) < 0.01:
                if skill.op == "pick" and not self._pick_clear(arm, world, skill.unit):
                    return self._blocked(arm, world, None)
                self.blocked_since = None
                return self._operate(arm, world, skill)
            swing = self._swing(arm, world, w, skill.point, skill.normal, skill)
            if swing is None:
                return self._reach_failed(arm, world, skill, f)
            self.blocked_since = None
            return Primitive("move", w, swing=swing)

        if free is not None:
            if arm.holding[free] is not None:
                skill.failed = "cannot walk while holding"
                return None
            return self._relatch(arm, world, free, skill.point)
        return self._walk(arm, world, skill.anchors, f, skill.point)

    def _reach_failed(self, arm: Arm, world: StationWorld, skill: Skill, f: str) -> Primitive | None:
        """The work point cannot be reached from here (or stays blocked): try another posture."""
        # After asking the blocking arm to make way, give it time to do so.
        patience = MAKE_WAY_WAIT_S if arm.beacon is not None and arm.beacon[0] == self.blocker else DETOUR_AFTER_S
        stuck = self.blocked_since is not None and world.t - self.blocked_since > patience
        if self.last_failure == "conflict" and self.blocker is not None and _fixed(world.arms[self.blocker]):
            # An arm that will not move is in the way: drop every posture it blocks at once.
            skill.anchors = self._clear_anchors(arm, world, skill) - {arm.latched[f]}
            self.blocked_since = None
            if not skill.anchors:
                skill.failed = "unreachable"
                return None
            return None if arm.free_foot() is None else self._relatch(arm, world, arm.free_foot(), skill.point)
        if self.last_failure == "kinematic" or stuck:
            skill.anchors = skill.anchors - {arm.latched[f]}
            self.blocked_since = None
            if not skill.anchors:
                skill.failed = "unreachable"
                return None
            if self.last_failure == "kinematic":
                return None if arm.free_foot() is None else self._relatch(arm, world, arm.free_foot(), skill.point)
        return self._blocked(arm, world, None)

    def _clear_anchors(self, arm: Arm, world: StationWorld, skill: Skill) -> frozenset:
        """Anchors from which the final working posture keeps clear of arms that will not move."""
        fixed = [world.volume_of(o) for o in world.arms if o.index != arm.index and _fixed(o)
                 and np.linalg.norm(o.center() - skill.point) < SENSE_M]
        if not fixed:
            return skill.anchors
        obstacle = merge_capsules(*fixed)
        anchor_foot = OTHER[skill.foot]
        keep = set()
        for d in skill.anchors:
            disc = self.layout.discs[d]
            pose = Pose(frame(disc.normal, skill.point - disc.pos), disc.pos)
            config = configure(anchor_foot, pose, skill.point, skill.normal)
            if config is None:
                continue
            if capsule_gap(capsules(*forward(config[1], config[0])), obstacle, CLEARANCE_M) >= CLEARANCE_M:
                keep.add(d)
        return frozenset(keep)

    def _operate(self, arm: Arm, world: StationWorld, skill: Skill) -> Primitive:
        if skill.op == "hold":
            return Primitive("hold", skill.foot, site=skill.site)
        return Primitive("op", skill.foot, op=skill.op, site=skill.site, unit=skill.unit, slot=skill.slot,
                         place_disc=skill.place_disc)

    def absorb(self, events: list, t: float) -> None:
        """Update the skill from primitive results. The policy passes each event once."""
        for event in events:
            kind = event[0]
            if kind == "done" and event[1].kind != "wait":
                self.stuck_since = None
            if kind == "done":
                prim = event[1]
                if prim.kind == "latch":
                    self.pending = None
                if self.skill and prim.kind in ("op", "hold") and (prim.op or "hold") == self.skill.op:
                    self.skill.done = True
            elif kind == "failed":
                prim, reason = event[1], event[2]
                if prim.kind == "latch":
                    if reason == "bad disc":
                        self.bad_discs.add(prim.disc)
                    else:
                        self.avoid[prim.disc] = t + AVOID_S
                    self.pending = None
                elif prim.kind in ("op", "hold") and self.skill is not None:
                    if reason in ("done", "not needed", "nothing held", "not installed", "cannot pick",
                                  "unit held", "cannot place", "site not ready for unit", "tool fault",
                                  "slot full or no tool", "slot empty or foot has tool", "holder left") or reason.startswith("needs"):
                        self.skill.failed = reason

    # ------------------------------------------------------------------ walking
    def _walk(self, arm: Arm, world: StationWorld, goals: frozenset, goal_foot: str, point: np.ndarray) -> Primitive | None:
        for _ in range(8):
            path = self.plan(arm, world, goals, goal_foot, point)
            if path is None:
                return self._no_path(arm, world, goals)
            self.no_path_since = None
            anchor_foot, target = path
            swinging = OTHER[anchor_foot]
            disc = self.layout.discs[target]
            swing = self._swing(arm, world, swinging, disc.pos, disc.normal, None)
            if swing is not None:
                self.blocked_since = None
                self.pending = target
                return Primitive("release", swinging)
            edge = (arm.latched[anchor_foot], target)
            if self.last_failure == "kinematic":
                # This step cannot be swung from the current posture: plan around it at once.
                self.bad_edges[edge] = world.t + AVOID_S
            elif self._blocker_settled(world):
                # Blocked by an arm that is not moving (working, holding, waiting or failed):
                # it will not clear soon, so look for a way around it now.
                self.bad_edges[edge] = world.t + SETTLED_AVOID_S
            else:
                return self._blocked(arm, world, target)
        return self._blocked(arm, world, None)

    def _no_path(self, arm: Arm, world: StationWorld, goals: frozenset) -> Primitive | None:
        """No disc sequence reaches a goal posture. Ask a teammate standing on a goal disc to make
        way; if there is still no path after NO_PATH_S, report the skill as failed."""
        if self.no_path_since is None:
            self.no_path_since = world.t
        occupants = {int(world.disc_owner[d]) for d in goals if world.disc_owner[d] >= 0}
        occupants.discard(arm.index)
        for other in sorted(occupants):
            if world.arms[other].alive and np.linalg.norm(world.arms[other].center() - arm.center()) < SENSE_M:
                arm.beacon = (other, world.t)
                break
        if world.t - self.no_path_since > NO_PATH_S and self.skill is not None:
            self.skill.failed = "no path"
            self.no_path_since = None
            return None
        return self._blocked(arm, world, None)

    def _blocker_settled(self, world: StationWorld) -> bool:
        if self.blocker is None:
            return False
        other = world.arms[self.blocker]
        return not other.alive or other.prim is None or other.prim.kind != "move"

    def _relatch(self, arm: Arm, world: StationWorld, free: str, toward: np.ndarray | None) -> Primitive | None:
        anchor = OTHER[free]
        d = arm.latched[anchor]
        sole = world.sole_pose(arm, free)
        options = [int(n) for n in self.layout.neighbors[d] if self._usable(int(n), world, arm)]
        if not options:
            return self._blocked(arm, world, None)
        if self.pending in options:
            options = [self.pending] + [o for o in options if o != self.pending]
        else:
            goal = sole.p if toward is None else toward
            options.sort(key=lambda o: float(np.linalg.norm(self.layout.disc_pos[o] - goal)))
        # Try the discs nearest the goal first. Past the first six, go on only while every failure
        # was kinematic (out of reach from this posture), not an arm in the way that will move.
        conflict = False
        for i, target in enumerate(options):
            if i >= 6 and conflict:
                break
            disc = self.layout.discs[target]
            if np.linalg.norm(sole.p - disc.pos) < 0.01:
                self.pending = target
                return Primitive("latch", free, disc=target)
            swing = self._swing(arm, world, free, disc.pos, disc.normal, None)
            if swing is not None:
                self.pending = target
                self.blocked_since = None
                return Primitive("move", free, swing=swing)
            conflict = conflict or self.last_failure == "conflict"
        return self._blocked(arm, world, None)

    def _answer_beacons(self, arm: Arm, world: StationWorld) -> None:
        """Step aside for a sensed arm whose make-way light names me, if it has priority."""
        if self.detour is not None or any(arm.holding[f] is not None for f in "ab"):
            return
        idle = self.skill is None or self.skill.op == "park" or self.skill.done or self.skill.failed
        for other in world.arms:
            if other.index == arm.index or not other.alive or other.beacon is None or other.beacon[0] != arm.index:
                continue
            if np.linalg.norm(other.center() - arm.center()) > SENSE_M:
                continue
            loaded = any(other.holding[f] is not None for f in "ab")
            if loaded or idle or other.index < arm.index:
                self._start_yield(arm, world, other.index)
                return

    def _blocked(self, arm: Arm, world: StationWorld, target: int | None) -> Primitive:
        if self.blocked_since is None:
            self.blocked_since = world.t
            self.stuck_since = world.t if self.stuck_since is None else self.stuck_since
        if self.blocker is not None and world.t - self.blocked_since > BEACON_AFTER_S and self._blocker_settled(world):
            if arm.beacon is None or arm.beacon[0] != self.blocker:
                arm.beacon = (self.blocker, world.t)
        if (self.stuck_since is not None and world.t - self.stuck_since > YIELD_AFTER_S
                and self.detour is None and self._should_yield(arm, world)):
            self._start_yield(arm, world)
        elif world.t - self.blocked_since > DETOUR_AFTER_S and not self._awaiting_make_way(arm, world):
            if target is not None:
                self.avoid[target] = world.t + AVOID_S
            if self.pending is not None:
                self.avoid[self.pending] = world.t + AVOID_S
                self.pending = None
            self.blocked_since = world.t
        self.wait_s += 0.4
        return Primitive("wait", duration=0.4 + 0.1 * (self.index % 4))

    def _awaiting_make_way(self, arm: Arm, world: StationWorld) -> bool:
        return (arm.beacon is not None and arm.beacon[0] == self.blocker and self.blocked_since is not None
                and world.t - self.blocked_since <= MAKE_WAY_WAIT_S)

    def _should_yield(self, arm: Arm, world: StationWorld) -> bool:
        """Deadlock rule, decided locally: the lower-priority arm steps aside.

        An arm holding a unit cannot walk, so it never yields. Otherwise the higher index
        yields, unless the blocker cannot move (failed or holding a unit).
        """
        if self.blocker is None or any(arm.holding[f] is not None for f in "ab"):
            return False
        other = world.arms[self.blocker]
        if not other.alive or any(other.holding[f] is not None for f in "ab"):
            return True
        return arm.index > other.index

    def _start_yield(self, arm: Arm, world: StationWorld, away_from: int | None = None) -> None:
        """Step aside: walk to the nearest discs well clear of the other arm, in any direction
        (along the corridor, or onto a wall or the overhead), so that it has room to work."""
        other = world.arms[self.blocker if away_from is None else away_from]
        layout = self.layout
        from_other = np.linalg.norm(layout.shoulders - other.center(), axis=1)
        from_me = np.linalg.norm(layout.shoulders - arm.center(), axis=1)
        # The leading foot goes a step further out, so that the trailing foot is clear as well.
        clear = []
        for reach in (YIELD_CLEAR_M + STEP_MAX, YIELD_CLEAR_M):
            clear = [int(d) for d in np.flatnonzero((from_other >= reach) & (from_me <= SENSE_M + STEP_MAX))
                     if self._usable(int(d), world, arm)]
            if clear:
                break
        if not clear:
            return
        goal = min(clear, key=lambda d: from_me[d])
        self.detour = Skill("park", "a", point=layout.disc_pos[goal], anchors=frozenset(clear))
        self.detour_until = world.t + 40.0
        self.yields += 1
        self.stuck_since = None
        self.blocked_since = None

    def _near(self, arm: Arm, point: np.ndarray) -> bool:
        return float(np.linalg.norm(arm.center() - point)) < 0.6

    def _usable(self, disc: int, world: StationWorld, arm: Arm, sensed: bool = True) -> bool:
        if disc in self.bad_discs or self.avoid.get(disc, -1.0) > world.t:
            return False
        if disc in world.unit_blocked_discs():  # units are in plain view of the cameras
            return False
        if disc in (arm.latched["a"], arm.latched["b"]):
            return False
        near = np.linalg.norm(self.layout.disc_pos[disc] - arm.center()) < SENSE_M
        if near:
            return world.disc_owner[disc] == -1
        return disc not in self.believed_occupied

    def plan(self, arm: Arm, world: StationWorld, goals: frozenset, goal_foot: str,
             point: np.ndarray) -> tuple[str, int] | None:
        """First step of the cheapest disc sequence to a posture with `goal_foot` on a goal disc."""
        layout = self.layout
        starts = [(arm.latched[f], f) for f in "ab" if arm.latched[f] is not None]
        for disc, foot in starts:
            if foot == goal_foot and disc in goals:
                return None
        target_shoulder = point
        per_step = STEP_COST + COST_PER_M * STEP_MAX

        def h(disc: int) -> float:
            gap = float(np.linalg.norm(layout.shoulders[disc] - target_shoulder)) - STEP_MAX
            return max(0.0, gap) / STEP_MAX * per_step

        # Discs next to other arms' feet are allowed but cost more, so arms keep their distance.
        others = [layout.disc_pos[d] for o in world.arms if o.index != arm.index
                  for d in (o.latched["a"], o.latched["b"]) if d is not None
                  and np.linalg.norm(layout.disc_pos[d] - arm.center()) < SENSE_M + 2.0]
        crowd = np.zeros(len(layout.discs))
        if others:
            gap = np.linalg.norm(layout.disc_pos[:, None, :] - np.array(others)[None, :, :], axis=2).min(axis=1)
            crowd = np.where(gap < CROWD_M, CROWD_COST, 0.0)
        usable_cache: dict[int, bool] = {}

        def usable(disc: int) -> bool:
            if disc not in usable_cache:
                usable_cache[disc] = self._usable(disc, world, arm)
            return usable_cache[disc]

        frontier: list = []
        best: dict = {}
        first: dict = {}
        counter = 0
        for disc, foot in starts:
            best[(disc, foot)] = 0.0
            heapq.heappush(frontier, (h(disc), counter, disc, foot))
            counter += 1
        expanded = 0
        while frontier and expanded < 4000:
            _, _, disc, foot = heapq.heappop(frontier)
            expanded += 1
            g = best[(disc, foot)]
            if foot == goal_foot and disc in goals and (disc, foot) in first:
                return first[(disc, foot)]
            for n in layout.neighbors[disc]:
                n = int(n)
                if not usable(n) or self.bad_edges.get((disc, n), -1.0) > world.t:
                    continue
                state = (n, OTHER[foot])
                cost = g + STEP_COST + COST_PER_M * layout.step_distance(disc, n) + crowd[n]
                if cost < best.get(state, np.inf):
                    best[state] = cost
                    first[state] = first.get((disc, foot), (foot, n))
                    heapq.heappush(frontier, (cost + h(n), counter, n, OTHER[foot]))
                    counter += 1
        return None

    # ------------------------------------------------------------------ safety
    def _swing(self, arm: Arm, world: StationWorld, foot: str, end: np.ndarray, normal: np.ndarray,
               skill: Skill | None):
        anchor = OTHER[foot]
        anchor_pose = arm.soles[anchor]
        start = world.sole_pose(arm, foot)
        layout = self.layout
        hi = np.array([layout.length, layout.width, layout.height])
        exclude = skill.unit if skill is not None and skill.op == "pick" else None
        boxes = self._unit_boxes(arm, world, exclude, skill)
        carrying = arm.holding[foot] is not None

        def clear(shoulders: np.ndarray, soles: np.ndarray) -> bool:
            if (shoulders < WALL_MARGIN).any() or (shoulders > hi - WALL_MARGIN).any():
                return False
            return not ((soles < -0.005).any() or (soles > hi + 0.005).any())

        rejected = []
        unit_blocked = []

        def accept(candidate) -> bool:
            if not _clear_of_units(candidate, carrying, boxes):
                unit_blocked.append(True)  # a unit sitting still: as fixed as the structure
                return False
            ok = self._sweep_clear(arm, world, candidate, exclude)
            rejected.append(not ok)
            return ok

        swing = plan_swing(anchor, anchor_pose, start.p, start.R[:, 2], end, normal, clear, accept)
        if swing is None:
            # Blocked only by still units or geometry: plan around it at once ("kinematic").
            self.last_failure = "conflict" if any(rejected) else "kinematic"
            return None
        self.last_failure = ""
        return swing

    def _unit_boxes(self, arm: Arm, world: StationWorld, exclude: int | None, skill: Skill | None) -> tuple:
        """Capsules of sensed units standing on discs or in sites. Units others carry move with
        their arms and are checked with them; a unit held by a failed arm counts as standing."""
        poses = []
        me = arm.center()
        for unit in world.units:
            if unit.where == "held" and world.arms[unit.ref[0]].alive:
                continue
            if unit.where == "held" and unit.ref[0] == arm.index:
                continue
            if np.linalg.norm(unit.pose.p - me) < SENSE_M:
                poses.append(unit.pose)
        if not poses:
            return merge_capsules()
        return unit_box_capsules(np.array([q.p for q in poses]), np.array([q.R for q in poses]))

    def _pick_clear(self, arm: Arm, world: StationWorld, k: int) -> bool:
        """A unit becomes part of the arm's volume when picked up, so it must already keep
        CLEARANCE_M from every sensed arm (a foot may rest next to a standing unit). Otherwise both
        arms would start inside each other's margin, and no swing of either could pass the check."""
        unit = world.units[k]
        holder = unit.ref[0] if unit.where == "held" else None
        box = unit_box_capsules(unit.pose.p[None], unit.pose.R[None])
        here = world.volume_of(arm)
        for other in world.arms:
            if other.index in (arm.index, holder):
                continue
            if capsule_gap(here, world.volume_of(other), SENSE_M) > SENSE_M:
                continue
            theirs = [world.volume_of(other)]
            prim = other.prim
            if prim is not None and prim.kind == "move":
                carrying = other.holding[OTHER[prim.swing.anchor]] is not None
                theirs.append(swing_volume(prim.swing, carrying, world.t - other.prim_start - 0.5))
            if capsule_gap(box, merge_capsules(*theirs), CLEARANCE_M) < CLEARANCE_M:
                self.blocker = other.index
                self.last_failure = "conflict"
                return False
        return True

    def _sweep_clear(self, arm: Arm, world: StationWorld, swing: Swing, target_unit: int | None = None) -> bool:
        """The whole swept volume (arm and anything it carries) keeps CLEARANCE_M from every
        sensed arm, including the rest of any swing that arm has already started. The unit
        being picked (from a failed teammate's gripper) is the target, not an obstacle.

        An arm is sensed when any part of it is within SENSE_M of any part of this arm. The rest
        of a swing never reaches more than SWING_REACH_M beyond the arm's body at that moment,
        and 2 * SWING_REACH_M + CLEARANCE_M < SENSE_M, so two arms that cannot see each other
        when either starts a swing cannot come within CLEARANCE_M during it."""
        free = OTHER[swing.anchor]
        mine = swing_volume(swing, arm.holding[free] is not None)
        here = world.volume_of(arm)
        for other in world.arms:
            if other.index == arm.index:
                continue
            if capsule_gap(here, world.volume_of(other), SENSE_M) > SENSE_M:
                continue
            theirs = [world.volume_of(other, target_unit)]
            prim = other.prim
            if prim is not None and prim.kind == "move":
                carrying = other.holding[OTHER[prim.swing.anchor]] is not None
                theirs.append(swing_volume(prim.swing, carrying, world.t - other.prim_start - 0.5))
            elif prim is not None and prim.kind == "op" and prim.op == "pick" and prim.unit not in (None, target_unit):
                # A unit being picked up is about to become part of that arm: keep the arm margin from it.
                unit = world.units[prim.unit]
                theirs.append(unit_box_capsules(unit.pose.p[None], unit.pose.R[None]))
            if capsule_gap(mine, merge_capsules(*theirs), CLEARANCE_M) < CLEARANCE_M:
                self.blocker = other.index
                return False
        return True


def _fixed(other: Arm) -> bool:
    """An arm that will not move out of the way: failed, or clamping a unit in a site."""
    return not other.alive or (other.prim is not None and other.prim.kind == "hold")


END_ZONE_M = 0.3  # near its two ends a swing may bring the foot onto a unit on purpose (pick, place)


def _clear_of_units(swing: Swing, carrying: bool, boxes: tuple) -> bool:
    """The swept arm keeps clear of units standing still.

    Wrists and links never touch a unit, the target unit included. Away from the ends of the
    swing the whole arm (and its load) keeps CLEARANCE_M; near the ends the feet may approach
    a unit, since that is how a gripper picks it up or sets it down.
    """
    if not len(boxes[0]):
        return True
    soles = swing.soles
    near_end = np.minimum(np.linalg.norm(soles - soles[0], axis=1), np.linalg.norm(soles - soles[-1], axis=1)) <= END_ZONE_M
    starts, ends, radii = chain_capsules(swing.points)
    k = len(soles)
    starts, ends, radii = starts.reshape(k, 6, 3), ends.reshape(k, 6, 3), radii.reshape(k, 6)
    body = (starts[:, 1:5].reshape(-1, 3), ends[:, 1:5].reshape(-1, 3), radii[:, 1:5].reshape(-1))
    if capsule_gap(body, boxes, 0.0) < 0.0:
        return False
    far = np.flatnonzero(~near_end)
    if not len(far):
        return True
    volume = (starts[far].reshape(-1, 3), ends[far].reshape(-1, 3), radii[far].reshape(-1))
    if carrying:
        rotations = swing.free_rotations[far]
        volume = merge_capsules(volume, unit_box_capsules(soles[far] - UNIT_STANDOFF * rotations[:, :, 2], rotations))
    return capsule_gap(volume, boxes, CLEARANCE_M) >= CLEARANCE_M


def swing_volume(swing: Swing, carrying: bool, since_s: float = 0.0) -> tuple:
    """Capsules swept by an arm (and the unit on its free foot) from `since_s` to the end."""
    keep = np.flatnonzero(swing.sample_times() >= since_s)
    if not len(keep) or keep[-1] != len(swing.soles) - 1:
        keep = np.append(keep, len(swing.soles) - 1)
    volume = chain_capsules(swing.points[keep])
    if carrying:
        rotations = swing.free_rotations[keep]
        origins = swing.soles[keep] - UNIT_STANDOFF * rotations[:, :, 2]
        volume = merge_capsules(volume, unit_box_capsules(origins, rotations))
    return volume
