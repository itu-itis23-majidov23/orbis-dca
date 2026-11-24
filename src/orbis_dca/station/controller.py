"""Onboard skill controller shared by every policy.

A policy hands the controller a skill: do an operation at a work point with a given foot.
The controller walks (end over end, one disc at a time), reaches with the working foot,
and performs the operation. It plans on the disc graph with A*, replanning every step.

Safety does not depend on the radio. Before every release and every swing the controller
checks the swept volume against arms and units it senses within SENSE_M, including swings
other arms have already started. If the swing is not clear it waits, and after a while it
picks another disc.
"""

from __future__ import annotations

import heapq
from dataclasses import dataclass, field

import numpy as np

from .kinematics import STEP_MAX, capsules, forward, plan_swing, segment_distances
from .layout import Layout
from .world import (
    OTHER,
    UNIT_RADIUS,
    Arm,
    Primitive,
    StationWorld,
    work_point,
)

SENSE_M = 3.0
CLEARANCE_M = 0.08
CROWD_M = 0.8
CROWD_COST = 6.0
STEP_COST = 2.0
COST_PER_M = 8.0
DETOUR_AFTER_S = 6.0
AVOID_S = 30.0
WALL_MARGIN = 0.07
YIELD_AFTER_S = 10.0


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
    done: bool = False
    failed: str = ""


def make_skill(layout: Layout, op: str, foot: str, tag: object = None, site: int | None = None,
               unit_disc: int | None = None, unit: int | None = None, slot: int | None = None,
               place_disc: int | None = None, keep_free: bool = False) -> Skill:
    if op in ("deposit", "mount"):
        point, normal = work_point(layout, op, slot=slot)
    elif op == "pick" and unit_disc is not None:
        point, normal = work_point(layout, op, disc=unit_disc)
    elif op == "place":
        point, normal = work_point(layout, op, disc=place_disc)
    else:
        point, normal = work_point(layout, op, site=site)
    anchors = frozenset(int(d) for d in layout.anchors_for(point, normal))
    return Skill(op, foot, site, unit, slot, place_disc, point, normal, anchors, keep_free, tag)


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

    # ------------------------------------------------------------------ main loop
    def act(self, arm: Arm, world: StationWorld) -> Primitive | None:
        if arm.prim is not None or not arm.alive:
            return None
        if self.detour is not None:
            if self.detour.done or world.t > self.detour_until:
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
        stuck = self.blocked_since is not None and world.t - self.blocked_since > DETOUR_AFTER_S
        if self.last_failure == "kinematic" or stuck:
            skill.anchors = skill.anchors - {arm.latched[f]}
            self.blocked_since = None
            if not skill.anchors:
                skill.failed = "unreachable"
                return None
            if self.last_failure == "kinematic":
                return None if arm.free_foot() is None else self._relatch(arm, world, arm.free_foot(), skill.point)
        return self._blocked(arm, world, None)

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
        for _ in range(6):
            path = self.plan(arm, world, goals, goal_foot, point)
            if path is None:
                return self._blocked(arm, world, None)
            anchor_foot, target = path
            swinging = OTHER[anchor_foot]
            disc = self.layout.discs[target]
            swing = self._swing(arm, world, swinging, disc.pos, disc.normal, None)
            if swing is not None:
                self.blocked_since = None
                self.pending = target
                return Primitive("release", swinging)
            if self.last_failure != "kinematic":
                return self._blocked(arm, world, target)
            # This step cannot be swung from the current posture: plan around it at once.
            self.bad_edges[(arm.latched[anchor_foot], target)] = world.t + AVOID_S
        return self._blocked(arm, world, None)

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
        for target in options[:6]:
            disc = self.layout.discs[target]
            if np.linalg.norm(sole.p - disc.pos) < 0.01:
                self.pending = target
                return Primitive("latch", free, disc=target)
            swing = self._swing(arm, world, free, disc.pos, disc.normal, None)
            if swing is not None:
                self.pending = target
                self.blocked_since = None
                return Primitive("move", free, swing=swing)
        return self._blocked(arm, world, None)

    def _blocked(self, arm: Arm, world: StationWorld, target: int | None) -> Primitive:
        if self.blocked_since is None:
            self.blocked_since = world.t
            self.stuck_since = world.t if self.stuck_since is None else self.stuck_since
        if (self.stuck_since is not None and world.t - self.stuck_since > YIELD_AFTER_S
                and self.detour is None and self._should_yield(arm, world)):
            self._start_yield(arm, world)
        elif world.t - self.blocked_since > DETOUR_AFTER_S:
            if target is not None:
                self.avoid[target] = world.t + AVOID_S
            if self.pending is not None:
                self.avoid[self.pending] = world.t + AVOID_S
                self.pending = None
            self.blocked_since = world.t
        self.wait_s += 0.4
        return Primitive("wait", duration=0.4 + 0.1 * (self.index % 4))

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

    def _start_yield(self, arm: Arm, world: StationWorld) -> None:
        other = world.arms[self.blocker]
        away = arm.center() - other.center()
        away[1:] = 0.0  # step back along the corridor
        if np.linalg.norm(away) < 1e-6:
            away = np.array([1.0 if arm.center()[0] < self.layout.length / 2 else -1.0, 0.0, 0.0])
        goal = arm.center() + 1.6 * away / np.linalg.norm(away)
        goal[0] = float(np.clip(goal[0], 0.6, self.layout.length - 0.6))
        near = np.flatnonzero(np.linalg.norm(self.layout.disc_pos - goal, axis=1) < 0.9)
        if not len(near):
            return
        self.detour = Skill("park", "a", point=goal, anchors=frozenset(int(d) for d in near))
        self.detour_until = world.t + 40.0
        self.yields += 1
        self.stuck_since = None
        self.blocked_since = None

    def _near(self, arm: Arm, point: np.ndarray) -> bool:
        return float(np.linalg.norm(arm.center() - point)) < 0.6

    def _usable(self, disc: int, world: StationWorld, arm: Arm, sensed: bool = True) -> bool:
        if disc in self.bad_discs or self.avoid.get(disc, -1.0) > world.t:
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
        obstacles = self._unit_obstacles(arm, world, exclude, skill)

        def clear(shoulders: np.ndarray, soles: np.ndarray) -> bool:
            if (shoulders < WALL_MARGIN).any() or (shoulders > hi - WALL_MARGIN).any():
                return False
            if (soles < -0.005).any() or (soles > hi + 0.005).any():
                return False
            if len(obstacles):
                # The ends of a swing may touch a unit on purpose (picking, placing, leaving it).
                ends = np.vstack((soles[0], soles[-1]))
                pts = np.vstack((shoulders, soles))
                away = np.linalg.norm(pts[:, None, :] - ends[None, :, :], axis=2).min(axis=1) > 0.3
                if away.any():
                    d = np.linalg.norm(pts[away][:, None, :] - obstacles[None, :, :], axis=2)
                    if d.min() < UNIT_RADIUS + 0.1:
                        return False
            return True

        rejected = []

        def accept(candidate) -> bool:
            ok = self._sweep_clear(arm, world, candidate)
            rejected.append(not ok)
            return ok

        swing = plan_swing(anchor, anchor_pose, start.p, start.R[:, 2], end, normal, clear, accept)
        if swing is None:
            self.last_failure = "conflict" if any(rejected) else "kinematic"
            return None
        self.last_failure = ""
        return swing

    def _unit_obstacles(self, arm: Arm, world: StationWorld, exclude: int | None, skill: Skill | None) -> np.ndarray:
        centers = []
        me = arm.center()
        for unit in world.units:
            if unit.index == exclude:
                continue
            if unit.where == "held" and unit.ref[0] == arm.index:
                continue
            if skill is not None and skill.site is not None and unit.where == "site" and unit.ref[0] == skill.site:
                continue
            c = unit.pose.p + 0.09 * unit.pose.R[:, 2]
            if np.linalg.norm(c - me) < SENSE_M:
                centers.append(c)
        return np.array(centers).reshape(-1, 3)

    def _sweep_clear(self, arm: Arm, world: StationWorld, swing) -> bool:
        from .kinematics import configure

        mine = []
        for k in range(0, len(swing.soles), 2):
            config = configure(swing.anchor, swing.anchor_pose, swing.soles[k], swing.normals[k])
            if config is None:
                return False
            bodies, sole_b = forward(config[1], config[0])
            mine.append(capsules(bodies, sole_b))
        center = arm.center()
        for other in world.arms:
            if other.index == arm.index:
                continue
            if np.linalg.norm(other.center() - center) > SENSE_M:
                continue
            theirs = [world.capsules_of(other)]
            prim = other.prim
            if prim is not None and prim.kind == "move":
                elapsed = world.t - other.prim_start
                for k in range(0, len(prim.swing.soles), 2):
                    if k / (len(prim.swing.soles) - 1) * prim.swing.duration_s < elapsed - 0.5:
                        continue
                    config = configure(prim.swing.anchor, prim.swing.anchor_pose, prim.swing.soles[k], prim.swing.normals[k])
                    if config is not None:
                        bodies, sole_b = forward(config[1], config[0])
                        theirs.append(capsules(bodies, sole_b))
            for s1, e1, r1 in mine:
                for s2, e2, r2 in theirs:
                    gap = segment_distances(s1, e1, s2, e2) - r1[:, None] - r2[None, :]
                    if gap.min() < CLEARANCE_M:
                        self.blocker = other.index
                        return False
            # A unit held by the other arm.
            for foot in "ab":
                if other.holding[foot] is not None:
                    c = world.units[other.holding[foot]].pose.p
                    for s1, e1, r1 in mine:
                        d = segment_distances(s1, e1, c[None, :], c[None, :])[:, 0] - r1
                        if d.min() < UNIT_RADIUS + CLEARANCE_M:
                            self.blocker = other.index
                            return False
        return True
