"""Orchestration for the station corridor mission.

Every robot keeps a store of timestamped facts (site progress, unit locations, task claims,
teammates' posture and tools, bad discs, tool rack contents). Tasks are derived from those
facts, never scripted:

    inspect(site)  camera     site not yet inspected
    prep(site)     fastener   inspection found the receptacle needs preparation
    carry(unit)    gripper    move the unit toward its site, one pick and place at a time
    hold(site)     gripper    put the staged unit into the receptacle and hold it
    fasten(site)   fastener   fasten the held unit (needs a holder at the same time)
    verify(site)   camera     check the installed unit
    relay(unit)    gripper    wait ahead of a unit being carried and take it over

A robot without the right tool can swap at a tool rack; that time is part of its cost.

Allocation is decentralized: each robot claims the task it can do at the lowest weighted
cost, and drops a claim when it hears a fresh claim with lower cost. Claims expire unless
refreshed, so a robot that fails silently loses its tasks to others.

Messaging modes:
    value     send facts when they change, most important first, and forward news once
    periodic  broadcast every fact on a fixed period
    central   robots report to a station coordinator, which assigns tasks
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .controller import SENSE_M, Controller, Skill, make_skill
from .kinematics import STEP_MAX
from .layout import Layout
from .world import OP_S, OTHER, Arm, Primitive, StationWorld, work_point

FACT_BYTES = {"site": 5, "held": 4, "unit": 8, "claim": 10, "peer": 24, "bad": 4, "slot": 4, "assign": 8}
HEADER_BYTES = 16
TASK_TOOL = {"inspect": "camera", "verify": "camera", "prep": "fastener", "fasten": "fastener",
             "carry": "gripper", "hold": "gripper", "relay": "gripper"}
WEIGHT = {"carry": 2.0, "hold": 2.2, "fasten": 1.8, "inspect": 1.4, "prep": 1.2, "verify": 1.0, "relay": 0.8}
PRIORITY = {"claim": 3, "site": 3, "held": 3, "assign": 3, "unit": 2, "bad": 2, "slot": 1, "peer": 1}
S_PER_M = 11.0  # walking time per metre, for cost estimates
CARRY_S_PER_M = 28.0  # transport time per metre for one robot
SWAP_S = 12.0


@dataclass(frozen=True)
class StationConfig:
    messaging: str = "value"  # value | periodic | central
    period_s: float = 1.0
    relay: bool = True
    heartbeat_s: float = 5.0
    claim_ttl_s: float = 30.0
    claim_refresh_s: float = 8.0
    decide_s: float = 2.0
    max_packet_bytes: int = 240
    min_send_gap_s: float = 0.4


def fact_bytes(key: tuple) -> int:
    return FACT_BYTES[key[0]]


class Facts:
    """Timestamped key-value store. A newer stamp wins; stamps are (time, origin)."""

    def __init__(self) -> None:
        self.data: dict = {}

    def put(self, key: tuple, value, stamp: tuple) -> bool:
        old = self.data.get(key)
        if old is not None and old[1] >= stamp:
            return False
        if old is not None and old[0] == value and old[1][1] == stamp[1]:
            self.data[key] = (value, stamp)
            return False
        self.data[key] = (value, stamp)
        return True

    def get(self, key: tuple, default=None):
        item = self.data.get(key)
        return default if item is None else item[0]

    def stamp(self, key: tuple) -> tuple | None:
        item = self.data.get(key)
        return None if item is None else item[1]


@dataclass
class Shared:
    """Precomputed geometry shared by all robots in a run."""

    layout: Layout
    staging: list[frozenset] = field(init=False)

    def __post_init__(self) -> None:
        layout = self.layout
        self.staging = []
        for k in range(len(layout.sites)):
            hold_point, hold_n = work_point(layout, "hold", site=k)
            hold_anchors = set(int(a) for a in layout.anchors_for(hold_point, hold_n))
            discs = set()
            for d in range(len(layout.discs)):
                if np.linalg.norm(layout.disc_pos[d] - layout.sites[k].pos) > 2.2:
                    continue
                point, normal = work_point(layout, "place", disc=d)
                if hold_anchors & set(int(a) for a in layout.anchors_for(point, normal)):
                    discs.add(d)
            self.staging.append(frozenset(discs))


class StationPolicy:
    def __init__(self, shared: Shared, index: int, team: int, config: StationConfig) -> None:
        self.shared = shared
        self.layout = shared.layout
        self.index = index
        self.team = team
        self.config = config
        self.facts = Facts()
        self.ctrl = Controller(self.layout, index)
        self.task: tuple | None = None
        self.task_since = 0.0
        self.queue: list[Skill] = []
        self.pending: dict = {}  # key -> priority, facts waiting to be sent
        self.last_send = -1e9
        self.last_heartbeat = -1e9
        self.last_period = -1e9
        self.last_decide = -1e9
        self.last_refresh = -1e9
        self.retry_at = 0.0
        self.bytes_sent = 0
        self.task_log: list = []
        self.unplaceable: set = set()
        for s, tool in enumerate(self.layout.tool_slot_contents):
            self.facts.put(("slot", s), tool, (0.0, -1))
        for u, d in enumerate(self.layout.unit_discs):
            self.facts.put(("unit", u), ("disc", d), (0.0, -1))

    # ================================================================== tick
    def tick(self, arm: Arm, world: StationWorld, inbox: list) -> tuple[Primitive | None, list]:
        t = world.t
        for packet in inbox:
            self._receive(packet, t)
        events, arm.events = arm.events, []
        self.ctrl.absorb(events, t)
        self._events(arm, world, events)
        self._sense(arm, world)
        self._publish_self(arm, t)
        self._update_controller_beliefs()
        if self.config.messaging != "central":
            self._decide(arm, world)
        else:
            self._follow_assignment(arm, world)
        self._advance_task(arm, world)
        prim = self.ctrl.act(arm, world)
        return prim, self._outgoing(t)

    # ================================================================== facts
    def _put(self, key: tuple, value, t: float, origin: int | None = None) -> None:
        origin = self.index if origin is None else origin
        if self.facts.put(key, value, (t, origin)):
            self.pending[key] = PRIORITY[key[0]]

    def _receive(self, packet: dict, t: float) -> None:
        if self.config.messaging == "central" and packet.get("src") != "station":
            return
        for key, value, stamp in packet["facts"]:
            if self.facts.put(key, value, stamp):
                if self.config.messaging == "value" and t - stamp[0] < 60.0:
                    self.pending[key] = PRIORITY[key[0]] - 0.5  # forward news once

    def _events(self, arm: Arm, world: StationWorld, events: list) -> None:
        t = world.t
        for event in events:
            kind = event[0]
            if kind == "found":
                self._put(("site", event[1], "prep"), bool(event[2]), t)
            elif kind == "tool_fault":
                self._put(("peer", self.index), self._peer_value(arm), t)
                skill = self.ctrl.skill
                if skill is not None and skill.foot == event[1] and arm.holding[event[1]] is None:
                    self.ctrl.skill = None  # replan around the broken tool
            elif kind == "done":
                prim = event[1]
                if prim.kind == "hold":
                    self._put(("held", prim.site), False, t)
                    continue
                if prim.kind != "op":
                    continue
                op = prim.op
                if op == "inspect":
                    self._put(("site", prim.site, "inspected"), True, t)
                elif op == "prep":
                    self._put(("site", prim.site, "prepped"), True, t)
                elif op == "fasten":
                    self._put(("site", prim.site, "installed"), True, t)
                    self._put(("held", prim.site), False, t)
                elif op == "verify":
                    self._put(("site", prim.site, "verified"), True, t)
                elif op == "pick":
                    self._put(("unit", prim.unit), ("held", self.index), t)
                elif op == "place":
                    unit = self._unit_of_place(arm, world, prim)
                    if unit is not None:
                        self._put(("unit", unit), ("disc", prim.place_disc), t)
                elif op in ("deposit", "mount"):
                    self._put(("slot", prim.slot), world.slots[prim.slot], t)
            elif kind == "failed":
                prim, reason = event[1], event[2]
                if prim.kind == "latch" and reason == "bad disc":
                    self._put(("bad", prim.disc), True, t)
                if prim.kind == "op" and reason == "done":
                    self._put(("site", prim.site, "inspected"), True, t)
        # A hold starts when the unit goes into the receptacle.
        if arm.prim is not None and arm.prim.kind == "hold" and not self.facts.get(("held", arm.prim.site)):
            self._put(("held", arm.prim.site), True, t)

    def _unit_of_place(self, arm: Arm, world: StationWorld, prim: Primitive) -> int | None:
        for unit in world.units:
            if unit.where == "disc" and unit.ref[0] == prim.place_disc:
                return unit.index
        return None

    def _sense(self, arm: Arm, world: StationWorld) -> None:
        """Onboard cameras: units and receptacles within SENSE_M are seen as they are."""
        t = world.t
        me = arm.center()
        for unit in world.units:
            if np.linalg.norm(unit.pose.p - me) > SENSE_M:
                continue
            if unit.where == "disc":
                value = ("disc", unit.ref[0])
            elif unit.where == "site":
                value = ("site", unit.ref[0])
            else:
                value = ("held", unit.ref[0])
            if self.facts.get(("unit", unit.index)) != value:
                self._put(("unit", unit.index), value, t)
        for k, site in enumerate(self.layout.sites):
            if np.linalg.norm(site.pos - me) > SENSE_M:
                continue
            truth = world.sites[k]
            if truth.installed and not self.facts.get(("site", k, "installed")):
                self._put(("site", k, "installed"), True, t)
            held = truth.held_by is not None
            if bool(self.facts.get(("held", k))) != held:
                self._put(("held", k), held, t)
        for s in range(len(self.layout.tool_slots)):
            if np.linalg.norm(self.layout.tool_slots[s].pos - me) < SENSE_M:
                if self.facts.get(("slot", s)) != world.slots[s]:
                    self._put(("slot", s), world.slots[s], t)

    def _peer_value(self, arm: Arm) -> tuple:
        c = arm.center()
        return (
            (round(float(c[0]), 2), round(float(c[1]), 2), round(float(c[2]), 2)),
            (arm.latched["a"], arm.latched["b"]),
            (arm.tools["a"], arm.tools["b"]),
            (arm.tool_ok["a"], arm.tool_ok["b"]),
        )

    def _publish_self(self, arm: Arm, t: float) -> None:
        value = self._peer_value(arm)
        old = self.facts.get(("peer", self.index))
        moved = old is None or old[1] != value[1] or old[2:] != value[2:]
        if moved or t - self.last_heartbeat >= self.config.heartbeat_s:
            self.facts.data[("peer", self.index)] = (value, (t, self.index))
            self.pending[("peer", self.index)] = PRIORITY["peer"]
            self.last_heartbeat = t
        if self.task is not None and t - self.last_refresh >= self.config.claim_refresh_s:
            self._claim(self.task, self._effective_cost(self.task, arm, t) or 0.0, t)

    def _update_controller_beliefs(self) -> None:
        occupied = set()
        for key, (value, _) in self.facts.data.items():
            if key[0] == "peer" and key[1] != self.index:
                occupied.update(d for d in value[1] if d is not None)
            elif key[0] == "unit" and value[0] == "disc":
                occupied.add(value[1])
            elif key[0] == "bad":
                self.ctrl.bad_discs.add(key[1])
        self.ctrl.believed_occupied = occupied

    # ================================================================== tasks
    def fresh(self, robot: int, t: float) -> bool:
        stamp = self.facts.stamp(("peer", robot))
        return stamp is not None and t - stamp[0] <= self.config.claim_ttl_s

    def site_ready(self, k: int) -> bool:
        f = self.facts
        if not f.get(("site", k, "inspected")):
            return False
        return bool(f.get(("site", k, "prepped"))) or f.get(("site", k, "prep")) is False

    def unit_location(self, u: int) -> tuple | None:
        return self.facts.get(("unit", u))

    def available(self, t: float) -> list[tuple]:
        f = self.facts
        tasks = []
        for k in range(len(self.layout.sites)):
            if not f.get(("site", k, "inspected")):
                tasks.append(("inspect", k))
            elif f.get(("site", k, "prep")) and not f.get(("site", k, "prepped")):
                tasks.append(("prep", k))
            installed = f.get(("site", k, "installed"))
            if installed:
                if not f.get(("site", k, "verified")):
                    tasks.append(("verify", k))
                continue
            loc = self.unit_location(k)
            if loc is None:
                continue
            staged = loc[0] == "disc" and loc[1] in self.shared.staging[k]
            held_by_other = loc[0] == "held" and loc[1] != self.index and self.fresh(loc[1], t)
            if loc[0] == "site" or f.get(("held", k)):
                tasks.append(("fasten", k))
                continue
            if not staged and not held_by_other:
                tasks.append(("carry", k))
            if (staged or (loc[0] == "held" and loc[1] == self.index)) and self.site_ready(k):
                tasks.append(("hold", k))
            if self.config.relay and loc[0] in ("disc", "held") and not staged:
                tasks.append(("relay", k))
            if self._claimed_by_other(("hold", k), t) is not None:
                tasks.append(("fasten", k))
        return tasks

    def _claimed_by_other(self, task: tuple, t: float) -> tuple | None:
        best = None
        for key, (value, stamp) in self.facts.data.items():
            if key[0] != "claim" or key[1] != task or key[2] == self.index:
                continue
            cost, active = value
            if not active or t - stamp[0] > self.config.claim_ttl_s or not self.fresh(key[2], t):
                continue
            if best is None or (cost, key[2]) < best:
                best = (cost, key[2])
        return best

    def _claim(self, task: tuple, cost: float, t: float) -> None:
        self.last_refresh = t
        key = ("claim", task, self.index)
        self.facts.data[key] = ((round(cost, 1), True), (t, self.index))
        self.pending[key] = PRIORITY["claim"]

    def _release(self, task: tuple, t: float) -> None:
        key = ("claim", task, self.index)
        self.facts.data[key] = ((0.0, False), (t, self.index))
        self.pending[key] = PRIORITY["claim"]

    def task_point(self, task: tuple) -> np.ndarray | None:
        op, k = task
        if op in ("carry", "relay"):
            loc = self.unit_location(k)
            if loc is None:
                return None
            if loc[0] == "disc":
                return self.layout.disc_pos[loc[1]]
            if loc[0] == "held":
                peer = self.facts.get(("peer", loc[1]))
                return None if peer is None else np.array(peer[0])
            return None
        return self.layout.sites[k].pos

    def working_foot(self, arm: Arm, tool: str) -> str | None:
        for foot in "ab":
            if arm.tools[foot] == tool and arm.tool_ok[foot]:
                return foot
        return None

    def _swap_plan(self, arm: Arm, tool: str, me: np.ndarray) -> tuple | None:
        """(foot, deposit slot or None, mount slot) at the nearest rack that allows it."""
        slots = [(s, self.facts.get(("slot", s))) for s in range(len(self.layout.tool_slots))]
        broken = [f for f in "ab" if arm.tools[f] and not arm.tool_ok[f]]
        empty_foot = [f for f in "ab" if not arm.tools[f]]
        foot = (broken or empty_foot or ["b" if arm.tools["a"] == "gripper" else "a"])[0]
        best = None
        for s, content in slots:
            if content != tool:
                continue
            pos = self.layout.tool_slots[s].pos
            deposit = None
            if arm.tools[foot]:
                empties = [e for e, c in slots if not c and np.linalg.norm(self.layout.tool_slots[e].pos - pos) < 1.2]
                if not empties:
                    continue
                deposit = empties[0]
            d = float(np.linalg.norm(pos - me))
            if best is None or d < best[0]:
                best = (d, foot, deposit, s)
        return None if best is None else best[1:]

    def _cost(self, task: tuple, arm: Arm) -> float | None:
        op, k = task
        point = self.task_point(task)
        if point is None:
            return None
        me = arm.center()
        tool = TASK_TOOL[op]
        if self.working_foot(arm, tool) is None:
            swap = self._swap_plan(arm, tool, me)
            if swap is None:
                return None
            rack = self.layout.tool_slots[swap[2]].pos
            travel = (np.linalg.norm(rack - me) + np.linalg.norm(point - rack)) * S_PER_M + 2 * SWAP_S
        else:
            travel = float(np.linalg.norm(point - me)) * S_PER_M
        if op == "carry":
            loc = self.unit_location(k)
            holding_it = loc is not None and loc[0] == "held" and loc[1] == self.index
            if holding_it:
                travel = 0.0
            remaining = float(np.linalg.norm(point - self.layout.sites[k].pos))
            return travel + remaining * CARRY_S_PER_M
        if op == "relay":
            return travel + 30.0
        return travel + OP_S.get(op, 10.0)

    def _effective_cost(self, task: tuple, arm: Arm, t: float) -> float | None:
        """Own cost for a task I hold, raised while I am stuck so a teammate can take over."""
        cost = self._cost(task, arm)
        if cost is None:
            return None
        stuck = self.ctrl.stuck_since
        return cost + (2.0 * (t - stuck) if stuck is not None else 0.0)

    def _decide(self, arm: Arm, world: StationWorld) -> None:
        t = world.t
        committed = any(arm.holding[f] is not None for f in "ab") or (
            arm.prim is not None and arm.prim.kind in ("op", "hold"))
        if self.task is not None and not committed:
            if self.task not in self.available(t):
                self._drop(t)
            else:
                rival = self._claimed_by_other(self.task, t)
                mine = self._effective_cost(self.task, arm, t)
                if rival is not None and mine is not None and rival < (mine, self.index):
                    self._drop(t)
        if t < self.retry_at:
            return
        if self.task is not None:
            # Relay is a filler: keep looking for real work while waiting ahead of a unit.
            if self.task[0] != "relay" or t - self.last_decide < self.config.decide_s:
                return
        elif t - self.last_decide < 0.5:
            return
        self.last_decide = t
        best = None
        for task in self.available(t):
            cost = self._cost(task, arm)
            if cost is None:
                continue
            rival = self._claimed_by_other(task, t)
            if rival is not None and rival < (cost, self.index):
                continue
            if task[0] == "hold" and any(arm.holding[f] is not None for f in "ab"):
                cost = 0.0
            score = cost / WEIGHT[task[0]]
            if best is None or score < best[0]:
                best = (score, task, cost)
        if best is None:
            if self.task is None:
                self._idle(arm, world)
            return
        if best[1] == self.task:
            return
        if self.task is not None:
            if committed:
                return
            self._release(self.task, t)
        self._start(best[1], best[2], arm, world)

    def _idle(self, arm: Arm, world: StationWorld) -> None:
        """With nothing to do, park where no teammate or open work is close."""
        skill = self.ctrl.skill
        if skill is not None and skill.op == "park" and not skill.done and not skill.failed:
            return
        me = arm.center()
        busy = [np.array(v[0]) for key, (v, _) in self.facts.data.items()
                if key[0] == "peer" and key[1] != self.index and self.fresh(key[1], world.t)]
        busy += [self.layout.sites[k].pos for k in range(len(self.layout.sites))
                 if not self.facts.get(("site", k, "verified"))]
        if not busy:
            return
        busy = np.array(busy)
        if np.linalg.norm(busy - me, axis=1).min() > 2.0:
            return
        layout = self.layout
        rng = np.random.default_rng([self.index, int(world.t)])
        candidates = rng.choice(len(layout.discs), size=60, replace=False)
        best = None
        for d in candidates:
            pos = layout.disc_pos[d]
            room = float(np.linalg.norm(busy - pos, axis=1).min())
            score = room - 0.15 * float(np.linalg.norm(pos - me))
            if best is None or score > best[0]:
                best = (score, pos)
        near = np.flatnonzero(np.linalg.norm(layout.disc_pos - best[1], axis=1) < 0.6)
        self.ctrl.skill = Skill("park", "a", point=best[1], anchors=frozenset(int(d) for d in near))

    def _drop(self, t: float) -> None:
        if self.task is not None:
            self._release(self.task, t)
        self.task = None
        self.queue = []
        self.ctrl.skill = None
        self.retry_at = t + 0.5

    def _start(self, task: tuple, cost: float, arm: Arm, world: StationWorld) -> None:
        t = world.t
        self.task = task
        self.task_since = t
        self.queue = []
        self.ctrl.skill = None
        self._claim(task, cost, t)
        self.task_log.append((round(t, 1), task))

    # ================================================================== execution
    def _advance_task(self, arm: Arm, world: StationWorld) -> None:
        t = world.t
        if self.task is None:
            return
        skill = self.ctrl.skill
        if skill is not None and not skill.done and not skill.failed:
            return
        if skill is not None and skill.failed:
            reason = skill.failed
            self.ctrl.skill = None
            if reason in ("nothing held", "site not ready for unit", "holder left"):
                self.retry_at = t + 2.0
                return
            if reason == "unreachable" and skill.op == "place" and skill.place_disc is not None:
                self.unplaceable.add(skill.place_disc)
            elif reason in ("done", "not needed", "not installed", "cannot pick", "unit held", "cannot place",
                            "unreachable"):
                self._drop(t)
                return
        if t < self.retry_at:
            return
        op, k = self.task
        tool = TASK_TOOL[op]
        foot = self.working_foot(arm, tool)
        holding = [f for f in "ab" if arm.holding[f] is not None]
        if foot is None and not holding:
            swap = self._swap_plan(arm, tool, arm.center())
            if swap is None:
                self._drop(t)
                return
            swap_foot, deposit, mount = swap
            if arm.tools[swap_foot]:
                self.ctrl.skill = make_skill(self.layout, "deposit", swap_foot, self.task, slot=deposit)
            else:
                self.ctrl.skill = make_skill(self.layout, "mount", swap_foot, self.task, slot=mount)
            return
        if skill is not None and skill.done and skill.op in ("verify", "inspect", "prep", "fasten"):
            self.task = None
            self.ctrl.skill = None
            self._release((op, k), t)
            return
        if op in ("inspect", "prep", "verify", "fasten"):
            self.ctrl.skill = make_skill(self.layout, op, foot, self.task, site=k)
            return
        if op == "relay":
            self._relay(arm, world, k, foot)
            return
        self._transport(arm, world, op, k, foot or holding[0])

    def _transport(self, arm: Arm, world: StationWorld, op: str, k: int, foot: str) -> None:
        t = world.t
        loc = self.unit_location(k)
        holding = arm.holding[foot] is not None
        layout = self.layout
        if not holding:
            if loc is None or loc[0] == "site":
                self._drop(t)
                return
            if op == "carry" and loc[0] == "disc" and loc[1] in self.shared.staging[k]:
                self.task = None
                self._release(("carry", k), t)
                return
            unit = world.units[k]
            if np.linalg.norm(unit.pose.p - arm.center()) > SENSE_M and loc[0] == "held":
                peer = self.facts.get(("peer", loc[1]))
                if peer is None:
                    self._drop(t)
                    return
                self.ctrl.skill = Skill("park", OTHER[foot], point=np.array(peer[0]),
                                        anchors=frozenset(int(a) for a in np.flatnonzero(
                                            np.linalg.norm(layout.disc_pos - np.array(peer[0]), axis=1) < 1.0)))
                return
            point = unit.pose.p + (unit.pose.R[:, 2] * (0.18 + 0.08))
            normal = unit.pose.R[:, 2]
            skill = Skill("pick", foot, unit=k, point=point, normal=normal,
                          anchors=frozenset(int(a) for a in layout.anchors_for(point, normal)), tag=self.task)
            if op == "hold":
                hold_point, hold_n = work_point(layout, "hold", site=k)
                both = skill.anchors & frozenset(int(a) for a in layout.anchors_for(hold_point, hold_n))
                if both:
                    skill.anchors = both
            elif self.config.relay:
                # Prefer to pick from the side of the unit that faces the site.
                site_x = layout.sites[k].pos[0]
                ahead = frozenset(a for a in skill.anchors
                                  if (layout.disc_pos[a][0] - point[0]) * np.sign(site_x - point[0]) > -0.3)
                if ahead:
                    skill.anchors = ahead
            self.ctrl.skill = skill
            return
        anchor = OTHER[foot]
        anchor_disc = arm.latched[anchor]
        if anchor_disc is None:
            return
        hold_point, hold_n = work_point(layout, "hold", site=k)
        if anchor_disc in set(int(a) for a in layout.anchors_for(hold_point, hold_n)) and self.site_ready(k) \
                and not self.facts.get(("site", k, "installed")):
            if self.task != ("hold", k):
                self._release(self.task, t)
                self.task = ("hold", k)
                self._claim(self.task, 0.0, t)
            self.ctrl.skill = make_skill(layout, "hold", foot, self.task, site=k)
            return
        target = self._placement(arm, world, k, anchor_disc)
        if target is None:
            self.retry_at = t + 2.0
            return
        self.ctrl.skill = make_skill(layout, "place", foot, self.task, place_disc=target)
        self.ctrl.skill.anchors = frozenset({anchor_disc})

    def _placement(self, arm: Arm, world: StationWorld, k: int, anchor_disc: int) -> int | None:
        """Free disc within reach that brings the unit closest to its site (or a staging disc)."""
        layout = self.layout
        site = layout.sites[k].pos
        reach = layout.shoulders[anchor_disc]
        current = world.units[k].pose.p
        best = None
        teammates = []
        if self.config.relay:
            for key, (value, stamp) in self.facts.data.items():
                if key[0] == "claim" and key[1] == ("relay", k) and key[2] != self.index and value[1]:
                    peer = self.facts.get(("peer", key[2]))
                    if peer is not None:
                        teammates.extend(d for d in peer[1] if d is not None)
        for d in range(len(layout.discs)):
            if world.disc_owner[d] != -1 or d in self.ctrl.bad_discs or d in self.unplaceable:
                continue
            point, normal = work_point(layout, "place", disc=d)
            shoulder = point + 0.16 * normal
            span = float(np.linalg.norm(shoulder - reach))
            if not 0.36 <= span <= STEP_MAX - 0.02:
                continue
            if float(np.dot(normal, layout.disc_normal[anchor_disc])) < -0.5:
                continue
            gain = float(np.linalg.norm(current - site) - np.linalg.norm(layout.disc_pos[d] - site))
            score = -np.linalg.norm(layout.disc_pos[d] - site)
            if d in self.shared.staging[k]:
                score += 5.0
            if teammates and any(
                0.36 <= np.linalg.norm(layout.shoulders[a] - shoulder) <= STEP_MAX - 0.02 for a in teammates
            ):
                score += 1.0  # where a relaying teammate can take it
            if gain < 0.2 and d not in self.shared.staging[k]:
                continue
            if best is None or score > best[0]:
                best = (score, d)
        return None if best is None else best[1]

    def _relay(self, arm: Arm, world: StationWorld, k: int, foot: str) -> None:
        """Wait ahead of the unit, within reach of where the carrier will put it next."""
        loc = self.unit_location(k)
        point = self.task_point(("relay", k))
        if loc is None or point is None:
            self._drop(world.t)
            return
        layout = self.layout
        site = layout.sites[k].pos
        direction = np.sign(site[0] - point[0]) or 1.0
        target_x = point[0] + direction * min(1.9, abs(site[0] - point[0]))
        near = np.flatnonzero(np.abs(layout.disc_pos[:, 0] - target_x) < 0.4)
        if not len(near):
            self._drop(world.t)
            return
        self.ctrl.skill = Skill("park", OTHER[foot], point=np.array([target_x, *point[1:]]),
                                anchors=frozenset(int(a) for a in near), tag=self.task)

    # ================================================================== central mode
    def _follow_assignment(self, arm: Arm, world: StationWorld) -> None:
        t = world.t
        assigned = self.facts.get(("assign", self.index))
        committed = any(arm.holding[f] is not None for f in "ab") or (
            arm.prim is not None and arm.prim.kind in ("op", "hold"))
        if assigned is None:
            return
        assigned = tuple(assigned) if assigned else None
        if assigned != self.task and not committed:
            self.task = assigned
            self.queue = []
            self.ctrl.skill = None
            if assigned is not None:
                self.task_log.append((round(t, 1), assigned))

    # ================================================================== messaging
    def _outgoing(self, t: float) -> list:
        mode = self.config.messaging
        if mode == "periodic":
            if t - self.last_period < self.config.period_s:
                return []
            self.last_period = t
            self.pending.clear()
            return self._packets(list(self.facts.data.keys()))
        if mode == "central":
            if t - self.last_period < self.config.period_s:
                return []
            self.last_period = t
            keys = [k for k in self.pending if k[0] != "assign"]
            keys.append(("peer", self.index))
            self.pending.clear()
            return self._packets(list(dict.fromkeys(keys)))
        if not self.pending or t - self.last_send < self.config.min_send_gap_s:
            return []
        self.last_send = t
        order = sorted(self.pending, key=lambda k: -self.pending[k])
        chosen, size = [], HEADER_BYTES
        for key in order:
            b = fact_bytes(key)
            if size + b > self.config.max_packet_bytes:
                break
            chosen.append(key)
            size += b
        for key in chosen:
            del self.pending[key]
        return self._packets(chosen)

    def _packets(self, keys: list) -> list:
        packets, facts, size = [], [], HEADER_BYTES
        for key in keys:
            if key not in self.facts.data:
                continue
            b = fact_bytes(key)
            if size + b > self.config.max_packet_bytes and facts:
                packets.append(({"facts": facts}, size))
                facts, size = [], HEADER_BYTES
            value, stamp = self.facts.data[key]
            facts.append((key, value, stamp))
            size += b
        if facts:
            packets.append(({"facts": facts}, size))
        self.bytes_sent += sum(s for _, s in packets)
        return packets


class Coordinator:
    """Station computer for the central mode: gathers reports and assigns tasks greedily."""

    def __init__(self, shared: Shared, team: int, config: StationConfig, arms_view: list) -> None:
        self.shared = shared
        self.team = team
        self.config = config
        self.proxy = [StationPolicy(shared, i, team, config) for i in range(team)]
        self.facts = Facts()
        self.last = -1e9
        self.bytes_sent = 0
        self.assigned: dict = {}

    def tick(self, t: float, inbox: list) -> list:
        for packet in inbox:
            for key, value, stamp in packet["facts"]:
                self.facts.put(key, value, stamp)
        if t - self.last < self.config.period_s:
            return []
        self.last = t
        for proxy in self.proxy:
            proxy.facts = self.facts
        peers = {i: self.facts.get(("peer", i)) for i in range(self.team)}
        alive = [i for i, p in peers.items() if p is not None and self.proxy[0].fresh(i, t)]
        taken: set = set()
        assignment: dict = {}
        # Keep tasks that are in progress, then fill the rest greedily by weighted cost.
        for i in alive:
            current = self.assigned.get(i)
            if current is not None and current in self.proxy[i].available_for_central(t, i):
                assignment[i] = current
                taken.add(current)
        free = [i for i in alive if i not in assignment]
        while free:
            best = None
            for i in free:
                view = _ArmView(peers[i])
                for task in self.proxy[i].available_for_central(t, i):
                    if task in taken:
                        continue
                    cost = self.proxy[i]._cost(task, view)
                    if cost is None:
                        continue
                    score = cost / WEIGHT[task[0]]
                    if best is None or score < best[0]:
                        best = (score, i, task)
            if best is None:
                break
            _, i, task = best
            assignment[i] = task
            taken.add(task)
            free.remove(i)
        self.assigned = assignment
        facts = []
        size = HEADER_BYTES
        for i in range(self.team):
            value = list(assignment[i]) if i in assignment else []
            stamp = (t, -1)
            self.facts.put(("assign", i), value, stamp)
            facts.append((("assign", i), value, stamp))
            size += FACT_BYTES["assign"]
        for key, (value, stamp) in self.facts.data.items():
            if key[0] in ("site", "held", "unit", "bad", "slot") and t - stamp[0] < 5.0:
                facts.append((key, value, stamp))
                size += FACT_BYTES[key[0]]
        self.bytes_sent += size
        return [({"facts": facts}, size)]


class _ArmView:
    """What the coordinator knows about a robot, shaped like an Arm for cost estimates."""

    def __init__(self, peer: tuple) -> None:
        self._center = np.array(peer[0])
        self.latched = {"a": peer[1][0], "b": peer[1][1]}
        self.tools = {"a": peer[2][0], "b": peer[2][1]}
        self.tool_ok = {"a": peer[3][0], "b": peer[3][1]}
        self.holding = {"a": None, "b": None}

    def center(self) -> np.ndarray:
        return self._center


def _available_for_central(self: StationPolicy, t: float, robot: int) -> list:
    saved = self.index
    self.index = robot
    try:
        tasks = [task for task in self.available(t) if task[0] != "relay"]
    finally:
        self.index = saved
    return tasks


StationPolicy.available_for_central = _available_for_central
