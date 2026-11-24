"""Ground truth for the search mission. Policies never receive this object or `Truth`."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .mission import (
    BATTERY_FAULT_S,
    DETECT_PER_STEP,
    DOCKS_PER_UGV,
    DT_S,
    EO,
    FORK_ARC_M,
    IR,
    RECHARGE_S,
    SENSOR_FAULT_S,
    SENSOR_M,
    SEPARATION_M,
    UAV_ENDURANCE_S,
    UAV_SPEED,
    UGV_SPEED,
    UGV_TRAVEL_M,
    Brief,
    Truth,
    ground_speed,
    wind_at,
)
from .radio import Packet, ReportRecord

PROXIMITY_M = 300.0
DOCK_RADIUS_M = 100.0
LOCATION_NOISE_M = 15.0
LOCATION_LIMIT_M = 50.0
TAKEOFF_CLEAR_M = 40.0
LAUNCH_GAP_S = 12.0  # a UGV launches one UAV at a time so they leave separated


@dataclass(frozen=True)
class Sighting:
    obj: int
    sensor: int
    x: float
    y: float


@dataclass(frozen=True, eq=False)
class NodeObs:
    t: float
    node: int
    pos: np.ndarray
    battery_s: float
    docked_on: int
    sensor_ok: bool
    wind: np.ndarray
    sightings: tuple[Sighting, ...]
    inbox: tuple[Packet, ...]
    nearby: np.ndarray
    trail: int
    arc: float
    blocked: bool
    travel_left: float
    dock_refused: bool
    free_docks: int
    visible_ugvs: tuple[tuple[int, float, float], ...] = ()  # onboard short-range sensing


@dataclass
class Command:
    velocity: np.ndarray | None = None
    trail_goal: tuple[int, float] | None = None
    dock: int | None = None
    undock: bool = False
    packets: tuple[Packet, ...] = ()
    wired: Packet | None = None


class SearchWorld:
    def __init__(self, brief: Brief, truth: Truth, rng: np.random.Generator) -> None:
        self.brief = brief
        self.truth = truth
        self.rng = rng
        count = brief.count
        self.is_uav = np.array([n.kind == "uav" for n in brief.nodes])
        self.ugvs = np.flatnonzero(~self.is_uav)
        self.uavs = np.flatnonzero(self.is_uav)
        self.alive = np.ones(count, dtype=bool)
        self.sensor_ok = np.ones(count, dtype=bool)
        self.battery = np.where(self.is_uav, UAV_ENDURANCE_S, np.inf)
        self.docked = np.array([n.carrier for n in brief.nodes], dtype=int)
        self.trail = np.full(count, -1, dtype=int)
        self.arc = np.zeros(count)
        self.travel = np.zeros(count)
        self.blocked = np.zeros(count, dtype=bool)
        self.dock_refused = np.zeros(count, dtype=bool)
        self.landed = np.zeros(count, dtype=bool)  # waiting on the ground beside a full UGV
        self.pos = np.zeros((count, 2))
        for u in self.ugvs.tolist():
            self.trail[u] = brief.home_trail[u]
            self.pos[u] = brief.trails[self.trail[u]].at(0.0)
        for v in self.uavs.tolist():
            self.pos[v] = self.pos[self.docked[v]]

        objects = len(truth.objects)
        self.seen = np.zeros((objects, 2, count), dtype=bool)
        self.reported_at = np.full(objects, np.inf)
        self.confirmed_at = np.full(objects, np.inf)
        self.invalid_reports = 0
        self.uav_lost = 0
        self.collisions = 0
        self.min_separation = float("inf")
        self._contact = np.zeros((count, count), dtype=bool)
        self._last_launch = np.full(count, -np.inf)
        self._sensor_fault_done = False
        self._battery_fault_done = False
        self._sightings: list[list[Sighting]] = [[] for _ in range(count)]

    @property
    def persons_reported(self) -> int:
        return int(np.isfinite(self.reported_at[self.truth.is_person]).sum())

    @property
    def complete(self) -> bool:
        return self.persons_reported == self.brief.persons

    def free_docks(self, ugv: int) -> int:
        return DOCKS_PER_UGV - int((self.docked == ugv).sum())

    def observe(self, node: int, t: float, inbox: list[Packet]) -> NodeObs:
        sightings = tuple(self._sightings[node])
        self._sightings[node] = []
        nearby = np.empty((0, 2))
        if self.is_uav[node] and self.docked[node] < 0:
            airborne = self.alive & self.is_uav & (self.docked < 0) & ~self.landed
            airborne[node] = False
            offset = self.pos[airborne] - self.pos[node]
            nearby = self.pos[airborne][(offset * offset).sum(axis=1) <= PROXIMITY_M**2]
        visible: tuple[tuple[int, float, float], ...] = ()
        if self.is_uav[node] and self.docked[node] < 0:
            gap = self.pos[self.ugvs] - self.pos[node]
            close = self.ugvs[(gap * gap).sum(axis=1) <= PROXIMITY_M**2]
            visible = tuple((int(u), float(self.pos[u, 0]), float(self.pos[u, 1])) for u in close)
        is_ugv = not self.is_uav[node]
        return NodeObs(
            t=t,
            node=node,
            pos=self.pos[node].copy(),
            battery_s=float(self.battery[node]),
            docked_on=int(self.docked[node]),
            sensor_ok=bool(self.sensor_ok[node]),
            wind=wind_at(t),
            sightings=sightings,
            inbox=tuple(inbox),
            nearby=nearby,
            trail=int(self.trail[node]),
            arc=float(self.arc[node]),
            blocked=bool(self.blocked[node]),
            travel_left=UGV_TRAVEL_M - float(self.travel[node]) if is_ugv else 0.0,
            dock_refused=bool(self.dock_refused[node]),
            free_docks=self.free_docks(node) if is_ugv else 0,
            visible_ugvs=visible,
        )

    def route_wired(self, commands: dict[int, Command]) -> list[list[Packet]]:
        """Deliver dock-connector packets between each UGV and the UAVs docked on it."""
        delivered: list[list[Packet]] = [[] for _ in range(self.brief.count)]
        for node, command in commands.items():
            if command.wired is None:
                continue
            if self.is_uav[node]:
                if self.docked[node] >= 0:
                    delivered[int(self.docked[node])].append(command.wired)
            else:
                for uav in np.flatnonzero(self.docked == node).tolist():
                    delivered[uav].append(command.wired)
        return delivered

    def step(self, t: float, commands: dict[int, Command]) -> None:
        self._faults(t)
        self._move_ugvs(commands)
        self._move_uavs(t, commands)
        self._check_separation()
        self._sense(t)

    def _faults(self, t: float) -> None:
        if not self._sensor_fault_done and t >= SENSOR_FAULT_S:
            self.sensor_ok[list(self.truth.sensor_faults)] = False
            self._sensor_fault_done = True
        if not self._battery_fault_done and t >= BATTERY_FAULT_S:
            failed = list(self.truth.battery_faults)
            self.uav_lost += int(self.alive[failed].sum())
            self.alive[failed] = False
            self.docked[failed] = -1
            self._battery_fault_done = True

    def _move_ugvs(self, commands: dict[int, Command]) -> None:
        for u in self.ugvs.tolist():
            self.blocked[u] = False
            command = commands.get(u)
            if command is None or command.trail_goal is None:
                continue
            goal_trail, goal_arc = command.trail_goal
            if goal_trail != self.trail[u]:
                if self.arc[u] <= FORK_ARC_M + 1e-6:
                    self.trail[u] = goal_trail
                else:
                    goal_arc = FORK_ARC_M  # trails only connect at the fork
            trail = self.brief.trails[self.trail[u]]
            limit = min(trail.length, self.truth.blocked_arc.get(int(self.trail[u]), np.inf))
            wanted = float(np.clip(goal_arc, 0.0, trail.length))
            if wanted > limit:
                wanted = limit
                self.blocked[u] = self.arc[u] >= limit - 1e-6
            budget = max(UGV_TRAVEL_M - self.travel[u], 0.0)
            step = min(abs(wanted - self.arc[u]), UGV_SPEED * DT_S, budget)
            self.arc[u] += np.sign(wanted - self.arc[u]) * step
            self.travel[u] += step
            self.pos[u] = trail.at(self.arc[u])

    def _move_uavs(self, t: float, commands: dict[int, Command]) -> None:
        wind = wind_at(t)
        charge = UAV_ENDURANCE_S / RECHARGE_S * DT_S
        for v in self.uavs.tolist():
            if not self.alive[v]:
                continue
            command = commands.get(v) or Command()
            self.dock_refused[v] = False
            carrier = int(self.docked[v])
            if carrier >= 0:
                if (
                    command.undock
                    and t - self._last_launch[carrier] >= LAUNCH_GAP_S
                    and self._takeoff_clear(v)
                ):
                    self._last_launch[carrier] = t
                    self.docked[v] = -1
                else:
                    self.battery[v] = min(self.battery[v] + charge, UAV_ENDURANCE_S)
                    self.pos[v] = self.pos[carrier]
                    continue

            was_landed = bool(self.landed[v])
            target = command.dock
            if target is not None and self.alive[target]:
                offset = self.pos[target] - self.pos[v]
                near = float(offset @ offset) <= DOCK_RADIUS_M**2
                has_slot = self.free_docks(target) > 0
                if near and has_slot:
                    self.landed[v] = False
                    self.docked[v] = target
                    self.pos[v] = self.pos[target]
                    continue
                if not has_slot and (near or was_landed):
                    self.landed[v] = True  # parked with no battery use until a dock opens
                    self.dock_refused[v] = True
                    continue
            if was_landed and not self._takeoff_clear(v):
                continue  # stays parked until the air above it is clear
            self.landed[v] = False

            velocity = np.zeros(2) if command.velocity is None else np.asarray(command.velocity)
            speed = float(np.hypot(velocity[0], velocity[1]))
            if speed > 1e-9:
                direction = velocity / speed
                velocity = direction * min(speed, ground_speed(direction, wind, UAV_SPEED))
            self.pos[v] += velocity * DT_S
            self.battery[v] -= DT_S
            if self.battery[v] <= 0.0:
                self.alive[v] = False
                self.uav_lost += 1

    def _takeoff_clear(self, uav: int) -> bool:
        airborne = self.alive & self.is_uav & (self.docked < 0) & ~self.landed
        airborne[uav] = False
        gap = self.pos[airborne] - self.pos[uav]
        return not ((gap * gap).sum(axis=1) < TAKEOFF_CLEAR_M**2).any()

    def _check_separation(self) -> None:
        airborne = np.flatnonzero(self.alive & self.is_uav & (self.docked < 0) & ~self.landed)
        contact = np.zeros_like(self._contact)
        if airborne.size >= 2:
            offset = self.pos[airborne, None, :] - self.pos[airborne[None, :], :]
            distance = np.hypot(offset[..., 0], offset[..., 1])
            first, second = np.triu_indices(airborne.size, k=1)
            gaps = distance[first, second]
            self.min_separation = min(self.min_separation, float(gaps.min()))
            close = gaps < SEPARATION_M
            contact[airborne[first[close]], airborne[second[close]]] = True
        self.collisions += int((contact & ~self._contact).sum())
        self._contact = contact

    def _sense(self, t: float) -> None:
        active = np.flatnonzero(self.alive & self.sensor_ok & (self.docked < 0) & ~self.landed)
        if active.size == 0:
            return
        offset = self.pos[active, None, :] - self.truth.objects[None, :, :]
        close = (offset * offset).sum(axis=2) <= SENSOR_M**2
        for k, j in zip(*np.nonzero(close)):
            node = int(active[k])
            obj = int(j)
            for sensor in self.brief.nodes[node].sensors:
                if not self.truth.visible[obj, sensor] or self.rng.random() >= DETECT_PER_STEP:
                    continue
                noise = self.rng.normal(0.0, LOCATION_NOISE_M, 2)
                estimate = self.truth.objects[obj] + noise
                self.seen[obj, sensor, node] = True
                if self.seen[obj, EO].any() and self.seen[obj, IR].any():
                    eo, ir = self.seen[obj, EO], self.seen[obj, IR]
                    if eo.sum() + ir.sum() >= 2 and (eo | ir).sum() >= 2:
                        self.confirmed_at[obj] = min(self.confirmed_at[obj], t + DT_S)
                self._sightings[node].append(
                    Sighting(obj, sensor, float(estimate[0]), float(estimate[1]))
                )

    def receive_report(self, record: ReportRecord, t: float) -> bool:
        """Command center scores a report only if the evidence behind it is real."""
        obj = record.obj
        valid = (
            bool(self.truth.is_person[obj])
            and record.eo_node != record.ir_node
            and bool(self.seen[obj, EO, record.eo_node])
            and bool(self.seen[obj, IR, record.ir_node])
            and float(np.hypot(*(np.array([record.x, record.y]) - self.truth.objects[obj])))
            <= LOCATION_LIMIT_M
        )
        if not valid:
            self.invalid_reports += 1
            return False
        self.reported_at[obj] = min(self.reported_at[obj], t)
        return True
