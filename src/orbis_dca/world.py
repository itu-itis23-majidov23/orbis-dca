"""Ground-truth world. Policies never receive a reference to this object."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from .scenario import Scenario, TaskSpec


@dataclass(frozen=True)
class Observation:
    """Everything a robot may know directly at one decision point."""

    t: float
    robot_id: str
    pos: np.ndarray
    vel: np.ndarray
    holding: str | None  # id of the held component
    completed: tuple[str, ...]  # tasks this robot personally saw finish
    inbox: tuple[Any, ...]
    nearby: np.ndarray | None = None  # positions from onboard proximity sensing


@dataclass(frozen=True)
class Action:
    cmd_vel: np.ndarray
    work_task: str | None = None
    release: bool = False
    outgoing: tuple[Any, ...] = ()


@dataclass
class SafetyStats:
    robot_collisions: int = 0
    structure_collisions: int = 0
    unsafe_contact_s: float = 0.0
    premature_releases: int = 0
    duplicate_work_s: float = 0.0
    min_separation_m: float = float("inf")

    def to_dict(self) -> dict[str, float]:
        return {
            "robot_collisions": self.robot_collisions,
            "structure_collisions": self.structure_collisions,
            "unsafe_contact_s": round(self.unsafe_contact_s, 3),
            "premature_releases": self.premature_releases,
            "duplicate_work_s": round(self.duplicate_work_s, 3),
            "min_separation_m": round(self.min_separation_m, 3),
        }


@dataclass
class World:
    scenario: Scenario
    pos: dict[str, np.ndarray] = field(init=False)
    vel: dict[str, np.ndarray] = field(init=False)
    progress: dict[str, float] = field(init=False)
    done_at: dict[str, float] = field(init=False)
    holder: dict[str, str | None] = field(init=False)
    safety: SafetyStats = field(init=False, default_factory=SafetyStats)
    rng: np.random.Generator | None = None  # needed only when sensing noise is configured

    def __post_init__(self) -> None:
        s = self.scenario
        self.pos = {r.id: np.array(r.start, dtype=float) for r in s.robots}
        self.vel = {r.id: np.zeros(3) for r in s.robots}
        self.progress = {t.id: 0.0 for t in s.tasks}
        self.done_at = {}
        self.holder = {c.id: None for c in s.components}
        self._held_by: dict[str, str] = {}
        self._specs = {r.id: r for r in s.robots}
        self._completed: dict[str, list[str]] = {r.id: [] for r in s.robots}
        self._fired: set[int] = set()
        self._ids = sorted(self.pos)
        count = len(self._ids)
        self._radii = np.array([self._specs[r].radius for r in self._ids])
        self._upper = np.triu_indices(count, k=1)
        self._touching_robots = np.zeros(len(self._upper[0]), dtype=bool)
        self._touching_structure = np.zeros(count, dtype=bool)
        self._box_lo = np.array([b.lo for b in s.boxes], dtype=float).reshape(-1, 3)
        self._box_hi = np.array([b.hi for b in s.boxes], dtype=float).reshape(-1, 3)
        self._id_index = {rid: i for i, rid in enumerate(self._ids)}
        self._matrix = np.array([self.pos[r] for r in self._ids])
        noise = s.sensing
        self._noisy = noise.active
        if self._noisy:
            if self.rng is None:
                self.rng = np.random.default_rng(0)
            self._bias = {r: self.rng.normal(0.0, noise.position_bias_m, 3) for r in self._ids}
            self._history: deque[np.ndarray] = deque([self._matrix.copy()], maxlen=noise.delay_steps + 1)

    def _sense_nearby(self, robot: str, believed: np.ndarray | None = None) -> np.ndarray | None:
        sensor = self.scenario.proximity_sensor_m
        if sensor <= 0:
            return None
        i = self._id_index[robot]
        if not self._noisy:
            offsets = self._matrix - self._matrix[i]
            within = (offsets * offsets).sum(axis=1) <= sensor * sensor
            within[i] = False
            return self._matrix[within]
        # Ranging measures offsets from the robot, so its own localization error cancels;
        # the scan can be old, noisy, and miss neighbors.
        noise = self.scenario.sensing
        scan = self._history[0]
        offsets = scan - scan[i]
        within = (offsets * offsets).sum(axis=1) <= sensor * sensor
        within[i] = False
        within &= self.rng.random(len(within)) >= noise.dropout
        measured = offsets[within] + self.rng.normal(0.0, noise.neighbor_noise_m, (int(within.sum()), 3))
        return believed + measured

    def _believed_position(self, robot: str) -> np.ndarray:
        noise = self.scenario.sensing
        keep = np.exp(-self.scenario.dt / noise.bias_time_s)
        self._bias[robot] = keep * self._bias[robot] + self.rng.normal(
            0.0, noise.position_bias_m * np.sqrt(1.0 - keep * keep), 3
        )
        jitter = self.rng.normal(0.0, noise.position_jitter_m, 3)
        return self.pos[robot] + self._bias[robot] + jitter

    @property
    def complete(self) -> bool:
        return len(self.done_at) == len(self.scenario.tasks)

    def observe(self, robot: str, t: float, inbox: list[Any]) -> Observation:
        completed = tuple(self._completed[robot])
        if completed:
            self._completed[robot] = []
        position = self._believed_position(robot) if self._noisy else self.pos[robot].copy()
        return Observation(
            t=t,
            robot_id=robot,
            pos=position,
            vel=self.vel[robot].copy(),
            holding=self._held_by.get(robot),
            completed=completed,
            inbox=tuple(inbox),
            nearby=self._sense_nearby(robot, position),
        )

    def apply(self, t: float, dt: float, actions: dict[str, Action]) -> None:
        self._integrate(dt, actions)
        self._work(t, dt, actions)
        self._releases(actions)
        self._fire_disturbances()
        self._check_collisions()

    def _integrate(self, dt: float, actions: dict[str, Action]) -> None:
        for rid in sorted(actions):
            spec = self._specs[rid]
            command = np.asarray(actions[rid].cmd_vel, dtype=float)
            speed = np.linalg.norm(command)
            if speed > spec.max_speed:
                command = command * spec.max_speed / speed
            delta = command - self.vel[rid]
            step = np.linalg.norm(delta)
            limit = spec.max_accel * dt
            if step > limit:
                delta = delta * limit / step
            self.vel[rid] = self.vel[rid] + delta
            self.pos[rid] = self.pos[rid] + self.vel[rid] * dt

    def _near(self, rid: str, point) -> bool:
        distance = np.linalg.norm(self.pos[rid] - np.asarray(point, dtype=float))
        return bool(distance <= self.scenario.work_radius)

    def _component_in_position(self, component: str) -> bool:
        holder = self.holder[component]
        if holder is None:
            return False
        offset = self.pos[holder] - np.asarray(self.scenario.site_of(component), dtype=float)
        return bool(np.linalg.norm(offset) <= self.scenario.position_tolerance)

    def _work(self, t: float, dt: float, actions: dict[str, Action]) -> None:
        workers: dict[str, list[str]] = {}
        for rid in sorted(actions):
            task_id = actions[rid].work_task
            if task_id is None or task_id in self.done_at:
                continue
            task = self.scenario.task(task_id)
            if task.capability not in self._specs[rid].capabilities:
                continue
            if any(dep not in self.done_at for dep in task.depends_on):
                continue
            workers.setdefault(task_id, []).append(rid)

        for task_id, rids in workers.items():
            task = self.scenario.task(task_id)
            if task.destination is not None:
                self._work_carry(task, rids, t, dt)
                continue
            active = [r for r in rids if self._near(r, task.location)]
            if not active:
                continue
            if task.joint and not self._component_in_position(task.component):
                self.safety.unsafe_contact_s += dt * len(active)
                continue
            self.safety.duplicate_work_s += dt * (len(active) - 1)
            self.progress[task_id] += dt
            if self.progress[task_id] >= task.duration_s - 1e-9:
                self._finish(task_id, active, t + dt)

    def _work_carry(self, task: TaskSpec, rids: list[str], t: float, dt: float) -> None:
        holder = self.holder[task.component]
        if holder is None:
            active = [
                r for r in rids if r not in self._held_by and self._near(r, task.location)
            ]
            if active:
                self.progress[task.id] += dt
                if self.progress[task.id] >= task.duration_s - 1e-9:
                    self.holder[task.component] = active[0]
                    self._held_by[active[0]] = task.component
        elif holder in rids and self._near(holder, task.destination):
            self._finish(task.id, [holder], t + dt)

    def _finish(self, task_id: str, rids: list[str], t: float) -> None:
        self.done_at[task_id] = round(t, 6)
        for rid in rids:
            self._completed[rid].append(task_id)

    def _releases(self, actions: dict[str, Action]) -> None:
        for rid in sorted(actions):
            component = self._held_by.get(rid)
            if not actions[rid].release or component is None:
                continue
            if self.scenario.component(component).release_after in self.done_at:
                self.holder[component] = None
                del self._held_by[rid]
            else:
                self.safety.premature_releases += 1

    def _fire_disturbances(self) -> None:
        for index, event in enumerate(self.scenario.disturbances):
            if index in self._fired:
                continue
            task = self.scenario.task(event.task_id)
            if self.progress[event.task_id] < event.at_progress * task.duration_s:
                continue
            robot = event.robot or self.holder.get(task.component)
            if robot is None:
                continue
            self.vel[robot] = self.vel[robot] + np.array(event.delta_v)
            self._fired.add(index)

    def _check_collisions(self) -> None:
        matrix = np.array([self.pos[r] for r in self._ids])
        self._matrix = matrix
        if self._noisy:
            self._history.append(matrix.copy())
        first, second = self._upper
        if first.size:
            offsets = matrix[first] - matrix[second]
            gaps = np.sqrt((offsets * offsets).sum(axis=1))
            gaps -= self._radii[first] + self._radii[second]
            self.safety.min_separation_m = min(self.safety.min_separation_m, float(gaps.min()))
            touching = gaps < 0
            self.safety.robot_collisions += int((touching & ~self._touching_robots).sum())
            self._touching_robots = touching

        if self._box_lo.size:
            outside = np.maximum(
                np.maximum(self._box_lo[None] - matrix[:, None], matrix[:, None] - self._box_hi[None]),
                0.0,
            )
            distance = np.sqrt((outside * outside).sum(axis=2))
            touching = (distance < self._radii[:, None]).any(axis=1)
            self.safety.structure_collisions += int((touching & ~self._touching_structure).sum())
            self._touching_structure = touching
