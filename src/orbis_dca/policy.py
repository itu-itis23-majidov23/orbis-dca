"""Shared coordination machinery and the conventional auction baseline.

Every policy sees only an Observation and acts through an Action. Subclasses decide
which task to pursue and what to transmit; the belief store, motion control, and
contact safety gate are common so comparisons isolate the coordination strategy.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import ceil

import numpy as np

from .geometry import path_clear, plan_path
from .scenario import RobotSpec, Scenario, TaskSpec
from .world import Action, Observation

HEADER_BYTES = 24
KINEMATICS_BYTES = 24  # six 32-bit floats
FLAGS_BYTES = 2
DONE_ENTRY_BYTES = 2
CLAIM_ENTRY_BYTES = 16


@dataclass(frozen=True)
class Claim:
    owner: str
    bid: float
    stamp: float


@dataclass(frozen=True)
class StateMessage:
    """Full-state broadcast used by the fixed-rate auction baseline."""

    sender: str
    stamp: float
    pos: tuple[float, float, float]
    vel: tuple[float, float, float]
    holding: str | None
    in_position: bool
    done: tuple[str, ...]
    claims: tuple[tuple[str, Claim], ...]

    @property
    def size_bytes(self) -> int:
        return (
            HEADER_BYTES
            + KINEMATICS_BYTES
            + FLAGS_BYTES
            + DONE_ENTRY_BYTES * len(self.done)
            + CLAIM_ENTRY_BYTES * len(self.claims)
        )


@dataclass(frozen=True)
class DeltaMessage:
    """Compact message: completion bitmap, optional kinematics, optional own claim."""

    sender: str
    seq: int
    stamp: float
    done_bits: int
    task_count: int
    pos: tuple[float, float, float] | None = None
    vel: tuple[float, float, float] | None = None
    holding: str | None = None
    in_position: bool = False
    claim: tuple[str, Claim] | None = None
    hops: int = -1  # distance to the coordinator; -1 means never relay

    @property
    def size_bytes(self) -> int:
        size = HEADER_BYTES + ceil(self.task_count / 8)
        if self.pos is not None:
            size += KINEMATICS_BYTES + FLAGS_BYTES
        if self.claim is not None:
            size += CLAIM_ENTRY_BYTES
        return size


class CoordinationPolicy:
    def __init__(
        self,
        robot: RobotSpec,
        scenario: Scenario,
        *,
        safety_gate: bool = True,
        claim_ttl_s: float = 5.0,
        gate_max_age_s: float = 1.0,
        avoid_radius_m: float = 1.4,
        decision_period_s: float = 0.0,
    ) -> None:
        self.robot = robot
        self.scenario = scenario
        self.index = scenario.index
        self.safety_gate = safety_gate
        self.claim_ttl = claim_ttl_s
        self.gate_max_age = gate_max_age_s
        self.avoid_radius = avoid_radius_m
        self.decision_period = decision_period_s
        self.clearance = robot.radius + 0.25

        task_count = len(self.index.ids)
        self._capable = np.zeros(task_count, dtype=bool)
        for capability in robot.capabilities:
            mask = self.index.capability_masks.get(capability)
            if mask is not None:
                self._capable |= mask

        self.roster = [r.id for r in scenario.robots]
        self.robot_index = {rid: i for i, rid in enumerate(self.roster)}
        self.self_index = self.robot_index[robot.id]

        self.done: set[str] = set()
        self.done_bits = 0
        self._done_mask = np.zeros(task_count, dtype=bool)
        self._ready_mask = self.index.ready(self._done_mask)
        self.claims: dict[str, Claim] = {}
        self.peers: dict[str, object] = {}
        self._peer_pos = np.full((len(self.roster), 3), np.nan)
        self._peer_stamp = np.full(len(self.roster), -np.inf)
        self._holder_msg: dict[str, object] = {}

        self._next_decision = 0.0
        self._current_task: str | None = None
        self._active: TaskSpec | None = None
        self._path: list[np.ndarray] = []
        self._goal_key: tuple[float, ...] | None = None

    def act(self, obs: Observation) -> Action:
        self._ingest(obs)
        due = obs.t + 1e-9 >= self._next_decision
        if due:
            self._next_decision = obs.t + self.decision_period

        release = False
        if obs.holding:
            target, work, release = self._decide_carrying(obs)
        else:
            if due:
                self._plan_task(obs)
            target, work = self._execute_task(obs)
        cmd_vel = self._steer(obs, target, due)
        return Action(cmd_vel, work, release, self._communicate(obs, due))

    # Subclass hooks

    def _communicate(self, obs: Observation, due: bool) -> tuple:
        raise NotImplementedError

    def _receive(self, msg, t: float) -> None:
        raise NotImplementedError

    def _plan_task(self, obs: Observation) -> None:
        ranked = self._ranked_tasks(obs, limit=1)
        self._adopt(ranked[0][0] if ranked else None, ranked[0][1] if ranked else 0.0, obs.t)

    # Belief maintenance

    def _ingest(self, obs: Observation) -> None:
        self._mark_done(obs.completed)
        for msg in obs.inbox:
            self._receive(msg, obs.t)

    def _mark_done(self, task_ids) -> None:
        new = [task_id for task_id in task_ids if task_id not in self.done]
        if not new:
            return
        for task_id in new:
            i = self.index.position[task_id]
            self.done.add(task_id)
            self.done_bits |= 1 << i
            self._done_mask[i] = True
            self.claims.pop(task_id, None)
        self._ready_mask = self.index.ready(self._done_mask)

    def _mark_bits(self, bits: int) -> None:
        new = bits & ~self.done_bits
        if not new:
            return
        task_ids = []
        while new:
            low = new & -new
            task_ids.append(self.index.ids[low.bit_length() - 1])
            new ^= low
        self._mark_done(task_ids)

    def _note_peer(self, msg) -> None:
        i = self.robot_index[msg.sender]
        if msg.pos is None or msg.stamp <= self._peer_stamp[i]:
            return
        previous = self.peers.get(msg.sender)
        if previous is not None and previous.holding and previous.holding != msg.holding:
            if self._holder_msg.get(previous.holding) is previous:
                del self._holder_msg[previous.holding]
        self.peers[msg.sender] = msg
        self._peer_pos[i] = msg.pos
        self._peer_stamp[i] = msg.stamp
        if msg.holding:
            self._holder_msg[msg.holding] = msg

    def _expired(self, claim: Claim, t: float) -> bool:
        return t - claim.stamp > self.claim_ttl

    def _merge_claim(self, task_id: str, claim: Claim, t: float) -> None:
        if task_id in self.done or claim.owner == self.robot.id:
            return
        current = self.claims.get(task_id)
        if current is None:
            self.claims[task_id] = claim
        elif claim.owner == current.owner:
            if claim.stamp > current.stamp:
                self.claims[task_id] = claim
        elif self._expired(current, t) or (
            not self._expired(claim, t)
            and (claim.bid, claim.owner) < (current.bid, current.owner)
        ):
            self.claims[task_id] = claim

    def _set_claim(self, task_id: str, bid: float, t: float) -> None:
        self.claims[task_id] = Claim(self.robot.id, bid, t)

    # Decision making

    def _ranked_tasks(
        self, obs: Observation, limit: int | None = None
    ) -> list[tuple[TaskSpec, float]]:
        """Ready tasks this robot can do and has not been outbid on, cheapest first."""
        candidates = np.flatnonzero(self._ready_mask & self._capable)
        if candidates.size == 0:
            return []
        offsets = self.index.locations[candidates] - obs.pos
        bids = np.sqrt((offsets * offsets).sum(axis=1))
        ranked: list[tuple[TaskSpec, float]] = []
        for j in np.lexsort((self.index.id_rank[candidates], bids)).tolist():
            task = self.scenario.tasks[int(candidates[j])]
            bid = float(bids[j])
            claim = self.claims.get(task.id)
            if (
                claim is not None
                and claim.owner != self.robot.id
                and not self._expired(claim, obs.t)
                and (claim.bid, claim.owner) < (bid, self.robot.id)
            ):
                continue
            ranked.append((task, bid))
            if limit is not None and len(ranked) >= limit:
                break
        return ranked

    def _adopt(self, task: TaskSpec | None, bid: float, t: float) -> None:
        new_id = task.id if task else None
        if self._current_task and self._current_task != new_id:
            claim = self.claims.get(self._current_task)
            if claim is not None and claim.owner == self.robot.id:
                del self.claims[self._current_task]
        self._current_task = new_id
        self._active = task
        if task is not None:
            self._set_claim(task.id, bid, t)

    def _execute_task(self, obs: Observation) -> tuple[np.ndarray | None, str | None]:
        if self._active is not None and self._active.id in self.done:
            self._plan_task(obs)
        task = self._active
        if task is None:
            return None, None

        target = self.index.locations[self.index.position[task.id]]
        at_target = np.linalg.norm(obs.pos - target) <= self.scenario.work_radius * 0.85
        if not at_target:
            return target, None
        if task.joint and self.safety_gate and not self._partner_ready(task.component, obs.t):
            return target, None
        return target, task.id

    def _decide_carrying(self, obs: Observation):
        component = self.scenario.component(obs.holding)
        carry = self.scenario.task(component.carry_task)
        destination = np.array(carry.destination, dtype=float)
        if component.release_after in self.done:
            return obs.pos.copy(), None, True
        if carry.id in self.done:
            return destination, None, False
        self._set_claim(carry.id, -1.0, obs.t)
        return destination, carry.id, False

    def _partner_ready(self, component: str, t: float) -> bool:
        """Safety gate: contact needs fresh confirmation the component is in place."""
        msg = self._holder_msg.get(component)
        return msg is not None and msg.in_position and t - msg.stamp <= self.gate_max_age

    def _in_position(self, obs: Observation) -> bool:
        if not obs.holding:
            return False
        site = np.array(self.scenario.site_of(obs.holding), dtype=float)
        return bool(np.linalg.norm(obs.pos - site) <= self.scenario.position_tolerance)

    # Motion

    def _steer(self, obs: Observation, target: np.ndarray | None, due: bool) -> np.ndarray:
        desired = np.zeros(3) if target is None else self._follow(obs, target, due)
        if obs.nearby is not None:
            return self._safety_filter(obs, desired, idle=target is None)
        return desired + self._avoidance(obs)

    def _safety_filter(self, obs: Observation, desired: np.ndarray, idle: bool) -> np.ndarray:
        """Limit closing speed so both robots can stop, using onboard sensing only."""
        if obs.nearby.size == 0:
            return desired
        away = obs.pos - obs.nearby
        distance = np.sqrt((away * away).sum(axis=1))
        valid = distance > 1e-6
        if not valid.any():
            return desired
        order = np.argsort(distance[valid])
        units = (away[valid] / distance[valid][:, None])[order]
        gaps = distance[valid][order]

        keep_out = 2.0 * self.robot.radius + 0.3
        command = desired.copy()
        for side_step in (True, False):
            for unit, gap in zip(units, gaps):
                toward = -unit
                closing = float(command @ toward)
                limit = float(np.sqrt(self.robot.max_accel * max(gap - keep_out, 0.0)))
                if closing <= limit:
                    continue
                command -= (closing - limit) * toward
                if side_step:
                    side = np.array([toward[1], -toward[0], 0.0])
                    norm = float(np.linalg.norm(side))
                    side = side / norm if norm > 1e-6 else np.array([1.0, 0.0, 0.0])
                    command += side * 0.3 * min(closing - limit, 1.0)

        yield_radius = 2.0 if idle else keep_out
        for unit, gap in zip(units, gaps):
            if gap < yield_radius:
                command += unit * 0.5 * (1.0 - gap / yield_radius)
        for unit, gap in zip(units, gaps):  # yielding must not close on a third robot
            toward = -unit
            closing = float(command @ toward)
            limit = float(np.sqrt(self.robot.max_accel * max(gap - keep_out, 0.0)))
            if closing > limit:
                command -= (closing - limit) * toward
        return command

    def _follow(self, obs: Observation, target: np.ndarray, due: bool) -> np.ndarray:
        key = tuple(round(v, 3) for v in target.tolist())
        boxes = self.scenario.boxes
        recheck = due or self.decision_period == 0
        if (
            key != self._goal_key
            or not self._path
            or (recheck and not path_clear(obs.pos, self._path[0], boxes, self.clearance))
        ):
            self._path = plan_path(obs.pos, np.array(target), boxes, self.clearance)
            self._goal_key = key

        while len(self._path) > 1 and np.linalg.norm(self._path[0] - obs.pos) < 0.4:
            self._path.pop(0)

        waypoint = self._path[0]
        offset = waypoint - obs.pos
        distance = float(np.linalg.norm(offset))
        if distance < 1e-6:
            return np.zeros(3)
        braking = np.sqrt(2.0 * self.robot.max_accel * distance)
        if len(self._path) == 1:
            speed = min(self.robot.max_speed, 0.8 * braking, 1.2 * distance)
        else:
            speed = min(self.robot.max_speed, braking + 0.25)
        return offset / distance * speed

    def _avoidance(self, obs: Observation) -> np.ndarray:
        fresh = (obs.t - self._peer_stamp) <= 3.0
        if not fresh.any():
            return np.zeros(3)
        away = obs.pos - self._peer_pos[fresh]
        distance = np.sqrt((away * away).sum(axis=1))
        close = (distance > 1e-6) & (distance < self.avoid_radius)
        if not close.any():
            return np.zeros(3)
        d = distance[close][:, None]
        return (away[close] / d * 0.6 * (1.0 - d / self.avoid_radius)).sum(axis=0)


class AuctionPolicy(CoordinationPolicy):
    """Conventional baseline: fixed-rate full-state broadcast with a greedy auction."""

    def __init__(
        self, robot: RobotSpec, scenario: Scenario, *, broadcast_hz: float = 4.0, **kwargs
    ) -> None:
        super().__init__(robot, scenario, **kwargs)
        self.broadcast_period = 1.0 / broadcast_hz
        self._next_broadcast = 0.0

    def _receive(self, msg: StateMessage, t: float) -> None:
        self._note_peer(msg)
        self._mark_done(msg.done)
        for task_id, claim in msg.claims:
            self._merge_claim(task_id, claim, t)

    def _communicate(self, obs: Observation, due: bool) -> tuple[StateMessage, ...]:
        if obs.t + 1e-9 < self._next_broadcast:
            return ()
        self._next_broadcast = obs.t + self.broadcast_period
        claims = tuple(
            (task_id, claim)
            for task_id, claim in sorted(self.claims.items())
            if not self._expired(claim, obs.t)
        )
        message = StateMessage(
            sender=self.robot.id,
            stamp=obs.t,
            pos=tuple(float(v) for v in obs.pos),
            vel=tuple(float(v) for v in obs.vel),
            holding=obs.holding,
            in_position=self._in_position(obs),
            done=tuple(sorted(self.done)),
            claims=claims,
        )
        return (message,)


class DeltaCoordination(CoordinationPolicy):
    """Shared receive and send logic for policies that use compact delta messages."""

    def __init__(self, robot: RobotSpec, scenario: Scenario, **kwargs) -> None:
        super().__init__(robot, scenario, **kwargs)
        self._seq = 0
        self._last_send = -np.inf
        self._last_state_send = -np.inf
        self._sent_bits = 0
        self._sent_claim: tuple[str, float] | None = None

    def _receive(self, msg: DeltaMessage, t: float) -> None:
        self._mark_bits(msg.done_bits)
        self._note_peer(msg)
        if msg.claim is not None:
            self._merge_claim(msg.claim[0], msg.claim[1], t)

    def _own_claim(self) -> tuple[str, Claim] | None:
        if self._current_task is None:
            return None
        claim = self.claims.get(self._current_task)
        if claim is None or claim.owner != self.robot.id:
            return None
        return (self._current_task, claim)

    def _build_message(
        self, obs: Observation, *, include_state: bool, hops: int = -1
    ) -> DeltaMessage:
        claim = self._own_claim()
        message = DeltaMessage(
            sender=self.robot.id,
            seq=self._seq,
            stamp=obs.t,
            done_bits=self.done_bits,
            task_count=len(self.index.ids),
            pos=tuple(float(v) for v in obs.pos) if include_state else None,
            vel=tuple(float(v) for v in obs.vel) if include_state else None,
            holding=obs.holding if include_state else None,
            in_position=self._in_position(obs) if include_state else False,
            claim=claim,
            hops=hops,
        )
        self._seq += 1
        self._last_send = obs.t
        self._sent_bits = self.done_bits
        self._sent_claim = (claim[0], claim[1].stamp) if claim else None
        if include_state:
            self._last_state_send = obs.t
        return message

    def _holding_in_place(self, obs: Observation) -> bool:
        """True while this robot must keep confirming a held component's position."""
        if not obs.holding:
            return False
        component = self.scenario.component(obs.holding)
        return component.carry_task in self.done and component.release_after not in self.done
