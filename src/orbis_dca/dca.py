"""ORBIS-DCA: joint selection of physical action and communication.

At each decision point a robot scores candidate physical actions together with the
best message it could send after taking them. Message value depends on where the
action would put the robot, because that sets who can hear it. An idle robot can
therefore choose to move purely to deliver information a teammate needs.

Reasoning is bounded: a robot evaluates at most `top_k` tasks and `max_neighbors`
peers regardless of team size. No branch of this policy tests for a specific failure.
Robots know only the nominal radio range, and estimate link quality from sequence gaps.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .policy import (
    CLAIM_ENTRY_BYTES,
    FLAGS_BYTES,
    HEADER_BYTES,
    KINEMATICS_BYTES,
    DeltaCoordination,
    DeltaMessage,
)
from .scenario import RobotSpec, Scenario, TaskSpec
from .world import Observation


@dataclass(frozen=True)
class DCAConfig:
    top_k: int = 6
    max_neighbors: int = 16
    comm_cost_per_byte: float = 0.004
    audience_discount: float = 0.2  # value of each recipient after the most valuable one
    coupling: float = 0.05  # weight of communication value in physical choice
    horizon_s: float = 2.0
    commit_bonus: float = 1.4
    relay_gain: float = 0.15
    stuck_after_s: float = 4.0  # ready and unclaimed this long implies an information gap
    plan_period_s: float = 0.5
    heartbeat_s: float = 3.0
    min_reach: float = 0.5
    retransmit_s: float = 1.5
    fact_value_cap: float = 3.0
    incidental_fact_weight: float = 0.25  # facts the recipient can only pass along
    claim_value: float = 0.4
    claim_refresh_fraction: float = 0.6
    state_refresh_s: float = 2.0
    state_value: float = 0.1
    hold_beacon_value: float = 3.0
    partner_radius_m: float = 6.0
    link_alpha: float = 0.15
    isolation_s: float = 6.0
    enable_repositioning: bool = True


class DCAPolicy(DeltaCoordination):
    def __init__(
        self,
        robot: RobotSpec,
        scenario: Scenario,
        *,
        config: DCAConfig = DCAConfig(),
        **kwargs,
    ) -> None:
        kwargs.setdefault("decision_period_s", 0.25)
        super().__init__(robot, scenario, **kwargs)
        self.config = config
        self.range_m = scenario.comms.range_m  # the only network parameter a robot knows
        count = len(self.roster)
        self._peer_bits = [0] * count
        self._link = np.full(count, 0.6)
        self._last_peer_seq = np.full(count, -1, dtype=np.int64)
        self._heard_at = np.full(count, -np.inf)
        self._useful = [self.index.useful_bits(r.capabilities) for r in scenario.robots]
        self._is_manipulator = np.array(
            ["manipulate" in r.capabilities for r in scenario.robots]
        )
        self._can_do = {
            capability: np.array([capability in r.capabilities for r in scenario.robots])
            for capability in self.index.capability_masks
        }
        self._joint_tasks: dict[str, tuple[str, ...]] = {}
        for task in scenario.tasks:
            if task.joint:
                self._joint_tasks.setdefault(task.component, ())
                self._joint_tasks[task.component] += (task.id,)
        self._move_target: np.ndarray | None = None
        self._bits_value_cache: dict[int, float] = {}
        self._ready_since = np.where(self._ready_mask, 0.0, np.nan)
        self._now = 0.0
        self._next_plan = 0.0

    # Local link and knowledge estimates

    def _ingest(self, obs: Observation) -> None:
        self._now = obs.t
        super()._ingest(obs)

    def _mark_done(self, task_ids) -> None:
        before = len(self.done)
        super()._mark_done(task_ids)
        if len(self.done) != before:
            newly_ready = self._ready_mask & np.isnan(self._ready_since)
            self._ready_since[newly_ready] = self._now

    def _receive(self, msg: DeltaMessage, t: float) -> None:
        i = self.robot_index[msg.sender]
        if msg.seq > self._last_peer_seq[i]:
            alpha = self.config.link_alpha
            missed = min(int(msg.seq - self._last_peer_seq[i] - 1), 20)
            self._link[i] = self._link[i] * (1.0 - alpha) ** (missed + 1) + alpha
            self._last_peer_seq[i] = msg.seq
        self._heard_at[i] = t
        self._peer_bits[i] |= msg.done_bits
        super()._receive(msg, t)

    def _neighbors(self, position: np.ndarray) -> np.ndarray:
        known = np.flatnonzero(np.isfinite(self._peer_stamp))
        limit = self.config.max_neighbors
        if known.size <= limit:
            return known
        offsets = self._peer_pos[known] - position
        distance = (offsets * offsets).sum(axis=1)
        return known[np.argpartition(distance, limit - 1)[:limit]]

    def _delivery(self, neighbors: np.ndarray, position: np.ndarray) -> np.ndarray:
        offsets = self._peer_pos[neighbors] - position
        distance = np.sqrt((offsets * offsets).sum(axis=1))
        edge = np.clip((self.range_m - distance) / (0.15 * self.range_m), 0.0, 1.0)
        return self._link[neighbors] * edge

    def _bits_value(self, bits: int) -> float:
        cached = self._bits_value_cache.get(bits)
        if cached is not None:
            return cached
        total = 0.0
        remaining = bits
        while remaining:
            low = remaining & -remaining
            total += float(self.index.urgency[low.bit_length() - 1])
            remaining ^= low
        value = min(total, self.config.fact_value_cap)
        self._bits_value_cache[bits] = value
        return value

    def _peer_fact_value(self, peer: int) -> float:
        missing = self.done_bits & ~self._peer_bits[peer]
        if not missing:
            return 0.0
        useful = missing & self._useful[peer]
        incidental = missing & ~self._useful[peer]
        value = self._bits_value(useful) if useful else 0.0
        if incidental:
            value += self.config.incidental_fact_weight * self._bits_value(incidental)
        return value

    def _fact_values(self, neighbors: np.ndarray, t: float) -> np.ndarray:
        may_repeat = t - self._last_send >= self.config.retransmit_s
        values = np.zeros(neighbors.size)
        for k, i in enumerate(neighbors.tolist()):
            missing = self.done_bits & ~self._peer_bits[i]
            if missing and (may_repeat or (missing & ~self._sent_bits)):
                values[k] = self._peer_fact_value(i)
        return values

    def _claim_values(self, neighbors: np.ndarray, t: float) -> np.ndarray:
        claim = self._own_claim()
        if claim is None:
            return np.zeros(neighbors.size)
        changed = self._sent_claim is None or self._sent_claim[0] != claim[0]
        aged = (
            self._sent_claim is not None
            and t - self._sent_claim[1] >= self.claim_ttl * self.config.claim_refresh_fraction
        )
        if not (changed or aged):
            return np.zeros(neighbors.size)
        capability = self.scenario.task(claim[0]).capability
        return self.config.claim_value * self._can_do[capability][neighbors]

    def _state_values(
        self, neighbors: np.ndarray, position: np.ndarray, obs: Observation
    ) -> np.ndarray:
        cfg = self.config
        since_state = obs.t - self._last_state_send
        values = np.full(
            neighbors.size, min(since_state / cfg.state_refresh_s, 1.0) * cfg.state_value
        )
        if not self._holding_in_place(obs):
            return values

        partner = self._contact_partner(obs)
        if partner is not None:
            values = values + cfg.hold_beacon_value * (neighbors == partner)
        else:
            offsets = self._peer_pos[neighbors] - position
            distance = np.sqrt((offsets * offsets).sum(axis=1))
            nearby = self._is_manipulator[neighbors] & (distance <= cfg.partner_radius_m)
            values = values + 0.5 * cfg.hold_beacon_value * min(since_state, 1.0) * nearby
        return values

    def _contact_partner(self, obs: Observation) -> int | None:
        for task_id in self._joint_tasks.get(obs.holding, ()):
            if task_id in self.done:
                continue
            claim = self.claims.get(task_id)
            if claim is not None and not self._expired(claim, obs.t):
                return self.robot_index[claim.owner]
            return None
        return None

    # Joint action-communication scoring

    def _message_bytes(self, include_state: bool) -> int:
        size = HEADER_BYTES + (len(self.index.ids) + 7) // 8
        if self._own_claim() is not None:
            size += CLAIM_ENTRY_BYTES
        if include_state:
            size += KINEMATICS_BYTES + FLAGS_BYTES
        return size

    def _aggregate(self, values: np.ndarray) -> float:
        """Broadcast value: the best recipient counts fully, others at a discount."""
        if values.size == 0:
            return 0.0
        best = float(values.max())
        return best + self.config.audience_discount * (float(values.sum()) - best)

    def _best_message(self, position: np.ndarray, obs: Observation) -> tuple[float, str | None]:
        """Utility of the best transmission from a predicted position."""
        cfg = self.config
        pressure = (
            min((obs.t - self._last_send) / cfg.heartbeat_s, 3.0)
            if np.isfinite(self._last_send)
            else 3.0
        )
        neighbors = self._neighbors(position)
        reach = cfg.min_reach  # keeps an isolated robot discoverable, at a slower rate
        compact = 0.0
        extra_state = 0.0
        if neighbors.size:
            delivery = self._delivery(neighbors, position)
            reach = max(reach, float(delivery.max()))
            info = self._fact_values(neighbors, obs.t) + self._claim_values(neighbors, obs.t)
            compact = self._aggregate(delivery * info)
            state = self._state_values(neighbors, position, obs)
            extra_state = self._aggregate(delivery * state)

        full_cost = cfg.comm_cost_per_byte * self._message_bytes(True)
        heartbeat = pressure * full_cost * reach  # justifies a send about once per period
        compact_utility = compact - cfg.comm_cost_per_byte * self._message_bytes(False)
        full_utility = compact + extra_state + heartbeat - full_cost
        if max(compact_utility, full_utility) <= 0.0:
            return 0.0, None
        if full_utility >= compact_utility:
            return full_utility, "full"
        return compact_utility, "compact"

    def _predicted(self, obs: Observation, target: np.ndarray) -> np.ndarray:
        offset = target - obs.pos
        distance = float(np.linalg.norm(offset))
        if distance < 1e-6:
            return obs.pos
        travel = min(distance, self.robot.max_speed * self.config.horizon_s)
        return obs.pos + offset / distance * travel

    def _coupled_value(self, obs: Observation, target: np.ndarray) -> float:
        if not self.config.enable_repositioning:
            return 0.0
        return self.config.coupling * self._best_message(self._predicted(obs, target), obs)[0]

    def _repositioning_options(self, obs: Observation) -> list[tuple[float, np.ndarray]]:
        """Moves an idle robot could make to carry information or rejoin the team.

        A carry move targets work that has sat ready and unclaimed, which is direct
        evidence the robots able to do it have not received the enabling information.
        """
        cfg = self.config
        options: list[tuple[float, np.ndarray]] = []
        known = np.isfinite(self._peer_stamp)
        stuck = np.flatnonzero(
            self._ready_mask
            & ~self._capable
            & (obs.t - np.nan_to_num(self._ready_since, nan=np.inf) >= cfg.stuck_after_s)
        )
        if stuck.size and known.any():
            by_urgency = stuck[np.argsort(-self.index.urgency[stuck], kind="stable")]
            best_value, best_target = 0.0, None
            for i in by_urgency[: cfg.top_k].tolist():
                task = self.scenario.tasks[i]
                claim = self.claims.get(task.id)
                if claim is not None and not self._expired(claim, obs.t):
                    continue
                able = np.flatnonzero(known & self._can_do[task.capability])
                if able.size == 0:
                    continue
                offsets = self._peer_pos[able] - obs.pos
                distance = np.sqrt((offsets * offsets).sum(axis=1))
                nearest = int(np.argmin(distance))
                peer, gap = int(able[nearest]), float(distance[nearest])
                if gap < 1e-6 or (gap <= 0.8 * self.range_m and self._link[peer] >= 0.25):
                    continue  # a message can already reach this robot
                if not self.done_bits & ~self._peer_bits[peer] & self._useful[peer]:
                    continue
                travel = max(gap - 0.6 * self.range_m, 0.0)
                value = cfg.relay_gain * float(self.index.urgency[i]) / (
                    1.0 + travel / self.robot.max_speed
                )
                if value > best_value:
                    position = self._peer_pos[peer]
                    best_value = value
                    best_target = position + (obs.pos - position) / gap * (0.6 * self.range_m)
            if best_target is not None:
                options.append((best_value, best_target))

        last_heard = float(self._heard_at.max())
        silence = obs.t - last_heard if np.isfinite(last_heard) else obs.t
        if silence >= cfg.isolation_s:
            remaining = np.flatnonzero(~self._done_mask)
            if remaining.size:
                offsets = self.index.locations[remaining] - obs.pos
                nearest = remaining[int(np.argmin((offsets * offsets).sum(axis=1)))]
                value = 0.05 + 0.2 * min(silence / 30.0, 1.0)
                options.append((value, self.index.locations[nearest]))
        return options

    def _plan_task(self, obs: Observation) -> None:
        cfg = self.config
        committed = self._move_target is not None or (
            self._active is not None and self._active.id not in self.done
        )
        if committed and obs.t + 1e-9 < self._next_plan:
            return
        self._next_plan = obs.t + cfg.plan_period_s
        ranked = self._ranked_tasks(obs, limit=cfg.top_k)

        best_score = self._coupled_value(obs, obs.pos)  # staying put
        best_task: TaskSpec | None = None
        best_bid = 0.0
        best_target: np.ndarray | None = None

        for task, bid in ranked:
            i = self.index.position[task.id]
            eta = bid / self.robot.max_speed + task.duration_s
            value = float(self.index.urgency[i]) / (1.0 + eta)
            if task.id == self._current_task:
                value *= cfg.commit_bonus
            score = value + self._coupled_value(obs, self.index.locations[i])
            if best_task is None or score > best_score:
                best_score, best_task, best_bid = score, task, bid

        if cfg.enable_repositioning and not ranked:
            for value, target in self._repositioning_options(obs):
                score = value + self._coupled_value(obs, target)
                if score > best_score:
                    best_score, best_target = score, target

        self._adopt(best_task, best_bid, obs.t)
        self._move_target = best_target if best_task is None else None

    def _execute_task(self, obs: Observation) -> tuple[np.ndarray | None, str | None]:
        if self._active is None and self._move_target is not None:
            return self._move_target, None
        return super()._execute_task(obs)

    def _communicate(self, obs: Observation, due: bool) -> tuple[DeltaMessage, ...]:
        if not due:
            return ()
        _, mode = self._best_message(obs.pos + obs.vel, obs)
        if mode is None:
            return ()
        return (self._build_message(obs, include_state=mode == "full"),)
