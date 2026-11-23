"""ORBIS-DCA: joint selection of physical action and communication.

At each decision point a robot scores candidate physical actions together with the
best message it could send after taking them. Message value depends on where the
action would put the robot, because that sets who can hear it. Physical value can
therefore include the information an action would let the robot deliver.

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
    coupling: float = 0.05  # weight of communication value in physical choice
    horizon_s: float = 2.0
    commit_bonus: float = 1.4
    relay_gain: float = 0.5
    heartbeat_s: float = 3.0
    heartbeat_value: float = 0.15
    retransmit_s: float = 1.0
    fact_value_cap: float = 3.0
    claim_value: float = 0.4
    state_refresh_s: float = 2.0
    state_value: float = 0.1
    collision_value: float = 0.5
    hold_beacon_value: float = 3.0
    partner_radius_m: float = 6.0
    link_alpha: float = 0.15
    unknown_link: float = 0.2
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
        self._is_manipulator = np.array(
            ["manipulate" in r.capabilities for r in scenario.robots]
        )
        self._move_target: np.ndarray | None = None
        self._bits_value_cache: dict[int, float] = {}

    # Local link and knowledge estimates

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

    def _fact_values(self, neighbors: np.ndarray, t: float) -> np.ndarray:
        repeat = min(1.0, (t - self._last_send) / self.config.retransmit_s)
        values = np.zeros(neighbors.size)
        for k, i in enumerate(neighbors.tolist()):
            missing = self.done_bits & ~self._peer_bits[i]
            if missing:
                value = self._bits_value(missing)
                values[k] = value * repeat if not (missing & ~self._sent_bits) else value
        return values

    def _claim_message_value(self, t: float) -> float:
        claim = self._own_claim()
        if claim is None:
            return 0.0
        if self._sent_claim is None or self._sent_claim[0] != claim[0]:
            return self.config.claim_value
        if t - self._sent_claim[1] >= self.claim_ttl * 0.4:
            return self.config.claim_value
        return 0.0

    def _state_values(
        self, neighbors: np.ndarray, position: np.ndarray, obs: Observation
    ) -> np.ndarray:
        cfg = self.config
        staleness = min((obs.t - self._last_state_send) / cfg.state_refresh_s, 1.0)
        offsets = self._peer_pos[neighbors] - position
        distance = np.sqrt((offsets * offsets).sum(axis=1))
        values = staleness * cfg.state_value + cfg.collision_value * np.clip(
            1.0 - distance / (2.0 * self.avoid_radius), 0.0, 1.0
        )
        if self._holding_in_place(obs):
            partners = self._is_manipulator[neighbors] & (distance <= cfg.partner_radius_m)
            values = values + cfg.hold_beacon_value * partners
        return values

    # Joint action-communication scoring

    def _message_bytes(self, include_state: bool) -> int:
        size = HEADER_BYTES + (len(self.index.ids) + 7) // 8
        if self._own_claim() is not None:
            size += CLAIM_ENTRY_BYTES
        if include_state:
            size += KINEMATICS_BYTES + FLAGS_BYTES
        return size

    def _best_message(self, position: np.ndarray, obs: Observation) -> tuple[float, str | None]:
        """Utility of the best transmission from a predicted position."""
        cfg = self.config
        heartbeat = (
            min((obs.t - self._last_send) / cfg.heartbeat_s, 2.0) * cfg.heartbeat_value
            if np.isfinite(self._last_send)
            else 2.0 * cfg.heartbeat_value
        )
        known = np.isfinite(self._peer_stamp)
        unknown = max(int((~known).sum()) - 1, 0)
        discovery = unknown * cfg.unknown_link * max(heartbeat, cfg.heartbeat_value)

        compact = 0.0
        full = discovery
        neighbors = self._neighbors(position)
        if neighbors.size:
            delivery = self._delivery(neighbors, position)
            info = self._fact_values(neighbors, obs.t) + self._claim_message_value(obs.t) + heartbeat
            compact = float((delivery * info).sum())
            state = self._state_values(neighbors, position, obs)
            full += compact + float((delivery * state).sum())

        compact -= cfg.comm_cost_per_byte * self._message_bytes(False)
        full -= cfg.comm_cost_per_byte * self._message_bytes(True)
        if max(compact, full) <= 0.0:
            return 0.0, None
        return (full, "full") if full >= compact else (compact, "compact")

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

    def _repositioning_options(self, obs: Observation, has_task: bool):
        cfg = self.config
        options: list[tuple[float, np.ndarray]] = []
        known = np.flatnonzero(np.isfinite(self._peer_stamp))
        if known.size:
            offsets = self._peer_pos[known] - obs.pos
            distance = np.sqrt((offsets * offsets).sum(axis=1))
            weak = (distance > 0.8 * self.range_m) | (self._link[known] < 0.25)
            candidates = known[weak]
            gaps = distance[weak]
            if candidates.size > cfg.max_neighbors:
                keep = np.argpartition(gaps, cfg.max_neighbors - 1)[: cfg.max_neighbors]
                candidates, gaps = candidates[keep], gaps[keep]

            best_value, best_target = 0.0, None
            for i, gap in zip(candidates.tolist(), gaps.tolist()):
                missing = self.done_bits & ~self._peer_bits[i]
                if not missing or gap < 1e-6:
                    continue
                travel = max(gap - 0.6 * self.range_m, 0.0)
                value = cfg.relay_gain * self._bits_value(missing) / (
                    1.0 + travel / self.robot.max_speed
                )
                if value > best_value:
                    peer = self._peer_pos[i]
                    best_value = value
                    best_target = peer + (obs.pos - peer) / gap * (0.6 * self.range_m)
            if best_target is not None:
                options.append((best_value, best_target))

        if not has_task:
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

        if cfg.enable_repositioning:
            for value, target in self._repositioning_options(obs, bool(ranked)):
                score = value + self._coupled_value(obs, target)
                if score > best_score:
                    best_score, best_task, best_target = score, None, target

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
