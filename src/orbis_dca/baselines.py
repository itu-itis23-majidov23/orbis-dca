"""Competing coordination baselines for the Phase 2 comparison."""

from __future__ import annotations

from dataclasses import dataclass, replace
from math import ceil

import numpy as np

from .policy import HEADER_BYTES, DeltaCoordination, DeltaMessage
from .scenario import RobotSpec, Scenario
from .world import Observation

BEACON_PERIOD_S = 0.25
UNKNOWN_HOPS = 999


class EventGossipPolicy(DeltaCoordination):
    """Conventional decentralized: event-triggered deltas, communication-blind motion."""

    def __init__(
        self,
        robot: RobotSpec,
        scenario: Scenario,
        *,
        heartbeat_s: float = 2.0,
        min_interval_s: float = 0.25,
        **kwargs,
    ) -> None:
        kwargs.setdefault("decision_period_s", 0.5)
        super().__init__(robot, scenario, **kwargs)
        self.heartbeat_s = heartbeat_s
        self.min_interval_s = min_interval_s

    def _communicate(self, obs: Observation, due: bool) -> tuple[DeltaMessage, ...]:
        elapsed = obs.t - self._last_send
        if elapsed + 1e-9 < self.min_interval_s:
            return ()
        claim = self._own_claim()
        claim_key = (claim[0], claim[1].stamp) if claim else None
        claim_changed = (claim_key[0] if claim_key else None) != (
            self._sent_claim[0] if self._sent_claim else None
        )
        if (
            self.done_bits != self._sent_bits
            or claim_changed
            or self._holding_in_place(obs)
            or elapsed + 1e-9 >= self.heartbeat_s
        ):
            return (self._build_message(obs, include_state=True),)
        return ()


@dataclass(frozen=True)
class AssignmentMessage:
    sender: str
    seq: int
    stamp: float
    done_bits: int
    task_count: int
    assignments: tuple[tuple[str, str], ...]
    hops: int

    @property
    def size_bytes(self) -> int:
        return HEADER_BYTES + ceil(self.task_count / 8) + 4 * len(self.assignments)


class CentralizedPolicy(DeltaCoordination):
    """One robot assigns all tasks. Reports route to it; assignments flood outward."""

    def __init__(
        self,
        robot: RobotSpec,
        scenario: Scenario,
        *,
        assign_period_s: float = 1.0,
        report_period_s: float = 3.0,
        **kwargs,
    ) -> None:
        kwargs.setdefault("decision_period_s", 0.5)
        super().__init__(robot, scenario, **kwargs)
        self.is_coordinator = robot.id == scenario.robots[0].id
        self.assign_period = assign_period_s
        self.report_period = report_period_s
        self.hops = 0 if self.is_coordinator else UNKNOWN_HOPS
        self._assignments: dict[str, str] = {}
        self._assignment_seq = -1
        self._next_assign = 0.0
        self._last_broadcast_assignment: dict[str, str] | None = None
        self._last_assignment_send = -np.inf
        self._seen: set[tuple[str, str, int]] = set()
        self._relay: list = []
        self._last_beacon = -np.inf
        self._capabilities = {r.id: set(r.capabilities) for r in scenario.robots}

    def _receive(self, msg, t: float) -> None:
        kind = "assign" if isinstance(msg, AssignmentMessage) else "report"
        if kind == "report" and msg.hops < 0:  # one-hop beacon
            super()._receive(msg, t)
            return
        key = (kind, msg.sender, msg.seq)
        if key in self._seen:
            if kind == "assign":
                self.hops = min(self.hops, msg.hops + 1)
            return
        self._seen.add(key)

        if kind == "assign":
            self._mark_bits(msg.done_bits)
            self.hops = min(self.hops, msg.hops + 1)
            if msg.seq > self._assignment_seq:
                self._assignment_seq = msg.seq
                self._assignments = dict(msg.assignments)
            if not self.is_coordinator:
                self._relay.append(replace(msg, hops=self.hops))
            return

        super()._receive(msg, t)
        if not self.is_coordinator and self.hops < msg.hops:
            self._relay.append(replace(msg, hops=self.hops))

    def _plan_task(self, obs: Observation) -> None:
        task_id = self._assignments.get(self.robot.id)
        if task_id is None or task_id in self.done:
            self._adopt(None, 0.0, obs.t)
            return
        i = self.index.position[task_id]
        if not self._ready_mask[i] or not self._capable[i]:
            self._adopt(None, 0.0, obs.t)
            return
        bid = float(np.linalg.norm(obs.pos - self.index.locations[i]))
        self._adopt(self.scenario.tasks[i], bid, obs.t)

    def _compute_assignments(self, obs: Observation) -> dict[str, str]:
        positions = self._peer_pos.copy()
        positions[self.self_index] = obs.pos
        busy = {rid for rid, msg in self.peers.items() if msg.holding}
        held = {msg.holding for msg in self.peers.values() if msg.holding}
        if obs.holding:
            busy.add(self.robot.id)
            held.add(obs.holding)

        ready = self._ready_mask
        assignments: dict[str, str] = {}
        for rid, task_id in self._assignments.items():
            if rid not in busy and ready[self.index.position[task_id]]:
                assignments[rid] = task_id
        taken = set(assignments.values())
        free = [
            i
            for i, rid in enumerate(self.roster)
            if rid not in busy and rid not in assignments and not np.isnan(positions[i, 0])
        ]

        order = sorted(
            np.flatnonzero(ready).tolist(),
            key=lambda i: (-self.index.urgency[i], self.index.ids[i]),
        )
        for i in order:
            task = self.scenario.tasks[i]
            if task.id in taken or (task.destination is not None and task.component in held):
                continue
            capable = [
                j for j in free if task.capability in self._capabilities[self.roster[j]]
            ]
            if not capable:
                continue
            distance = np.linalg.norm(positions[capable] - self.index.locations[i], axis=1)
            chosen = capable[int(np.argmin(distance))]
            assignments[self.roster[chosen]] = task.id
            taken.add(task.id)
            free.remove(chosen)
        return assignments

    def _communicate(self, obs: Observation, due: bool) -> tuple:
        outgoing: list = self._relay
        self._relay = []

        if self.is_coordinator and obs.t + 1e-9 >= self._next_assign:
            self._next_assign = obs.t + self.assign_period
            self._assignments = self._compute_assignments(obs)
            changed = self._assignments != self._last_broadcast_assignment
            if changed or obs.t - self._last_assignment_send >= 3.0:
                self._assignment_seq += 1
                outgoing.append(
                    AssignmentMessage(
                        sender=self.robot.id,
                        seq=self._assignment_seq,
                        stamp=obs.t,
                        done_bits=self.done_bits,
                        task_count=len(self.index.ids),
                        assignments=tuple(sorted(self._assignments.items())),
                        hops=0,
                    )
                )
                self._last_broadcast_assignment = dict(self._assignments)
                self._last_assignment_send = obs.t

        if self._holding_in_place(obs) and obs.t - self._last_beacon + 1e-9 >= BEACON_PERIOD_S:
            self._last_beacon = obs.t
            outgoing.append(self._build_message(obs, include_state=True, hops=-1))
        elif not self.is_coordinator and (
            self.done_bits != self._sent_bits
            or obs.t - self._last_send + 1e-9 >= self.report_period
        ):
            outgoing.append(
                self._build_message(obs, include_state=True, hops=self.hops)
            )
        return tuple(outgoing)
