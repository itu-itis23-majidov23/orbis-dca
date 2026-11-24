"""Consensus-Based Bundle Algorithm baseline (Choi, Brunet, and How, IEEE T-RO 2009).

Each UAV greedily builds a short bundle of search and confirmation tasks, then resolves
conflicts with neighbors using the published update, reset, and leave rules. Motion is
communication-blind and uses the same fixed UGV relay staging as the scripted baseline.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .mission import UAV_SPEED, Brief, NodeSpec
from .policy import INF, Option, SearchConfig, SearchPolicy
from .radio import CLAIM_BYTES, HEADER_BYTES, POSITION_BYTES, REPORT_BYTES, SCAN_BYTES, SIGHT_BYTES, Packet, ReportRecord
from .world import NodeObs

ENTRY_BYTES = 12  # task, winner, bid, and winner timestamp
STAMP_BYTES = 6
NONE = -1
UPDATE, RESET, LEAVE = 0, 1, 2


@dataclass(frozen=True)
class BidEntry:
    task: int
    winner: int
    bid: float


def resolve(
    me: int,
    sender: int,
    z_k: int,
    y_k: float,
    z_i: int,
    y_i: float,
    s_k: dict[int, float],
    s_i: dict[int, float],
) -> int:
    """CBBA receiver action table for one task (Table 1 of the paper)."""

    def newer(agent: int) -> bool:
        return s_k.get(agent, -INF) > s_i.get(agent, -INF)

    def beats() -> bool:
        return (y_k, -z_k) > (y_i, -z_i)

    if z_k == sender:
        if z_i == me:
            return UPDATE if beats() else LEAVE
        if z_i == sender or z_i == NONE:
            return UPDATE
        return UPDATE if newer(z_i) or beats() else LEAVE
    if z_k == me:
        if z_i == me or z_i == NONE:
            return LEAVE
        if z_i == sender:
            return RESET
        return RESET if newer(z_i) else LEAVE
    if z_k != NONE:
        if z_i == me:
            return UPDATE if newer(z_k) and beats() else LEAVE
        if z_i == sender:
            return UPDATE if newer(z_k) else RESET
        if z_i == z_k:
            return UPDATE if newer(z_k) else LEAVE
        if z_i == NONE:
            return UPDATE if newer(z_k) else LEAVE
        if newer(z_k) and newer(z_i):
            return UPDATE
        if newer(z_k) and beats():
            return UPDATE
        if newer(z_i) and s_i.get(z_k, -INF) > s_k.get(z_k, -INF):
            return RESET
        return LEAVE
    if z_i == me or z_i == NONE:
        return LEAVE
    if z_i == sender:
        return UPDATE
    return UPDATE if newer(z_i) else LEAVE


class CBBAPolicy(SearchPolicy):
    BUNDLE = 3
    CANDIDATES = 16
    DISCOUNT_S = 900.0

    def __init__(self, spec: NodeSpec, brief: Brief, config: SearchConfig | None = None):
        super().__init__(spec, brief, config or SearchConfig(staging="relay"))
        self.y: dict[int, float] = {}
        self.z: dict[int, int] = {}
        self.s: dict[int, float] = {self.node: 0.0}
        self.bundle: list[int] = []
        self.path: list[int] = []
        self._dirty: set[int] = set()
        self._bid_cursor = 0

    # Task model

    def _target(self, task: int) -> np.ndarray | None:
        if task < len(self.cells):
            return self.cells[task]
        entries = self.sights.get(task - len(self.cells))
        if not entries:
            return None
        records = list(entries.values())
        return np.array([np.mean([r.x for r in records]), np.mean([r.y for r in records])])

    def _reward(self, task: int, mass: np.ndarray, scale: float) -> float:
        if task < len(self.cells):
            return float(mass[task]) * scale
        return self.cfg.person_given_sighting

    def _path_score(self, path: list[int], start: np.ndarray, mass, scale: float) -> float:
        total, clock, here = 0.0, 0.0, start
        for task in path:
            target = self._target(task)
            if target is None:
                continue
            clock += float(np.hypot(*(target - here))) / UAV_SPEED + 25.0
            total += self._reward(task, mass, scale) * np.exp(-clock / self.DISCOUNT_S)
            here = target
        return total

    def _candidates(self, obs: NodeObs) -> list[int]:
        tasks = [o.key for o in self._confirm_options(obs)]
        remaining = self.brief.persons - self._known_persons()
        if remaining > 0 and obs.sensor_ok:
            mass = self._mass()
            offset = self.cells - obs.pos
            eta = np.hypot(offset[:, 0], offset[:, 1]) / UAV_SPEED
            score = mass / (eta + 25.0)
            count = min(self.CANDIDATES, score.size)
            for cell in np.argpartition(-score, count - 1)[:count].tolist():
                if self._feasible(obs, self.cells[cell], 25.0):
                    tasks.append(cell)
        return tasks

    # Phase 1: bundle construction

    def _release_from(self, position: int) -> None:
        for task in self.bundle[position:]:
            if self.z.get(task) == self.node:
                self.y.pop(task, None)
                self.z.pop(task, None)
                self._dirty.add(task)
            if task in self.path:
                self.path.remove(task)
        del self.bundle[position:]

    def _build_bundle(self, obs: NodeObs) -> None:
        self.s[self.node] = obs.t
        for k, task in enumerate(self.bundle):
            if self._task_finished(task):
                self._release_from(k)
                break
        candidates = self._candidates(obs)
        mass = self._mass()
        total = float(mass.sum())
        remaining = max(self.brief.persons - self._known_persons(), 0)
        scale = remaining / total if total > 0 else 0.0

        while len(self.bundle) < self.BUNDLE:
            base = self._path_score(self.path, obs.pos, mass, scale)
            best_gain, best_task, best_slot = 0.0, None, 0
            for task in candidates:
                if task in self.bundle:
                    continue
                gain, slot = -INF, 0
                for k in range(len(self.path) + 1):
                    trial = self.path[:k] + [task] + self.path[k:]
                    value = self._path_score(trial, obs.pos, mass, scale) - base
                    if value > gain:
                        gain, slot = value, k
                held = self.y.get(task, 0.0)
                holder = self.z.get(task, NONE)
                wins = holder == NONE or (gain, -self.node) > (held, -holder)
                if wins and gain > best_gain:
                    best_gain, best_task, best_slot = gain, task, slot
            if best_task is None:
                break
            self.bundle.append(best_task)
            self.path.insert(best_slot, best_task)
            self.y[best_task] = best_gain
            self.z[best_task] = self.node
            self._dirty.add(best_task)

    def _task_finished(self, task: int) -> bool:
        if task < len(self.cells):
            return int(self.scans[task]) >= 1 and self._own_scan[task] > -INF
        obj = task - len(self.cells)
        return obj in self.reports or self._acked(obj) or self._dismissed(obj)

    # Phase 2: consensus

    def _receive(self, packet: Packet, t: float, own_pos: np.ndarray) -> None:
        super()._receive(packet, t, own_pos)
        if packet.sender == self.brief.count or not packet.extra:
            return
        entries, stamps = packet.extra
        sender = packet.sender
        s_k = dict(stamps)
        s_k[sender] = packet.stamp
        for entry in entries:
            task = entry.task
            z_i, y_i = self.z.get(task, NONE), self.y.get(task, 0.0)
            action = resolve(self.node, sender, entry.winner, entry.bid, z_i, y_i, s_k, self.s)
            if action == UPDATE:
                if entry.winner == NONE:
                    self.z.pop(task, None)
                    self.y.pop(task, None)
                else:
                    self.z[task] = entry.winner
                    self.y[task] = entry.bid
                self._dirty.add(task)
            elif action == RESET:
                self.z.pop(task, None)
                self.y.pop(task, None)
                self._dirty.add(task)
            if task in self.bundle and self.z.get(task) != self.node:
                self._release_from(self.bundle.index(task))
        for agent, stamp in s_k.items():
            if stamp > self.s.get(agent, -INF):
                self.s[agent] = stamp
        self.s[sender] = max(self.s.get(sender, -INF), t)

    def _uav_options(self, obs: NodeObs) -> list[Option]:
        self._build_bundle(obs)
        for task in self.path:
            target = self._target(task)
            if target is None or self._task_finished(task):
                continue
            if task < len(self.cells):
                if self._feasible(obs, target, 25.0):
                    return [Option("search", task, target, 0.0, 1.0, 0.0)]
            elif self._feasible(obs, target, self.cfg.confirm_dwell_s):
                return [Option("confirm", task, target, self.cfg.confirm_dwell_s, 1.0, 0.0)]
        return []

    def _fixed_send(self, obs: NodeObs) -> tuple[Packet, ...]:
        if obs.t + 1e-9 < self._next_send:
            return ()
        self._next_send = obs.t + self.cfg.fixed_period_s
        budget = self.cfg.max_packet_bytes - HEADER_BYTES - POSITION_BYTES
        budget -= (self.acks.bit_length() + 7) // 8

        reports, sights = [], []
        for item in [self.reports[o] for o in self._pending()] + self._open_sights():
            size = REPORT_BYTES if isinstance(item, ReportRecord) else SIGHT_BYTES
            if size > budget // 2:
                break
            budget -= size
            (reports if isinstance(item, ReportRecord) else sights).append(item)

        # Changed bids go first; the rest rotate so lost updates are eventually repaired.
        known = sorted(self.z)
        order = sorted(self._dirty)
        if known:
            self._bid_cursor %= len(known)
            order += [t for t in known[self._bid_cursor :] + known[: self._bid_cursor] if t not in self._dirty]
        entries, winners = [], set()
        extra = 0
        for task in order:
            winner = self.z.get(task, NONE)
            cost = ENTRY_BYTES + (STAMP_BYTES if winner != NONE and winner not in winners else 0)
            if cost > budget - extra:
                break
            extra += cost
            entries.append(BidEntry(task, winner, self.y.get(task, 0.0)))
            if winner != NONE:
                winners.add(winner)
            self._dirty.discard(task)
        self._bid_cursor += max(len(entries), 1)
        stamps = tuple((w, self.s.get(w, -INF)) for w in sorted(winners))
        budget -= extra
        scans = self._take_scans(max(budget // SCAN_BYTES, 0))
        payload = (tuple(entries), stamps) if entries else ()
        return (self._packet(obs, scans, sights, reports, (), extra_bytes=extra, extra=payload),)
