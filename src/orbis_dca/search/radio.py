"""Asymmetric broadcast radio with hidden dead zones, terrain occlusion, and low bandwidth."""

from __future__ import annotations

import heapq
from collections import deque
from dataclasses import dataclass

import numpy as np

from .mission import CC_RANGE_M, Brief, Truth

HEADER_BYTES = 24
POSITION_BYTES = 8
SCAN_BYTES = 2
SIGHT_BYTES = 14
REPORT_BYTES = 40
CLAIM_BYTES = 10
INTENT_BYTES = 8
UGV_PLAN_BYTES = 8


@dataclass(frozen=True)
class SightRecord:
    obj: int
    sensor: int
    node: int
    stamp: float
    x: float
    y: float


@dataclass(frozen=True)
class ReportRecord:
    obj: int
    eo_node: int
    ir_node: int
    stamp: float
    x: float
    y: float


@dataclass(frozen=True)
class ClaimRecord:
    key: int
    owner: int
    bid: float
    stamp: float


def _bit_bytes(bits: int) -> int:
    return (bits.bit_length() + 7) // 8


@dataclass(frozen=True, eq=False)
class Packet:
    sender: int
    seq: int
    stamp: float
    pos: tuple[float, float]
    route_s: float = float("inf")  # sender's estimated delay to the command center
    free_docks: int = 0
    acks: int = 0
    scans: tuple[tuple[int, int], ...] = ()
    sights: tuple[SightRecord, ...] = ()
    reports: tuple[ReportRecord, ...] = ()
    claims: tuple[ClaimRecord, ...] = ()
    have_reports: int = 0  # compact knowledge summaries, sent only by adaptive radios
    have_sights: int = 0
    intent: tuple[float, float] | None = None
    ugv_plan: tuple[int, float, float] | None = None  # trail, arc, goal arc
    extra_bytes: int = 0  # protocol-specific payload, such as CBBA bids
    extra: tuple = ()
    wired: bool = False  # sent over a dock connector, so it uses no radio bandwidth

    @property
    def size_bytes(self) -> int:
        return (
            HEADER_BYTES
            + POSITION_BYTES
            + _bit_bytes(self.acks)
            + _bit_bytes(self.have_reports)
            + _bit_bytes(self.have_sights)
            + SCAN_BYTES * len(self.scans)
            + SIGHT_BYTES * len(self.sights)
            + REPORT_BYTES * len(self.reports)
            + CLAIM_BYTES * len(self.claims)
            + (INTENT_BYTES if self.intent is not None else 0)
            + (UGV_PLAN_BYTES if self.ugv_plan is not None else 0)
            + self.extra_bytes
        )


@dataclass
class RadioStats:
    packets_tx: int = 0
    bytes_tx: int = 0
    receptions: int = 0
    lost_range: int = 0
    lost_zone: int = 0
    lost_channel: int = 0
    queue_drops: int = 0

    def to_dict(self) -> dict[str, int]:
        return dict(self.__dict__)


def _crosses(origin: np.ndarray, points: np.ndarray, ridges: np.ndarray) -> np.ndarray:
    """True for each origin-to-point segment that crosses any terrain ridge."""
    if ridges.size == 0 or points.size == 0:
        return np.zeros(len(points), dtype=bool)
    r0, r1 = ridges[:, :2], ridges[:, 2:]
    delta = points - origin
    edge = r1 - r0
    denom = delta[:, 0, None] * edge[:, 1] - delta[:, 1, None] * edge[:, 0]
    gap = r0 - origin
    with np.errstate(divide="ignore", invalid="ignore"):
        along = (gap[:, 0] * edge[:, 1] - gap[:, 1] * edge[:, 0]) / denom
        across = (gap[:, 0] * delta[:, 1, None] - gap[:, 1] * delta[:, 0, None]) / denom
    hit = (denom != 0) & (along >= 0) & (along <= 1) & (across >= 0) & (across <= 1)
    return hit.any(axis=1)


class SearchRadio:
    """Node index n is the command center."""

    QUEUE_LIMIT = 6

    def __init__(self, brief: Brief, truth: Truth, rng: np.random.Generator) -> None:
        self.profile = truth.radio
        self.zones = truth.zones
        self.ridges = brief.ridges
        self.rng = rng
        self.stats = RadioStats()
        self.count = brief.count + 1
        self.tx_range = np.array(
            [n.tx_range_m for n in brief.nodes] + [CC_RANGE_M], dtype=float
        ) * self.profile.range_scale
        self._queues: list[deque[Packet]] = [deque() for _ in range(self.count)]
        self._credit = np.zeros(self.count)
        self._in_flight: list[tuple[float, int, int, Packet]] = []
        self._order = 0

    def submit(self, src: int, packet: Packet) -> None:
        queue = self._queues[src]
        if len(queue) >= self.QUEUE_LIMIT:
            queue.popleft()
            self.stats.queue_drops += 1
        queue.append(packet)

    def _dead(self, positions: np.ndarray) -> np.ndarray:
        if self.zones.size == 0:
            return np.zeros(len(positions), dtype=bool)
        offset = positions[:, None, :] - self.zones[None, :, :2]
        return ((offset * offset).sum(axis=2) <= self.zones[:, 2] ** 2).any(axis=1)

    def step(
        self, t: float, dt: float, positions: np.ndarray, alive: np.ndarray
    ) -> list[list[Packet]]:
        """Send what bandwidth allows, then return packets arriving at time t."""
        dead = None
        rate = self.profile.rate_bytes_s
        for src in range(self.count):
            queue = self._queues[src]
            if not alive[src]:
                queue.clear()
                continue
            head = queue[0].size_bytes if queue else 0
            self._credit[src] = min(self._credit[src] + rate * dt, max(rate * 4.0, head))
            while queue and self._credit[src] >= queue[0].size_bytes:
                packet = queue.popleft()
                size = packet.size_bytes
                self._credit[src] -= size
                self.stats.packets_tx += 1
                self.stats.bytes_tx += size
                if dead is None:
                    dead = self._dead(positions)
                self._broadcast(src, packet, size / rate, t, positions, alive, dead)

        inbox: list[list[Packet]] = [[] for _ in range(self.count)]
        while self._in_flight and self._in_flight[0][0] <= t + 1e-9:
            _, _, dst, packet = heapq.heappop(self._in_flight)
            if alive[dst]:
                inbox[dst].append(packet)
                self.stats.receptions += 1
        return inbox

    def _broadcast(
        self,
        src: int,
        packet: Packet,
        serialization: float,
        t: float,
        positions: np.ndarray,
        alive: np.ndarray,
        dead: np.ndarray,
    ) -> None:
        others = np.flatnonzero(alive)
        others = others[others != src]
        if others.size == 0:
            return
        offset = positions[others] - positions[src]
        distance = np.hypot(offset[:, 0], offset[:, 1])
        in_range = distance <= self.tx_range[src]
        self.stats.lost_range += int((~in_range).sum())
        others = others[in_range]
        if others.size == 0:
            return
        blocked_zone = dead[src] | dead[others]
        self.stats.lost_zone += int(blocked_zone.sum())
        others = others[~blocked_zone]
        if others.size == 0:
            return
        occluded = _crosses(positions[src], positions[others], self.ridges)
        loss = self.profile.base_loss + self.profile.occluded_loss * occluded
        draws = self.rng.random((others.size, 2))
        delivered = draws[:, 0] >= loss
        self.stats.lost_channel += int((~delivered).sum())
        delay = self.profile.latency_s + serialization
        for dst, jitter in zip(others[delivered].tolist(), draws[delivered, 1].tolist()):
            self._order += 1
            arrive = t + delay + jitter * self.profile.jitter_s
            heapq.heappush(self._in_flight, (arrive, self._order, dst, packet))
