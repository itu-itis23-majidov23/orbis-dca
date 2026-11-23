"""Simulated broadcast radio: bandwidth, delay, loss, occlusion, range, outages."""

from __future__ import annotations

import heapq
from collections import deque
from dataclasses import asdict, dataclass
from typing import Any

import numpy as np

from .geometry import Box, los_blocked


@dataclass(frozen=True)
class Outage:
    start_s: float
    end_s: float
    robots: tuple[str, ...] = ()  # empty means every robot

    def affects(self, robot: str, t: float) -> bool:
        return self.start_s <= t < self.end_s and (not self.robots or robot in self.robots)


@dataclass(frozen=True)
class CommsConfig:
    range_m: float
    base_loss: float
    occluded_loss: float  # additional loss probability without line of sight
    latency_s: float
    jitter_s: float
    bandwidth_Bps: float  # per-sender bytes per second
    queue_limit: int = 8
    outages: tuple[Outage, ...] = ()


@dataclass
class CommsStats:
    packets_tx: int = 0
    bytes_tx: int = 0
    receptions: int = 0
    lost_range: int = 0
    lost_outage: int = 0
    lost_channel: int = 0
    queue_drops: int = 0

    @property
    def delivery_ratio(self) -> float:
        attempts = self.receptions + self.lost_range + self.lost_outage + self.lost_channel
        return self.receptions / attempts if attempts else 0.0

    def to_dict(self) -> dict[str, float]:
        return {**asdict(self), "delivery_ratio": self.delivery_ratio}


class Network:
    """Per-sender FIFO with token-bucket bandwidth and independent receiver loss."""

    def __init__(
        self,
        config: CommsConfig,
        robots: list[str],
        boxes: tuple[Box, ...],
        rng: np.random.Generator,
    ) -> None:
        self.config = config
        self.robots = sorted(robots)
        self.boxes = boxes
        self.rng = rng
        self.stats = CommsStats()
        self._index = {r: i for i, r in enumerate(self.robots)}
        count = len(self.robots)
        self._others = [np.delete(np.arange(count), i) for i in range(count)]
        self._lo = np.array([b.lo for b in boxes], dtype=float).reshape(-1, 3)
        self._hi = np.array([b.hi for b in boxes], dtype=float).reshape(-1, 3)
        self._outage_members = [
            np.array([not o.robots or r in o.robots for r in self.robots])
            for o in config.outages
        ]
        self._queues: list[deque[tuple[int, Any]]] = [deque() for _ in self.robots]
        self._credit = [0.0] * count
        self._in_flight: list[tuple[float, int, int, Any]] = []
        self._seq = 0

    def submit(self, src: str, payload: Any, size_bytes: int) -> None:
        queue = self._queues[self._index[src]]
        if len(queue) >= self.config.queue_limit:
            queue.popleft()  # newest state is worth more than oldest
            self.stats.queue_drops += 1
        queue.append((size_bytes, payload))

    def step(
        self, t: float, dt: float, positions: dict[str, np.ndarray]
    ) -> dict[str, list[Any]]:
        matrix = np.array([positions[r] for r in self.robots])
        down = self._down_mask(t)
        for i in range(len(self.robots)):
            self._transmit(i, t, dt, matrix, down)

        inbox: dict[str, list[Any]] = {r: [] for r in self.robots}
        while self._in_flight and self._in_flight[0][0] <= t + 1e-9:
            _, _, dst, payload = heapq.heappop(self._in_flight)
            inbox[self.robots[dst]].append(payload)
            self.stats.receptions += 1
        return inbox

    def _down_mask(self, t: float) -> np.ndarray:
        down = np.zeros(len(self.robots), dtype=bool)
        for outage, members in zip(self.config.outages, self._outage_members):
            if outage.start_s <= t < outage.end_s:
                down |= members
        return down

    def _transmit(
        self, src: int, t: float, dt: float, positions: np.ndarray, down: np.ndarray
    ) -> None:
        queue = self._queues[src]
        bandwidth = self.config.bandwidth_Bps
        head_size = queue[0][0] if queue else 0
        self._credit[src] = min(self._credit[src] + bandwidth * dt, max(bandwidth, head_size))

        while queue and self._credit[src] >= queue[0][0]:
            size, payload = queue.popleft()
            self._credit[src] -= size
            self.stats.packets_tx += 1
            self.stats.bytes_tx += size
            self._broadcast(src, payload, t, size / bandwidth, positions, down)

    def _broadcast(
        self,
        src: int,
        payload: Any,
        t: float,
        serialization: float,
        positions: np.ndarray,
        down: np.ndarray,
    ) -> None:
        cfg = self.config
        others = self._others[src]
        if others.size == 0:
            return
        # Draw for every receiver so the random stream does not depend on link state.
        draws = self.rng.random((others.size, 2))

        link_down = down[src] | down[others]
        offsets = positions[others] - positions[src]
        distance = np.sqrt((offsets * offsets).sum(axis=1))
        out_of_range = ~link_down & (distance > cfg.range_m)
        reachable = ~link_down & ~out_of_range

        loss = np.full(others.size, cfg.base_loss)
        if reachable.any():
            blocked = los_blocked(positions[src], positions[others[reachable]], self._lo, self._hi)
            loss[reachable] = np.minimum(1.0, cfg.base_loss + cfg.occluded_loss * blocked)
        lost = reachable & (draws[:, 0] < loss)
        delivered = reachable & ~lost

        self.stats.lost_outage += int(link_down.sum())
        self.stats.lost_range += int(out_of_range.sum())
        self.stats.lost_channel += int(lost.sum())

        for dst, jitter in zip(others[delivered].tolist(), draws[delivered, 1].tolist()):
            deliver_at = t + cfg.latency_s + serialization + jitter * cfg.jitter_s
            self._seq += 1
            heapq.heappush(self._in_flight, (deliver_at, self._seq, dst, payload))
