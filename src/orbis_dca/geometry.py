"""Axis-aligned obstacle geometry and visibility-graph path planning."""

from __future__ import annotations

import heapq
from dataclasses import dataclass
from itertools import product

import numpy as np

Vec3 = tuple[float, float, float]


@dataclass(frozen=True)
class Box:
    lo: Vec3
    hi: Vec3

    def inflated(self, margin: float) -> "Box":
        return Box(
            tuple(v - margin for v in self.lo),  # type: ignore[arg-type]
            tuple(v + margin for v in self.hi),  # type: ignore[arg-type]
        )

    def contains(self, p: np.ndarray) -> bool:
        return all(self.lo[i] <= p[i] <= self.hi[i] for i in range(3))

    def distance(self, p: np.ndarray) -> float:
        lo, hi = np.array(self.lo), np.array(self.hi)
        return float(np.linalg.norm(np.maximum(np.maximum(lo - p, p - hi), 0.0)))

    def corners(self) -> list[np.ndarray]:
        return [
            np.array(c, dtype=float)
            for c in product(*((self.lo[i], self.hi[i]) for i in range(3)))
        ]


def segment_hits_box(a: np.ndarray, b: np.ndarray, box: Box) -> bool:
    """Slab test for segment a-b against an axis-aligned box."""
    d = b - a
    t0, t1 = 0.0, 1.0
    for i in range(3):
        if abs(d[i]) < 1e-12:
            if a[i] < box.lo[i] or a[i] > box.hi[i]:
                return False
            continue
        ta = (box.lo[i] - a[i]) / d[i]
        tb = (box.hi[i] - a[i]) / d[i]
        if ta > tb:
            ta, tb = tb, ta
        t0, t1 = max(t0, ta), min(t1, tb)
        if t0 > t1:
            return False
    return True


def line_of_sight(a: np.ndarray, b: np.ndarray, boxes: tuple[Box, ...]) -> bool:
    return not any(segment_hits_box(a, b, box) for box in boxes)


def path_clear(
    a: np.ndarray,
    b: np.ndarray,
    boxes: tuple[Box, ...],
    clearance: float,
    body: float | None = None,
) -> bool:
    """True if a-b keeps clearance, ignoring boxes an endpoint is already inside.

    With body set, an endpoint inside the clearance margin relaxes the check to the
    robot's body size instead of dropping the box, so a robot near a wall cannot plan
    straight through it.
    """
    for box in boxes:
        grown = box.inflated(clearance)
        if grown.contains(a) or grown.contains(b):
            if body is None:
                continue
            solid = box.inflated(body)
            if solid.contains(a) or solid.contains(b):
                continue
            if segment_hits_box(a, b, solid):
                return False
            continue
        if segment_hits_box(a, b, grown):
            return False
    return True


def los_blocked(
    origin: np.ndarray, points: np.ndarray, lo: np.ndarray, hi: np.ndarray
) -> np.ndarray:
    """Vectorized slab test: is each origin-to-point segment blocked by any box?"""
    if lo.size == 0:
        return np.zeros(len(points), dtype=bool)
    delta = points - origin
    flat = np.abs(delta) < 1e-12
    with np.errstate(divide="ignore", invalid="ignore"):
        t_lo = (lo[None, :, :] - origin) / delta[:, None, :]
        t_hi = (hi[None, :, :] - origin) / delta[:, None, :]
    t_near, t_far = np.minimum(t_lo, t_hi), np.maximum(t_lo, t_hi)
    inside = (origin >= lo) & (origin <= hi)
    flat_axes = flat[:, None, :]
    t_near = np.where(flat_axes, np.where(inside, -np.inf, np.inf), t_near)
    t_far = np.where(flat_axes, np.where(inside, np.inf, -np.inf), t_far)
    enter = np.maximum(t_near.max(axis=2), 0.0)
    leave = np.minimum(t_far.min(axis=2), 1.0)
    return (enter <= leave).any(axis=1)


def plan_path(
    start: np.ndarray,
    goal: np.ndarray,
    boxes: tuple[Box, ...],
    clearance: float,
    body: float | None = None,
) -> list[np.ndarray]:
    """Shortest path over inflated box corners. Returns waypoints ending at goal."""
    if path_clear(start, goal, boxes, clearance, body):
        return [goal.copy()]

    # Search nearby obstacles first so planning cost does not grow with the structure.
    low, high = np.minimum(start, goal) - 6.0, np.maximum(start, goal) + 6.0
    nearby = tuple(
        box
        for box in boxes
        if all(box.lo[i] <= high[i] and box.hi[i] >= low[i] for i in range(3))
    )
    path = _search(start, goal, nearby, boxes, clearance, body)
    if path is None and len(nearby) < len(boxes):
        path = _search(start, goal, boxes, boxes, clearance, body)
    return path if path is not None else [goal.copy()]


def _search(
    start: np.ndarray,
    goal: np.ndarray,
    corner_boxes: tuple[Box, ...],
    boxes: tuple[Box, ...],
    clearance: float,
    body: float | None = None,
) -> list[np.ndarray] | None:
    inner = [box.inflated(clearance) for box in boxes]
    nodes = [start, goal]
    for box in corner_boxes:
        for corner in box.inflated(clearance + 0.1).corners():
            if not any(b.contains(corner) for b in inner):
                nodes.append(corner)

    best = {0: 0.0}
    parent: dict[int, int] = {}
    frontier: list[tuple[float, int]] = [(0.0, 0)]
    visited: set[int] = set()
    while frontier:
        cost, i = heapq.heappop(frontier)
        if i in visited:
            continue
        visited.add(i)
        if i == 1:
            break
        for j in range(len(nodes)):
            if j in visited or not path_clear(nodes[i], nodes[j], boxes, clearance, body):
                continue
            next_cost = cost + float(np.linalg.norm(nodes[j] - nodes[i]))
            if next_cost < best.get(j, np.inf):
                best[j] = next_cost
                parent[j] = i
                heapq.heappush(frontier, (next_cost, j))

    if 1 not in parent:
        return None
    path = []
    node = 1
    while node != 0:
        path.append(nodes[node].copy())
        node = parent[node]
    path.reverse()
    return path
