"""Procedural multi-bay assembly missions for scaling experiments."""

from __future__ import annotations

from dataclasses import replace
from math import ceil, sqrt

import numpy as np

from .comms import CommsConfig, Outage
from .geometry import Box
from .scenario import ComponentSpec, Disturbance, RobotSpec, Scenario, SensingNoise, TaskSpec

PROFILES: dict[str, CommsConfig] = {
    "nominal": CommsConfig(
        range_m=40.0,
        base_loss=0.01,
        occluded_loss=0.05,
        latency_s=0.05,
        jitter_s=0.02,
        bandwidth_Bps=8000.0,
    ),
    "constrained": CommsConfig(
        range_m=18.0,
        base_loss=0.15,
        occluded_loss=0.30,
        latency_s=0.20,
        jitter_s=0.10,
        bandwidth_Bps=1500.0,
    ),
    "contested": CommsConfig(
        range_m=12.0,
        base_loss=0.30,
        occluded_loss=0.40,
        latency_s=0.40,
        jitter_s=0.30,
        bandwidth_Bps=600.0,
    ),
    # Radio range is shorter than bay spacing, so the team can partition.
    "sparse": CommsConfig(
        range_m=7.0,
        base_loss=0.20,
        occluded_loss=0.30,
        latency_s=0.30,
        jitter_s=0.20,
        bandwidth_Bps=800.0,
    ),
}

ROLES: tuple[tuple[str, tuple[str, ...]], ...] = (
    ("flyer", ("transport", "inspect")),
    ("manipulator", ("manipulate",)),
    ("inspector", ("inspect",)),
)


def _bay_layout(bays: int, spacing: float):
    cols = ceil(sqrt(bays))
    rows = ceil(bays / cols)
    center = ((cols - 1) / 2, (rows - 1) / 2)
    cells = sorted(
        ((c, r) for r in range(rows) for c in range(cols)),
        key=lambda cell: ((cell[0] - center[0]) ** 2 + (cell[1] - center[1]) ** 2, cell[1], cell[0]),
    )[:bays]
    coords = [
        ((c - center[0]) * spacing, (r - center[1]) * spacing) for c, r in cells
    ]

    parents: list[int | None] = [None]
    for k in range(1, bays):
        c, r = cells[k]
        earlier = sorted(
            range(k), key=lambda j: (abs(cells[j][0] - c) + abs(cells[j][1] - r), j)
        )
        parents.append(earlier[0])
    return coords, parents, cols, rows, center


def _structure(cols: int, rows: int, center, spacing: float) -> tuple[Box, ...]:
    half_x = (cols - 1) / 2 * spacing + spacing / 2 + 2.0
    half_y = (rows - 1) / 2 * spacing + spacing / 2 + 2.0
    boxes = [Box((-half_x, -half_y, -0.6), (half_x, half_y, 0.6))]
    for c in range(1, cols, 2):
        x = (c - 0.5 - center[0]) * spacing
        boxes.append(Box((x - 0.15, -half_y, 0.6), (x + 0.15, half_y, 4.0)))
    return tuple(boxes)


def _mission(coords, parents):
    tasks: list[TaskSpec] = []
    components: list[ComponentSpec] = []
    for k, (x, y) in enumerate(coords):
        component = f"component-{k}"
        site = (x, y, 2.0)
        station = (x, y + 1.7, 2.0)
        inspection = (x + 2.2, y, 3.0)
        pickup = (x - 3.0, y - 3.0, 2.0)
        parent = parents[k]
        inspect_deps = () if parent is None else (f"secure_{parent}",)
        tasks += [
            TaskSpec(f"inspect_{k}", "inspect", inspection, 3.0, depends_on=inspect_deps),
            TaskSpec(
                f"transport_{k}", "transport", pickup, 1.5, destination=site, component=component
            ),
            TaskSpec(
                f"align_{k}",
                "manipulate",
                station,
                3.0,
                depends_on=(f"inspect_{k}", f"transport_{k}"),
                joint=True,
                component=component,
            ),
            TaskSpec(
                f"secure_{k}",
                "manipulate",
                station,
                3.0,
                depends_on=(f"align_{k}",),
                joint=True,
                component=component,
            ),
            TaskSpec(
                f"verify_{k}", "inspect", inspection, 2.0, depends_on=(f"secure_{k}",)
            ),
        ]
        components.append(ComponentSpec(component, f"transport_{k}", f"secure_{k}"))
    return tuple(tasks), tuple(components)


def _robots(n_robots: int, coords, rng: np.random.Generator) -> tuple[RobotSpec, ...]:
    offsets = ((-2.0, 2.0), (2.0, 2.0), (0.0, -2.0))
    anchors = []
    level = 0
    while len(anchors) < n_robots:
        for x, y in coords:
            for dx, dy in offsets:
                anchors.append((x + dx, y + dy, 5.0 + 1.5 * level))
        level += 1
    anchors = anchors[:n_robots]
    order = rng.permutation(n_robots)

    robots = []
    for i in range(n_robots):
        role, capabilities = ROLES[i % len(ROLES)]
        start = tuple(float(v) for v in anchors[int(order[i])])
        robots.append(RobotSpec(f"{role}-{i}", capabilities, start))  # type: ignore[arg-type]
    return tuple(robots)


def _rolling_outages(
    robots: tuple[RobotSpec, ...], max_time_s: float, rng: np.random.Generator
) -> tuple[Outage, ...]:
    ids = [r.id for r in robots]
    affected = max(1, len(ids) // 4)
    outages = []
    for start in np.arange(20.0, max_time_s, 30.0):
        chosen = rng.choice(len(ids), size=affected, replace=False)
        outages.append(
            Outage(float(start), float(start) + 10.0, tuple(ids[int(i)] for i in sorted(chosen)))
        )
    return tuple(outages)


def scaled_scenario(
    n_robots: int,
    profile: str = "constrained",
    layout_seed: int = 0,
    spacing: float = 9.0,
    max_time_s: float = 900.0,
    sensing: SensingNoise = SensingNoise(),
) -> Scenario:
    """Build a team of n robots assembling n//3 bays, outward from the center bay."""
    if n_robots < 3:
        raise ValueError("a scaled mission needs at least 3 robots")
    if profile not in PROFILES:
        raise ValueError(f"unknown profile {profile!r}; choose from {sorted(PROFILES)}")

    rng = np.random.default_rng(layout_seed)
    bays = n_robots // 3
    coords, parents, cols, rows, center = _bay_layout(bays, spacing)
    tasks, components = _mission(coords, parents)
    robots = _robots(n_robots, coords, rng)

    comms = PROFILES[profile]
    if profile == "contested":
        comms = replace(comms, outages=_rolling_outages(robots, max_time_s, rng))

    disturbances: tuple[Disturbance, ...] = ()
    if profile != "nominal":
        disturbances = tuple(
            Disturbance(f"align_{k}", 0.5, None, (0.7, 0.0, 0.0)) for k in range(0, bays, 3)
        )

    return Scenario(
        name=f"scaled-{n_robots}-{profile}",
        robots=robots,
        tasks=tasks,
        boxes=_structure(cols, rows, center, spacing),
        comms=comms,
        components=components,
        disturbances=disturbances,
        dt=0.2,
        max_time_s=max_time_s,
        proximity_sensor_m=4.0,
        sensing=sensing,
    )
