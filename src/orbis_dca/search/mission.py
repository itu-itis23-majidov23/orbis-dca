"""Procedural search-and-report missions.

Vehicle, radio, and reporting values follow the hypothetical civilian search scenario in
Appendix 1 of the public DARPA-PS-27-06 solicitation. The terrain is synthetic, and the
search area is closer to the command center than in that scenario so a 30-minute UAV can
reach all of it from the end of the trail.

`Brief` is what robots know before the mission. `Truth` is known only to the world.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

DT_S = 4.0
HORIZON_S = 6 * 3600.0
REPORT_DEADLINE_S = 600.0

UAV_SPEED = 5.0
UGV_SPEED = 3.0 / 3.6
UAV_ENDURANCE_S = 1800.0
RECHARGE_S = 2700.0
UGV_TRAVEL_M = 16000.0
DOCKS_PER_UGV = 4

UAV_RANGE_M = 800.0
UGV_RANGE_M = 3200.0
CC_RANGE_M = 3200.0
RATE_BYTES_S = 125.0  # 1 kbps

CELL_M = 300.0
SENSOR_M = 220.0
DETECT_PER_STEP = 0.5
SEPARATION_M = 10.0  # airborne UAVs closer than this count as a collision

SECTOR_WIDTH_M = 3000.0
AREA_Y = (4800.0, 6800.0)
CRASH_Y = 5700.0
TRAIL_END_Y = 4800.0
FORK_ARC_M = 1500.0  # the two trails of a sector share a stem up to this distance
PERSONS_PER_SECTOR = 10
DECOYS_PER_SECTOR = 5
UGVS_PER_SECTOR = 2
UAVS_PER_SECTOR = 8

MPH = 0.44704
# Direction the air moves: south wind blows north, west wind east, north wind south.
WIND_SCHEDULE = (
    (0.0, (0.0, 3.0 * MPH)),
    (3600.0, (5.0 * MPH, 0.0)),
    (7200.0, (0.0, -7.0 * MPH)),
)
SENSOR_FAULT_S = 20 * 60.0
BATTERY_FAULT_S = 40 * 60.0

EO, IR = 0, 1


@dataclass(frozen=True)
class RadioProfile:
    base_loss: float
    occluded_loss: float
    rate_bytes_s: float
    latency_s: float
    jitter_s: float
    range_scale: float  # true range relative to the nominal range robots are told
    zones_per_sector: int
    zone_radius_m: tuple[float, float]


PROFILES: dict[str, RadioProfile] = {
    "clear": RadioProfile(0.05, 0.25, RATE_BYTES_S, 0.2, 0.2, 1.0, 0, (0.0, 0.0)),
    "dead_zone": RadioProfile(0.10, 0.30, RATE_BYTES_S, 0.3, 0.3, 1.0, 1, (900.0, 1200.0)),
    "multi_zone": RadioProfile(0.10, 0.30, RATE_BYTES_S, 0.3, 0.3, 1.0, 3, (500.0, 800.0)),
    "harsh": RadioProfile(0.25, 0.40, RATE_BYTES_S / 2.0, 0.5, 0.5, 0.8, 3, (600.0, 900.0)),
}


@dataclass(frozen=True)
class NodeSpec:
    index: int
    kind: str  # "uav" or "ugv"
    sensors: tuple[int, ...]
    tx_range_m: float
    speed: float
    sector: int
    carrier: int = -1  # UGV a UAV starts docked on


class Trail:
    """Polyline a UGV follows, addressed by distance from the trailhead."""

    def __init__(self, points) -> None:
        self.points = np.asarray(points, dtype=float)
        steps = np.diff(self.points, axis=0)
        self.cumulative = np.concatenate(([0.0], np.cumsum(np.hypot(steps[:, 0], steps[:, 1]))))
        self.length = float(self.cumulative[-1])

    def at(self, arc) -> np.ndarray:
        x = np.interp(arc, self.cumulative, self.points[:, 0])
        y = np.interp(arc, self.cumulative, self.points[:, 1])
        return np.stack((x, y), axis=-1)


@dataclass(frozen=True, eq=False)
class Brief:
    name: str
    nodes: tuple[NodeSpec, ...]
    cc: np.ndarray
    cell_centers: np.ndarray
    prior: np.ndarray  # expected persons per cell before the mission
    trails: tuple[Trail, ...]
    home_trail: dict[int, int]  # UGV index to trail index
    sector_trails: tuple[tuple[int, int], ...]
    ridges: np.ndarray  # terrain segments, x0 y0 x1 y1
    persons: int
    bounds: tuple[float, float, float, float]

    @property
    def count(self) -> int:
        return len(self.nodes)


@dataclass(frozen=True, eq=False)
class Truth:
    objects: np.ndarray  # positions of persons and decoys, in shuffled id order
    is_person: np.ndarray
    visible: np.ndarray  # object by sensor type
    zones: np.ndarray  # dead zones, x y radius
    blocked_arc: dict[int, float]  # trail index to the arc where it becomes impassable
    sensor_faults: tuple[int, ...]
    battery_faults: tuple[int, ...]
    radio: RadioProfile


def ground_speed(direction: np.ndarray, wind: np.ndarray, airspeed: float) -> float:
    """Ground speed along a unit direction when the vehicle crabs into the wind."""
    along = float(wind @ direction)
    cross = float(wind @ wind) - along * along
    return along + float(np.sqrt(max(airspeed * airspeed - cross, 0.0)))


def wind_at(t: float) -> np.ndarray:
    current = WIND_SCHEDULE[0][1]
    for start, velocity in WIND_SCHEDULE:
        if t >= start:
            current = velocity
    return np.array(current, dtype=float)


def _sector_trails(center: float) -> tuple[Trail, Trail]:
    def side(sign: float) -> Trail:
        return Trail(
            [
                (center, 0.0),
                (center, FORK_ARC_M),
                (center + sign * 700.0, 2600.0),
                (center + sign * 500.0, 3700.0),
                (center + sign * 600.0, TRAIL_END_Y),
            ]
        )

    return side(-1.0), side(1.0)


def _cells(sectors: int) -> np.ndarray:
    half = sectors * SECTOR_WIDTH_M / 2.0
    xs = np.arange(-half + CELL_M / 2.0, half, CELL_M)
    ys = np.arange(AREA_Y[0] + CELL_M / 2.0, AREA_Y[1], CELL_M)
    grid_x, grid_y = np.meshgrid(xs, ys)
    return np.column_stack((grid_x.ravel(), grid_y.ravel()))


def _dead_zones(
    profile: RadioProfile, centers: np.ndarray, rng: np.random.Generator
) -> np.ndarray:
    zones: list[tuple[float, float, float]] = []
    for center in centers:
        for _ in range(profile.zones_per_sector):
            radius = float(rng.uniform(*profile.zone_radius_m))
            for _ in range(50):
                x = float(center + rng.uniform(-1100.0, 1100.0))
                y = float(rng.uniform(1800.0, 6500.0))
                if np.hypot(x, y) > radius + 400.0:  # the command center stays reachable
                    break
            zones.append((x, y, radius))
    return np.array(zones, dtype=float).reshape(-1, 3)


def _ridges(centers: np.ndarray, rng: np.random.Generator) -> np.ndarray:
    segments = []
    for center in centers:
        for _ in range(2):
            x = center + rng.uniform(-1200.0, 1200.0)
            y = rng.uniform(2200.0, 5400.0)
            half = rng.uniform(300.0, 800.0)
            tilt = rng.uniform(-200.0, 200.0)
            segments.append((x - half, y - tilt, x + half, y + tilt))
    return np.array(segments, dtype=float).reshape(-1, 4)


def build_search_mission(team: int, profile: str, seed: int) -> tuple[Brief, Truth]:
    """Build a team of 2 UGVs and 8 UAVs per 10 robots, with one crash site per sector."""
    if team < 10 or team % 10:
        raise ValueError("team size must be a multiple of 10")
    if profile not in PROFILES:
        raise ValueError(f"unknown profile {profile!r}; choose from {sorted(PROFILES)}")

    rng = np.random.default_rng([seed, team, 7919])
    radio = PROFILES[profile]
    sectors = team // 10
    centers = (np.arange(sectors) - (sectors - 1) / 2.0) * SECTOR_WIDTH_M

    trails: list[Trail] = []
    sector_trails: list[tuple[int, int]] = []
    for center in centers:
        west, east = _sector_trails(float(center))
        sector_trails.append((len(trails), len(trails) + 1))
        trails += [west, east]

    nodes: list[NodeSpec] = []
    home_trail: dict[int, int] = {}
    for sector in range(sectors):
        carriers = []
        for k in range(UGVS_PER_SECTOR):
            index = len(nodes)
            nodes.append(NodeSpec(index, "ugv", (EO, IR), UGV_RANGE_M, UGV_SPEED, sector))
            home_trail[index] = sector_trails[sector][k]
            carriers.append(index)
        for k in range(UAVS_PER_SECTOR):
            sensor = EO if k % 2 == 0 else IR
            nodes.append(
                NodeSpec(
                    len(nodes),
                    "uav",
                    (sensor,),
                    UAV_RANGE_M,
                    UAV_SPEED,
                    sector,
                    carriers[k % UGVS_PER_SECTOR],
                )
            )

    cells = _cells(sectors)
    crash = np.column_stack(
        (centers + rng.uniform(-150.0, 150.0, sectors), CRASH_Y + rng.uniform(-150.0, 150.0, sectors))
    )
    guess = crash + rng.normal(0.0, 200.0, crash.shape)  # the reported crash position is imprecise
    offsets = cells[:, None, :] - guess[None, :, :]
    density = np.exp(-(offsets * offsets).sum(axis=2) / (2.0 * 800.0**2)).sum(axis=1)
    prior = density / density.sum() * (sectors * PERSONS_PER_SECTOR)

    positions, persons, visible = [], [], []
    for k in range(sectors):
        scatter = np.clip(rng.normal(0.0, 400.0, (PERSONS_PER_SECTOR, 2)), -700.0, 700.0)
        for point in crash[k] + scatter:
            positions.append(point)
            persons.append(True)
            visible.append((True, True))
        for _ in range(DECOYS_PER_SECTOR):
            positions.append(crash[k] + np.clip(rng.normal(0.0, 500.0, 2), -800.0, 800.0))
            persons.append(False)
            sensor = int(rng.integers(2))  # debris or a hot engine shows on only one sensor
            visible.append((sensor == EO, sensor == IR))
    order = rng.permutation(len(positions))

    uavs_by_sensor = {
        s: [n for n in nodes if n.kind == "uav" and n.sensors == (s,)] for s in (EO, IR)
    }
    sensor_faults = tuple(
        uavs_by_sensor[IR][k * (UAVS_PER_SECTOR // 2) + int(rng.integers(UAVS_PER_SECTOR // 2))].index
        for k in range(sectors)
    )
    uavs = [n for n in nodes if n.kind == "uav"]
    battery_faults = tuple(
        uavs[k * UAVS_PER_SECTOR + int(rng.integers(UAVS_PER_SECTOR))].index for k in range(sectors)
    )

    blocked = {}
    for pair in sector_trails:
        trail = pair[int(rng.integers(2))]
        blocked[trail] = float(trails[trail].length * rng.uniform(0.5, 0.85))

    half = sectors * SECTOR_WIDTH_M / 2.0
    brief = Brief(
        name=f"search-{team}-{profile}",
        nodes=tuple(nodes),
        cc=np.zeros(2),
        cell_centers=cells,
        prior=prior,
        trails=tuple(trails),
        home_trail=home_trail,
        sector_trails=tuple(sector_trails),
        ridges=_ridges(centers, rng),
        persons=sectors * PERSONS_PER_SECTOR,
        bounds=(-half - 300.0, -300.0, half + 300.0, AREA_Y[1] + 300.0),
    )
    truth = Truth(
        objects=np.array(positions, dtype=float)[order],
        is_person=np.array(persons, dtype=bool)[order],
        visible=np.array(visible, dtype=bool)[order],
        zones=_dead_zones(radio, centers, rng),
        blocked_arc=blocked,
        sensor_faults=sensor_faults,
        battery_faults=battery_faults,
        radio=radio,
    )
    return brief, truth
