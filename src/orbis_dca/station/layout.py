"""Station corridor layout: magnetic discs on every surface, work sites, stowage, tool racks.

Coordinates: x runs along the corridor from 0 to `length`, y across from 0 (port wall) to
`width` (starboard wall), z from 0 (deck) to `height` (overhead). Discs sit on a square grid
on the deck, overhead, and both walls. Their normals point into the corridor.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .kinematics import SHOULDER_H, STEP_MAX, STEP_MIN

SURFACES = {
    "deck": (np.array([0.0, 0.0, 1.0]), 2),
    "overhead": (np.array([0.0, 0.0, -1.0]), 2),
    "port": (np.array([0.0, 1.0, 0.0]), 1),
    "starboard": (np.array([0.0, -1.0, 0.0]), 1),
}
TOOLS = ("camera", "fastener", "gripper")
TOOL_STANDOFF = 0.08  # sole height above a work surface when a tool is extended
UNIT_SIZE = (0.32, 0.32, 0.18)  # width, height, depth off the surface
UNIT_STANDOFF = UNIT_SIZE[2] + TOOL_STANDOFF


@dataclass(frozen=True)
class Spot:
    """A point on a surface where something sits or work happens."""

    id: int
    pos: np.ndarray
    normal: np.ndarray
    surface: str

    def work_point(self, standoff: float = TOOL_STANDOFF) -> tuple[np.ndarray, np.ndarray]:
        return self.pos + standoff * self.normal, self.normal


@dataclass
class Layout:
    length: float
    width: float
    height: float
    pitch: float
    discs: list[Spot]
    sites: list[Spot]
    tool_slots: list[Spot]
    tool_slot_contents: list[str]
    unit_discs: list[int]
    station_node: np.ndarray
    disc_pos: np.ndarray = field(init=False)
    disc_normal: np.ndarray = field(init=False)
    shoulders: np.ndarray = field(init=False)
    neighbors: list[np.ndarray] = field(init=False)

    def __post_init__(self) -> None:
        self.disc_pos = np.array([d.pos for d in self.discs])
        self.disc_normal = np.array([d.normal for d in self.discs])
        self.shoulders = self.disc_pos + SHOULDER_H * self.disc_normal
        diff = self.shoulders[:, None, :] - self.shoulders[None, :, :]
        dist = np.sqrt((diff * diff).sum(-1))
        facing = self.disc_normal @ self.disc_normal.T > -0.5  # never deck straight to overhead
        ok = (dist >= STEP_MIN) & (dist <= STEP_MAX) & facing
        self.neighbors = [np.flatnonzero(row) for row in ok]
        self._dist = dist

    def step_distance(self, a: int, b: int) -> float:
        return float(self._dist[a, b])

    def anchors_for(self, point: np.ndarray, normal: np.ndarray) -> np.ndarray:
        """Discs from which a free foot can reach a work point with its sole facing `normal`."""
        target = point + SHOULDER_H * normal
        dist = np.linalg.norm(self.shoulders - target, axis=1)
        facing = self.disc_normal @ normal > -0.5
        return np.flatnonzero((dist >= STEP_MIN) & (dist <= STEP_MAX) & facing)

    def to_dict(self) -> dict:
        def spot(s: Spot) -> dict:
            return {"id": s.id, "pos": s.pos.round(4).tolist(), "normal": s.normal.round(4).tolist(), "surface": s.surface}

        return {
            "length": self.length,
            "width": self.width,
            "height": self.height,
            "pitch": self.pitch,
            "discs": [spot(d) for d in self.discs],
            "sites": [spot(s) for s in self.sites],
            "tool_slots": [{**spot(s), "tool": t} for s, t in zip(self.tool_slots, self.tool_slot_contents)],
            "unit_discs": self.unit_discs,
            "unit_size": list(UNIT_SIZE),
            "station_node": self.station_node.tolist(),
        }


def _grid_point(surface: str, x: float, across: float, width: float, height: float) -> np.ndarray:
    if surface == "deck":
        return np.array([x, across, 0.0])
    if surface == "overhead":
        return np.array([x, across, height])
    if surface == "port":
        return np.array([x, 0.0, across])
    return np.array([x, width, across])


def build_corridor(sites: int = 4, length: float = 12.0, seed: int = 0) -> Layout:
    """A corridor with `sites` install sites spread along it and units stowed at x = 0.

    Units start parked on discs near the forward end (x near 0). Tool racks sit on the port
    wall at both ends. Site positions vary with `seed`.
    """
    width = height = 2.0
    pitch = 0.5
    rng = np.random.default_rng([seed, 6060])
    along = np.arange(pitch / 2, length, pitch)
    across = np.arange(pitch / 2, width, pitch)

    # Tool racks: port wall, upper two rows, first and last two columns.
    rack_keys = {("port", x, z) for x in (along[0], along[1], along[-2], along[-1]) for z in (across[2], across[3])}
    rack_tools = ["camera", "fastener", "gripper", None] * 2

    # Install sites: spread along the corridor away from the stowage end, cycling surfaces.
    order = ("port", "starboard", "overhead", "deck")
    slots = np.linspace(3.0, length - 1.5, sites) if sites > 1 else np.array([length / 2])
    site_keys = []
    offset = int(rng.integers(4))
    for k, x in enumerate(slots):
        x_grid = along[np.argmin(np.abs(along - x))]
        surface = order[(k + offset) % 4]
        a = across[int(rng.integers(1, 3))]
        site_keys.append((surface, float(x_grid), float(a)))
    site_set = {(s, x, a) for s, x, a in site_keys}

    discs: list[Spot] = []
    index: dict[tuple, int] = {}
    for surface, (normal, _) in SURFACES.items():
        for x in along:
            for a in across:
                key = (surface, float(x), float(a))
                if key in site_set or (surface, x, a) in rack_keys:
                    continue
                index[key] = len(discs)
                discs.append(Spot(len(discs), _grid_point(surface, x, a, width, height), normal, surface))

    site_spots = [
        Spot(k, _grid_point(s, x, a, width, height), SURFACES[s][0], s) for k, (s, x, a) in enumerate(site_keys)
    ]
    tool_spots, contents = [], []
    for k, (x, z) in enumerate((x, z) for x in (along[0], along[1], along[-2], along[-1]) for z in (across[2], across[3])):
        tool_spots.append(Spot(k, _grid_point("port", x, z, width, height), SURFACES["port"][0], "port"))
        contents.append(rack_tools[k])

    # Units stowed on the starboard wall and overhead at the forward end.
    stow = [("starboard", along[0], across[1]), ("starboard", along[0], across[2]),
            ("overhead", along[0], across[1]), ("overhead", along[0], across[2]),
            ("starboard", along[1], across[1]), ("starboard", along[1], across[2]),
            ("overhead", along[1], across[1]), ("overhead", along[1], across[2])]
    unit_discs = [index[(s, float(x), float(a))] for s, x, a in stow[:sites]]
    return Layout(
        length=length, width=width, height=height, pitch=pitch, discs=discs, sites=site_spots,
        tool_slots=tool_spots, tool_slot_contents=[c or "" for c in contents], unit_discs=unit_discs,
        station_node=np.array([0.0, width / 2, height / 2]),
    )
