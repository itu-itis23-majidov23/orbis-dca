"""Mission and scenario definitions for the three-agent assembly demonstration."""

from __future__ import annotations

from dataclasses import dataclass, replace
from functools import cached_property

import numpy as np

from .comms import CommsConfig, Outage
from .geometry import Box, Vec3


@dataclass(frozen=True)
class TaskSpec:
    id: str
    capability: str
    location: Vec3
    duration_s: float
    depends_on: tuple[str, ...] = ()
    destination: Vec3 | None = None  # set for carry tasks
    joint: bool = False  # requires the carried component to be held in position
    component: str | None = None


@dataclass(frozen=True)
class ComponentSpec:
    id: str
    carry_task: str
    release_after: str


@dataclass(frozen=True)
class RobotSpec:
    id: str
    capabilities: tuple[str, ...]
    start: Vec3
    max_speed: float = 1.0
    max_accel: float = 0.5
    radius: float = 0.35


@dataclass(frozen=True)
class Disturbance:
    """Velocity impulse applied when a task first reaches a progress fraction.

    With robot=None the impulse hits whichever robot holds the task's component.
    """

    task_id: str
    at_progress: float
    robot: str | None
    delta_v: Vec3


@dataclass(frozen=True)
class SensingNoise:
    """Onboard sensing errors. Robots know these values as a sensor specification."""

    position_bias_m: float = 0.0  # slowly drifting self-localization error, standard deviation
    bias_time_s: float = 10.0  # correlation time of that drift
    position_jitter_m: float = 0.0  # independent self-localization error each step
    neighbor_noise_m: float = 0.0  # error on each sensed neighbor offset
    dropout: float = 0.0  # chance a neighbor is missed in one scan
    delay_steps: int = 0  # age of each proximity scan, in simulation steps

    @property
    def active(self) -> bool:
        return any(
            (self.position_bias_m, self.position_jitter_m, self.neighbor_noise_m, self.dropout, self.delay_steps)
        )


NOISE_LEVELS = {
    "none": SensingNoise(),
    "low": SensingNoise(0.03, 10.0, 0.02, 0.05, 0.05, 0),
    "medium": SensingNoise(0.08, 10.0, 0.04, 0.10, 0.15, 1),
    "high": SensingNoise(0.15, 10.0, 0.08, 0.20, 0.30, 1),
}


class TaskIndex:
    """Array views of the mission, shared read-only by all policies."""

    def __init__(self, tasks: tuple[TaskSpec, ...]) -> None:
        count = len(tasks)
        self.ids = tuple(t.id for t in tasks)
        self.position = {task_id: i for i, task_id in enumerate(self.ids)}
        self.locations = np.array([t.location for t in tasks], dtype=float)
        self.locations.setflags(write=False)
        rank = np.empty(count, dtype=int)
        rank[sorted(range(count), key=lambda i: self.ids[i])] = np.arange(count)
        self.id_rank = rank

        self.dependencies = np.zeros((count, count), dtype=bool)
        children: list[list[int]] = [[] for _ in range(count)]
        for i, task in enumerate(tasks):
            for dep in task.depends_on:
                j = self.position[dep]
                self.dependencies[i, j] = True
                children[j].append(i)

        self.capability_masks: dict[str, np.ndarray] = {}
        for i, task in enumerate(tasks):
            mask = self.capability_masks.setdefault(task.capability, np.zeros(count, dtype=bool))
            mask[i] = True

        memo: dict[int, set[int]] = {}

        def descendants(i: int) -> set[int]:
            if i not in memo:
                found: set[int] = set()
                for child in children[i]:
                    found.add(child)
                    found |= descendants(child)
                memo[i] = found
            return memo[i]

        # Tasks that unblock more downstream work matter more, with diminishing returns.
        self.urgency = np.array([1.0 + np.log1p(len(descendants(i))) for i in range(count)])

        self._useful_bits: dict[tuple[str, ...], int] = {}

    def ready(self, done: np.ndarray) -> np.ndarray:
        return ~done & ~(self.dependencies & ~done[None, :]).any(axis=1)

    def useful_bits(self, capabilities: tuple[str, ...]) -> int:
        """Bitmask of completions that change what a robot with these skills can do."""
        key = tuple(sorted(capabilities))
        if key not in self._useful_bits:
            mask = np.zeros(len(self.ids), dtype=bool)
            for capability in key:
                if capability in self.capability_masks:
                    mask |= self.capability_masks[capability]
            useful = mask | self.dependencies[mask].any(axis=0)
            self._useful_bits[key] = sum(1 << int(i) for i in np.flatnonzero(useful))
        return self._useful_bits[key]


@dataclass(frozen=True)
class Scenario:
    name: str
    robots: tuple[RobotSpec, ...]
    tasks: tuple[TaskSpec, ...]
    boxes: tuple[Box, ...]
    comms: CommsConfig
    components: tuple[ComponentSpec, ...]
    disturbances: tuple[Disturbance, ...] = ()
    dt: float = 0.1
    max_time_s: float = 300.0
    work_radius: float = 0.35
    position_tolerance: float = 0.25
    proximity_sensor_m: float = 0.0  # onboard ranging; 0 means radio-only awareness
    sensing: SensingNoise = SensingNoise()

    @cached_property
    def index(self) -> TaskIndex:
        return TaskIndex(self.tasks)

    @cached_property
    def _tasks_by_id(self) -> dict[str, TaskSpec]:
        return {t.id: t for t in self.tasks}

    @cached_property
    def _components_by_id(self) -> dict[str, ComponentSpec]:
        return {c.id: c for c in self.components}

    def task(self, task_id: str) -> TaskSpec:
        return self._tasks_by_id[task_id]

    def component(self, component_id: str) -> ComponentSpec:
        return self._components_by_id[component_id]

    def site_of(self, component_id: str) -> Vec3:
        destination = self.task(self.component(component_id).carry_task).destination
        assert destination is not None
        return destination


DEPOT: Vec3 = (-6.0, -4.5, 0.0)
SITE: Vec3 = (3.0, 2.2, 0.0)
MANIPULATOR_STATION: Vec3 = (3.0, 3.8, 0.0)
INSPECTION_POINT: Vec3 = (5.2, 2.2, 1.6)
COMPONENT = "component-1"

STRUCTURE: tuple[Box, ...] = (
    Box((-8.0, -0.6, -0.6), (8.0, 0.6, 0.6)),  # main truss
    Box((-1.5, -0.6, 0.6), (1.5, 0.6, 3.0)),  # equipment module
)

ROBOTS: tuple[RobotSpec, ...] = (
    RobotSpec("flyer-1", ("transport", "inspect"), (-6.0, -3.0, 0.5)),
    RobotSpec("manipulator-1", ("manipulate",), (3.0, -2.5, -1.0)),
    RobotSpec("inspector-1", ("inspect",), (6.0, -2.5, 1.0)),
)

TASKS: tuple[TaskSpec, ...] = (
    TaskSpec("inspect_interface", "inspect", INSPECTION_POINT, 4.0),
    TaskSpec(
        "transport_component", "transport", DEPOT, 2.0, destination=SITE, component=COMPONENT
    ),
    TaskSpec(
        "align_component",
        "manipulate",
        MANIPULATOR_STATION,
        5.0,
        depends_on=("inspect_interface", "transport_component"),
        joint=True,
        component=COMPONENT,
    ),
    TaskSpec(
        "secure_component",
        "manipulate",
        MANIPULATOR_STATION,
        5.0,
        depends_on=("align_component",),
        joint=True,
        component=COMPONENT,
    ),
    TaskSpec(
        "verify_installation",
        "inspect",
        INSPECTION_POINT,
        3.0,
        depends_on=("secure_component",),
    ),
)

COMPONENTS = (ComponentSpec(COMPONENT, "transport_component", "secure_component"),)

NOMINAL_COMMS = CommsConfig(
    range_m=40.0,
    base_loss=0.01,
    occluded_loss=0.05,
    latency_s=0.05,
    jitter_s=0.02,
    bandwidth_Bps=8000.0,
)

DEGRADED_COMMS = CommsConfig(
    range_m=14.0,
    base_loss=0.20,
    occluded_loss=0.40,
    latency_s=0.25,
    jitter_s=0.15,
    bandwidth_Bps=1200.0,
    outages=(Outage(25.0, 33.0),),
)

BLACKOUT_COMMS = replace(NOMINAL_COMMS, outages=(Outage(0.0, 1e9),))

BUMP = Disturbance("align_component", 0.5, "flyer-1", (0.9, 0.0, 0.0))


def _base(name: str, comms: CommsConfig, disturbances=()) -> Scenario:
    return Scenario(
        name=name,
        robots=ROBOTS,
        tasks=TASKS,
        boxes=STRUCTURE,
        comms=comms,
        components=COMPONENTS,
        disturbances=tuple(disturbances),
    )


SCENARIOS = {
    "nominal": lambda: _base("nominal", NOMINAL_COMMS),
    "disturbed": lambda: _base("disturbed", NOMINAL_COMMS, [BUMP]),
    "degraded": lambda: _base("degraded", DEGRADED_COMMS, [BUMP]),
    "blackout": lambda: replace(_base("blackout", BLACKOUT_COMMS), max_time_s=120.0),
}


def build_scenario(name: str) -> Scenario:
    try:
        return SCENARIOS[name]()
    except KeyError:
        raise ValueError(f"unknown scenario {name!r}; choose from {sorted(SCENARIOS)}") from None
