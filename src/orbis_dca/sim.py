"""Episode runner with a reproducibility hash over the full trajectory."""

from __future__ import annotations

import hashlib
from dataclasses import dataclass
from time import perf_counter
from typing import Any, Callable, Protocol

import numpy as np

from .comms import Network
from .policy import AuctionPolicy
from .scenario import RobotSpec, Scenario
from .world import Action, Observation, World


class Policy(Protocol):
    def act(self, obs: Observation) -> Action: ...


PolicyFactory = Callable[[RobotSpec, Scenario], Policy]


@dataclass(frozen=True)
class RunResult:
    scenario: str
    seed: int
    success: bool
    completion_time_s: float | None
    sim_time_s: float
    tasks_done: int
    tasks_total: int
    task_done_at: dict[str, float]
    comms: dict[str, float]
    safety: dict[str, float]
    trace_sha256: str
    act_us_mean: float = 0.0  # wall-clock, excluded from the reproducibility hash

    def to_dict(self) -> dict[str, Any]:
        return dict(self.__dict__)


def run_episode(
    scenario: Scenario,
    seed: int = 0,
    policy_factory: PolicyFactory | None = None,
    world_factory: Callable[..., World] = World,
    on_step: Callable[[float, World], None] | None = None,
) -> RunResult:
    """Run one episode. `world_factory` can swap in a physics engine with the same interface."""
    factory = policy_factory or (lambda robot, scn: AuctionPolicy(robot, scn))
    robot_ids = [r.id for r in scenario.robots]
    world = world_factory(scenario, rng=np.random.default_rng([seed, 4242]))
    network = Network(
        scenario.comms, robot_ids, scenario.boxes, np.random.default_rng(seed)
    )
    policies = {r.id: factory(r, scenario) for r in scenario.robots}
    ordered_ids = sorted(robot_ids)
    trace = hashlib.sha256()
    act_seconds = 0.0
    act_calls = 0

    steps = int(round(scenario.max_time_s / scenario.dt))
    t = 0.0
    for step in range(steps):
        t = step * scenario.dt
        inbox = network.step(t, scenario.dt, world.pos)
        actions: dict[str, Action] = {}
        for rid in robot_ids:
            obs = world.observe(rid, t, inbox[rid])
            started = perf_counter()
            action = policies[rid].act(obs)
            act_seconds += perf_counter() - started
            act_calls += 1
            actions[rid] = action
            for message in action.outgoing:
                network.submit(rid, message, message.size_bytes)
        world.apply(t, scenario.dt, actions)
        if on_step is not None:
            on_step(t + scenario.dt, world)

        for rid in ordered_ids:
            trace.update((np.round(world.pos[rid], 6) + 0.0).tobytes())
        trace.update(repr(sorted(world.done_at.items())).encode())

        if world.complete:
            t += scenario.dt
            break
    else:
        t = steps * scenario.dt

    return RunResult(
        scenario=scenario.name,
        seed=seed,
        success=world.complete,
        completion_time_s=max(world.done_at.values()) if world.complete else None,
        sim_time_s=round(t, 6),
        tasks_done=len(world.done_at),
        tasks_total=len(scenario.tasks),
        task_done_at=dict(sorted(world.done_at.items(), key=lambda kv: kv[1])),
        comms=network.stats.to_dict(),
        safety=world.safety.to_dict(),
        trace_sha256=trace.hexdigest(),
        act_us_mean=round(act_seconds / max(act_calls, 1) * 1e6, 2),
    )
