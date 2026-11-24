"""Station corridor missions: generation, episode loop, results, and experiment matrix."""

from __future__ import annotations

import csv
import hashlib
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Callable

import numpy as np

from ..comms import CommsConfig, Network, Outage
from .layout import Layout, build_corridor
from .policy import Coordinator, Shared, StationConfig, StationPolicy
from .world import Arm, Faults, StationWorld, place_arm

DT_S = 0.2
MAX_TIME_S = 3600.0

STATION_POLICIES = {
    # Relay hand-offs (idle grippers waiting ahead of a carried unit) slowed teams in every
    # development condition (seeds 0-3), so ORBİS runs without them; `orbis_relay` keeps them.
    "orbis": StationConfig("value", relay=False),
    "orbis_relay": StationConfig("value", relay=True),
    "gossip_1s": StationConfig("periodic", period_s=1.0, relay=False),
    "gossip_3s": StationConfig("periodic", period_s=3.0, relay=False),
    "central": StationConfig("central", period_s=1.0, relay=False),
}

TOOL_SETS = (("gripper", "camera"), ("gripper", "fastener"), ("camera", "fastener"), ("gripper", "fastener"),
             ("gripper", "camera"), ("fastener", "gripper"))


def station_profiles(team: int, seed: int) -> dict[str, CommsConfig]:
    rng = np.random.default_rng([seed, 5151])
    names = tuple(f"r{i}" for i in range(team))
    outages = []
    for start in np.arange(0.0, MAX_TIME_S, 30.0):
        count = max(1, team // 4)
        chosen = tuple(sorted(rng.choice(names, size=count, replace=False).tolist()))
        offset = float(rng.uniform(0.0, 20.0))
        outages.append(Outage(float(start + offset), float(start + offset + 10.0), chosen))
    return {
        "nominal": CommsConfig(30.0, 0.01, 0.0, 0.05, 0.02, 4000.0),
        "constrained": CommsConfig(5.0, 0.15, 0.0, 0.2, 0.1, 600.0),
        "contested": CommsConfig(3.5, 0.30, 0.0, 0.4, 0.2, 300.0, outages=tuple(outages)),
    }


PROFILE_NAMES = ("nominal", "constrained", "contested")


@dataclass(frozen=True)
class StationMission:
    layout: Layout
    starts: tuple  # ((disc_a, disc_b, tools), ...)
    faults: Faults


def build_station_mission(team: int, seed: int) -> StationMission:
    sites = max(2, team // 2)
    length = 12.0 if team <= 8 else 16.0
    layout = build_corridor(sites, length, seed)
    rng = np.random.default_rng([seed, 3131])
    reserved = set(layout.unit_discs)
    starts = []
    centers: list[np.ndarray] = []
    tries = 0
    while len(starts) < team:
        tries += 1
        if tries > 20000:
            raise RuntimeError("could not place the team")
        a = int(rng.integers(len(layout.discs)))
        if a in reserved or layout.disc_pos[a][0] < 1.2:
            continue
        options = [int(n) for n in layout.neighbors[a]
                   if int(n) not in reserved and layout.discs[int(n)].surface == layout.discs[a].surface
                   and 0.45 <= layout.step_distance(a, int(n)) <= 0.75]
        if not options:
            continue
        b = options[int(rng.integers(len(options)))]
        center = 0.5 * (layout.shoulders[a] + layout.shoulders[b])
        if any(np.linalg.norm(center - c) < 1.4 for c in centers):
            continue
        starts.append((a, b))
        centers.append(center)
        reserved.update({a, b})
    order = rng.permutation(len(TOOL_SETS))
    starts = tuple((a, b, TOOL_SETS[order[i % len(TOOL_SETS)]]) for i, (a, b) in enumerate(starts))

    candidates = [d for d in range(len(layout.discs)) if d not in reserved]
    bad = frozenset(int(d) for d in rng.choice(candidates, size=int(0.03 * len(layout.discs)), replace=False))
    prep = frozenset(k for k in range(sites) if rng.random() < 0.4)
    tool_robot = int(rng.integers(team))
    tool_fault = (float(rng.uniform(120.0, 400.0)), tool_robot, "a" if rng.random() < 0.5 else "b")
    robot_fault = (float(rng.uniform(250.0, 700.0)), int(rng.integers(team)))
    return StationMission(layout, starts, Faults(bad, prep, tool_fault, robot_fault))


@dataclass
class StationResult:
    policy: str
    team: int
    profile: str
    seed: int
    success: bool
    completion_time_s: float | None
    time_censored_s: float
    sites: int
    sites_verified: int
    robot_collisions: int
    structure_contacts: int
    min_clearance_m: float
    bytes_tx: int
    kB_per_robot: float
    delivery_ratio: float
    steps: int
    tool_swaps: int
    wait_s: float
    release_refused: int
    failed_latches: int
    blocked_by_failed_robot: bool  # failed run whose remaining work the failed robot physically blocks
    trace_sha256: str


def run_station(
    team: int,
    profile: str,
    policy: str,
    seed: int,
    record: Callable[[StationWorld, list], None] | None = None,
    max_time_s: float = MAX_TIME_S,
) -> StationResult:
    mission = build_station_mission(team, seed)
    layout = mission.layout
    arms: list[Arm] = [
        place_arm(layout, f"r{i}", i, a, b, tools) for i, (a, b, tools) in enumerate(mission.starts)
    ]
    world = StationWorld(layout, arms, mission.faults, np.random.default_rng([seed, 4141]))
    config = STATION_POLICIES[policy]
    shared = Shared(layout)
    policies = [StationPolicy(shared, i, team, config) for i in range(team)]
    coordinator = Coordinator(shared, team, config, arms) if config.messaging == "central" else None
    names = [arm.name for arm in arms]
    network = Network(station_profiles(team, seed)[profile], names + ["station"], (), np.random.default_rng([seed, 7070]))
    digest = hashlib.sha256()
    tick = 0
    while world.t < max_time_s - 1e-9:
        positions = {arm.name: arm.center() for arm in arms}
        positions["station"] = layout.station_node
        inbox = network.step(world.t, DT_S, positions)
        if coordinator is not None:
            for payload, size in coordinator.tick(world.t, inbox["station"]):
                network.submit("station", {"src": "station", **payload}, size)
        for arm, pol in zip(arms, policies):
            if not arm.alive:
                continue
            prim, packets = pol.tick(arm, world, inbox[arm.name])
            for payload, size in packets:
                network.submit(arm.name, {"src": arm.name, **payload}, size)
            if prim is not None:
                world.start(arm, prim)
        world.step(DT_S)
        tick += 1
        if tick % 25 == 0:
            digest.update(np.round(np.concatenate([arm.q for arm in arms]), 4).tobytes())
        if record is not None:
            record(world, policies)
        if all(s.verified for s in world.sites):
            break
    done = all(s.verified for s in world.sites)
    bytes_tx = network.stats.bytes_tx
    return StationResult(
        policy=policy,
        team=team,
        profile=profile,
        seed=seed,
        success=done,
        completion_time_s=round(world.t, 1) if done else None,
        time_censored_s=round(world.t if done else max_time_s, 1),
        sites=len(world.sites),
        sites_verified=sum(s.verified for s in world.sites),
        robot_collisions=world.robot_collisions,
        structure_contacts=world.structure_contacts,
        min_clearance_m=round(float(world.min_clearance), 3),
        bytes_tx=int(bytes_tx),
        kB_per_robot=round(bytes_tx / 1000.0 / team, 2),
        delivery_ratio=round(network.stats.delivery_ratio, 3),
        steps=sum(arm.steps for arm in arms),
        tool_swaps=sum(arm.swaps for arm in arms),
        wait_s=round(sum(p.ctrl.wait_s for p in policies), 1),
        release_refused=world.release_refused,
        failed_latches=world.failed_latches,
        blocked_by_failed_robot=(not done) and world.blocked_by_failed_arm(),
        trace_sha256=digest.hexdigest(),
    )


def run_station_cell(cell: tuple) -> dict:
    policy, team, profile, seed = cell
    return asdict(run_station(team, profile, policy, seed))


def run_station_matrix(policies, teams, profiles, seeds, workers: int = 4) -> list[dict]:
    cells = [(p, n, pr, s) for n in teams for pr in profiles for s in seeds for p in policies]
    if workers <= 1:
        return [run_station_cell(c) for c in cells]
    with ProcessPoolExecutor(workers) as pool:
        return list(pool.map(run_station_cell, cells, chunksize=1))


def write_station_results(rows: list[dict], out: Path) -> None:
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps({"runs": rows}, indent=1) + "\n")
    with out.with_suffix(".csv").open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
