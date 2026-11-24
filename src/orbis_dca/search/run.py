"""Episode loop and experiment matrix for the search mission."""

from __future__ import annotations

import csv
import hashlib
import json
import os
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from time import perf_counter
from typing import Callable

import numpy as np

from .cbba import CBBAPolicy
from .mission import DT_S, HORIZON_S, REPORT_DEADLINE_S, Brief, NodeSpec, Truth, build_search_mission
from .policy import SearchConfig, SearchPolicy
from .radio import Packet, SearchRadio
from .world import Command, SearchWorld

CC_PERIOD_S = 20.0

PolicyFactory = Callable[[NodeSpec, Brief], SearchPolicy]


def _config(**kwargs) -> PolicyFactory:
    config = SearchConfig(**kwargs)
    return lambda spec, brief: SearchPolicy(spec, brief, config)


SEARCH_POLICIES: dict[str, PolicyFactory] = {
    # Neither adaptation, at both sensible fixed UGV staging plans.
    "fixed_forward": _config(staging="forward"),
    "fixed_linked": _config(staging="linked"),
    "fixed_forward_slow": _config(staging="forward", fixed_period_s=24.0),
    # Communication adaptation only.
    "comm_forward": _config(staging="forward", comm_adaptive=True),
    "comm_linked": _config(staging="linked", comm_adaptive=True),
    # Motion adaptation only.
    "motion": _config(motion_adaptive=True),
    "motion_slow": _config(motion_adaptive=True, fixed_period_s=24.0),
    # Both, with the coupling terms.
    "joint": _config(motion_adaptive=True, comm_adaptive=True, coupled=True),
    # Conventional designs: one UGV forward, one holding the link.
    "scripted_relay": _config(staging="relay"),
    "cbba": lambda spec, brief: CBBAPolicy(spec, brief),
}


class CommandCenter:
    """Scores reports and broadcasts acknowledgements. It never assigns work."""

    def __init__(self, brief: Brief) -> None:
        self.index = brief.count
        self.pos = (float(brief.cc[0]), float(brief.cc[1]))
        self.acks = 0
        self.seq = 0
        self.next_send = 0.0

    def act(self, t: float, inbox: list[Packet], world: SearchWorld) -> Packet | None:
        fresh = False
        for packet in inbox:
            for report in packet.reports:
                if not (self.acks >> report.obj) & 1 and world.receive_report(report, t):
                    self.acks |= 1 << report.obj
                    fresh = True
        if not fresh and t + 1e-9 < self.next_send:
            return None
        self.next_send = t + CC_PERIOD_S
        self.seq += 1
        return Packet(self.index, self.seq, t, self.pos, route_s=0.0, acks=self.acks)


@dataclass(frozen=True)
class SearchResult:
    scenario: str
    seed: int
    success: bool
    persons: int
    persons_reported: int
    completion_time_s: float | None
    mean_report_time_s: float
    report_latency_s: float | None
    on_time_fraction: float
    bytes_tx: int
    packets_tx: int
    delivery_ratio: float
    collisions: int
    min_separation_m: float
    uav_lost: int
    invalid_reports: int
    act_us_mean: float
    trace_sha256: str


def run_search(
    brief: Brief, truth: Truth, seed: int, factory: PolicyFactory, record: list | None = None
) -> SearchResult:
    radio_rng, world_rng = (np.random.default_rng(s) for s in np.random.SeedSequence(seed).spawn(2))
    world = SearchWorld(brief, truth, world_rng)
    radio = SearchRadio(brief, truth, radio_rng)
    policies = {spec.index: factory(spec, brief) for spec in brief.nodes}
    center = CommandCenter(brief)
    trace = hashlib.sha256()
    count = brief.count
    positions = np.zeros((count + 1, 2))
    positions[count] = brief.cc
    alive = np.ones(count + 1, dtype=bool)
    act_seconds, act_calls = 0.0, 0
    wired: list[list[Packet]] = [[] for _ in range(count)]

    steps = int(HORIZON_S / DT_S)
    for step in range(steps):
        t = step * DT_S
        positions[:count] = world.pos
        alive[:count] = world.alive
        inbox = radio.step(t, DT_S, positions, alive)
        reply = center.act(t, inbox[count], world)
        if reply is not None:
            radio.submit(count, reply)
        if world.complete:
            break

        commands: dict[int, Command] = {}
        for node in np.flatnonzero(world.alive).tolist():
            obs = world.observe(node, t, inbox[node] + wired[node])
            started = perf_counter()
            command = policies[node].act(obs)
            act_seconds += perf_counter() - started
            act_calls += 1
            commands[node] = command
            for packet in command.packets:
                radio.submit(node, packet)
        wired = world.route_wired(commands)
        world.step(t, commands)
        trace.update(np.round(world.pos, 3).tobytes())
        if record is not None and step % 5 == 0:
            record.append(
                (t, world.pos.copy(), world.alive.copy(), world.docked.copy(), world.reported_at.copy())
            )

    persons = truth.is_person
    times = np.minimum(world.reported_at[persons], HORIZON_S)
    reported = np.isfinite(world.reported_at[persons])
    confirmed = world.confirmed_at[persons]
    both = reported & np.isfinite(confirmed)
    latency = world.reported_at[persons][both] - confirmed[both]
    attempts = radio.stats.receptions + radio.stats.lost_range + radio.stats.lost_zone + radio.stats.lost_channel
    in_range = attempts - radio.stats.lost_range
    return SearchResult(
        scenario=brief.name,
        seed=seed,
        success=world.complete,
        persons=brief.persons,
        persons_reported=int(reported.sum()),
        completion_time_s=float(times.max()) if world.complete else None,
        mean_report_time_s=float(times.mean()),
        report_latency_s=float(latency.mean()) if latency.size else None,
        on_time_fraction=float((latency <= REPORT_DEADLINE_S).sum()) / brief.persons,
        bytes_tx=radio.stats.bytes_tx,
        packets_tx=radio.stats.packets_tx,
        delivery_ratio=radio.stats.receptions / in_range if in_range else 0.0,
        collisions=world.collisions,
        min_separation_m=round(world.min_separation, 3),
        uav_lost=world.uav_lost,
        invalid_reports=world.invalid_reports,
        act_us_mean=round(act_seconds / max(act_calls, 1) * 1e6, 2),
        trace_sha256=trace.hexdigest(),
    )


def run_search_cell(cell: tuple[str, int, str, int]) -> dict:
    policy, team, profile, seed = cell
    brief, truth = build_search_mission(team, profile, seed)
    result = run_search(brief, truth, seed, SEARCH_POLICIES[policy])
    row = {"policy": policy, "team": team, "profile": profile, **result.__dict__}
    row["kB_per_agent"] = result.bytes_tx / 1000.0 / team
    return row


def run_search_matrix(
    policies: list[str], teams: list[int], profiles: list[str], seeds: list[int], workers: int
) -> list[dict]:
    cells = [(p, n, prof, s) for prof in profiles for n in teams for p in policies for s in seeds]
    os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
    os.environ.setdefault("OMP_NUM_THREADS", "1")
    with ProcessPoolExecutor(max_workers=workers) as pool:
        return list(pool.map(run_search_cell, cells, chunksize=1))


def write_search_results(rows: list[dict], out: Path) -> None:
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps({"runs": rows}, indent=1) + "\n")
    with out.with_suffix(".csv").open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
