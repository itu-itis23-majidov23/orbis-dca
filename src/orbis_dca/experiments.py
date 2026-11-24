"""Repeated-seed policy comparison across team sizes and network profiles."""

from __future__ import annotations

import csv
import json
import os
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .baselines import CentralizedPolicy, EventGossipPolicy
from .dca import DCAConfig, DCAPolicy
from .policy import AuctionPolicy
from .scaled import scaled_scenario
from .scenario import NOISE_LEVELS
from .sim import run_episode

POLICIES = {
    "auction": lambda robot, scenario: AuctionPolicy(robot, scenario, decision_period_s=0.5),
    # Baselines are run at several communication rates so none is judged at a weak setting.
    "event_gossip_1s": lambda robot, scenario: EventGossipPolicy(robot, scenario, heartbeat_s=1.0),
    "event_gossip": lambda robot, scenario: EventGossipPolicy(robot, scenario),
    "event_gossip_4s": lambda robot, scenario: EventGossipPolicy(robot, scenario, heartbeat_s=4.0),
    "centralized": lambda robot, scenario: CentralizedPolicy(robot, scenario),
    "centralized_fast": lambda robot, scenario: CentralizedPolicy(
        robot, scenario, assign_period_s=0.5, report_period_s=1.5
    ),
    "dca": lambda robot, scenario: DCAPolicy(robot, scenario),
    "dca_no_reposition": lambda robot, scenario: DCAPolicy(
        robot, scenario, config=DCAConfig(enable_repositioning=False)
    ),
    # Phase 4: the same policies with safety margins sized from the sensor specification.
    "auction_robust": lambda robot, scenario: AuctionPolicy(
        robot, scenario, decision_period_s=0.5, robust_sensing=True
    ),
    "event_gossip_1s_robust": lambda robot, scenario: EventGossipPolicy(
        robot, scenario, heartbeat_s=1.0, robust_sensing=True
    ),
    "dca_robust": lambda robot, scenario: DCAPolicy(robot, scenario, robust_sensing=True),
}


def run_cell(cell: tuple) -> dict:
    policy, team, profile, seed = cell[:4]
    noise = cell[4] if len(cell) > 4 else "none"
    scenario = scaled_scenario(team, profile, layout_seed=seed, sensing=NOISE_LEVELS[noise])
    result = run_episode(scenario, seed, POLICIES[policy])
    return {
        "policy": policy,
        "team": team,
        "profile": profile,
        "noise": noise,
        "seed": seed,
        "success": int(result.success),
        "tasks_done_frac": result.tasks_done / result.tasks_total,
        "completion_time_s": result.completion_time_s,
        "time_censored_s": result.completion_time_s or scenario.max_time_s,
        "kB_per_agent": result.comms["bytes_tx"] / 1000 / team,
        "packets_per_agent": result.comms["packets_tx"] / team,
        "delivery_ratio": result.comms["delivery_ratio"],
        "queue_drops": result.comms["queue_drops"],
        "unsafe_contact_s": result.safety["unsafe_contact_s"],
        "robot_collisions": result.safety["robot_collisions"],
        "structure_collisions": result.safety["structure_collisions"],
        "duplicate_work_s": result.safety["duplicate_work_s"],
        "act_us_mean": result.act_us_mean,
        "trace_sha256": result.trace_sha256,
    }


def _bootstrap_ci(values: np.ndarray, rng: np.random.Generator) -> tuple[float, float]:
    if values.size < 2:
        return float(values.mean()), float(values.mean())
    samples = rng.choice(values, size=(2000, values.size), replace=True).mean(axis=1)
    return float(np.percentile(samples, 2.5)), float(np.percentile(samples, 97.5))


def summarize(rows: list[dict]) -> list[dict]:
    rng = np.random.default_rng(0)
    groups: dict[tuple, list[dict]] = {}
    for row in rows:
        groups.setdefault((row["profile"], row["team"], row["policy"]), []).append(row)

    summary = []
    for (profile, team, policy), group in sorted(groups.items()):
        entry: dict = {"profile": profile, "team": team, "policy": policy, "seeds": len(group)}
        for metric in (
            "success",
            "tasks_done_frac",
            "time_censored_s",
            "kB_per_agent",
            "delivery_ratio",
            "unsafe_contact_s",
            "robot_collisions",
            "structure_collisions",
            "act_us_mean",
        ):
            values = np.array([r[metric] for r in group], dtype=float)
            low, high = _bootstrap_ci(values, rng)
            entry[metric] = round(float(values.mean()), 3)
            entry[f"{metric}_ci"] = [round(low, 3), round(high, 3)]
        summary.append(entry)
    return summary


def run_matrix(
    policies: list[str],
    teams: list[int],
    profiles: list[str],
    seeds: list[int],
    workers: int,
    noise_levels: tuple[str, ...] = ("none",),
) -> list[dict]:
    cells = [
        (p, n, prof, s, noise)
        for noise in noise_levels
        for prof in profiles
        for n in teams
        for p in policies
        for s in seeds
    ]
    os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
    os.environ.setdefault("OMP_NUM_THREADS", "1")
    with ProcessPoolExecutor(max_workers=workers) as pool:
        return list(pool.map(run_cell, cells, chunksize=1))


def write_results(rows: list[dict], summary: list[dict], out: Path) -> None:
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps({"summary": summary, "runs": rows}, indent=2) + "\n")
    with out.with_suffix(".csv").open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
