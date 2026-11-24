"""Phase 5 physics check: do results change when point masses become MuJoCo rigid bodies?

Same policies, same seeds, two world backends. Seeds 500 and up were not used anywhere else.
Usage: python scripts/run_phase5_physics.py --out results/phase5 [--workers 4]
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from orbis_dca import build_scenario
from orbis_dca.experiments import POLICIES
from orbis_dca.physics.mujoco_world import MujocoWorld
from orbis_dca.scaled import scaled_scenario
from orbis_dca.sim import run_episode
from orbis_dca.world import World

SEEDS_SMALL = range(500, 520)
SEEDS_SCALED = range(500, 505)


def run(cell: tuple) -> dict:
    mission, policy, seed, backend = cell
    if mission.startswith("phase1-"):
        scenario = build_scenario(mission.removeprefix("phase1-"))
    else:
        team = int(mission.split("-")[1])
        scenario = scaled_scenario(team, "constrained", layout_seed=seed)
    world = MujocoWorld if backend == "mujoco" else World
    holder: dict = {}

    def on_step(t, w):
        holder["world"] = w

    result = run_episode(scenario, seed, POLICIES[policy], world_factory=world, on_step=on_step)
    return {
        "mission": mission,
        "policy": policy,
        "seed": seed,
        "backend": backend,
        "success": int(result.success),
        "time_s": result.completion_time_s or scenario.max_time_s,
        "collisions": result.safety["robot_collisions"] + result.safety["structure_collisions"],
        "physical_contacts": getattr(holder.get("world"), "physical_contacts", 0),
        "unsafe_contact_s": result.safety["unsafe_contact_s"],
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    cells = [
        (f"phase1-{name}", "dca", seed, backend)
        for name in ("nominal", "disturbed", "degraded")
        for seed in SEEDS_SMALL
        for backend in ("point", "mujoco")
    ]
    cells += [
        (f"scaled-{team}", policy, seed, backend)
        for team in (12, 18)
        for policy in ("dca", "event_gossip_1s")
        for seed in SEEDS_SCALED
        for backend in ("point", "mujoco")
    ]
    os.environ.setdefault("MUJOCO_GL", "egl")
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(run, cells, chunksize=1))
    args.out.mkdir(parents=True, exist_ok=True)
    commit = subprocess.run(["git", "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    (args.out / "physics.json").write_text(json.dumps({"commit": commit, "runs": rows}, indent=1) + "\n")

    lines = [
        "# Phase 5 physics check",
        "",
        f"Commit `{commit[:7]}`. The same policies and seeds run on the point-mass world and on MuJoCo",
        "rigid bodies with force-limited thrust and real contact. Collisions use the same distance",
        "test in both. Physical contacts count new MuJoCo contacts involving a robot.",
        "",
        "| Mission | Policy | Backend | Runs | Completed | Mean time (s) | Collisions | Physical contacts | Unsafe contact (s/run) |",
        "| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    keys = sorted({(r["mission"], r["policy"]) for r in rows})
    for mission, policy in keys:
        for backend in ("point", "mujoco"):
            group = [r for r in rows if (r["mission"], r["policy"], r["backend"]) == (mission, policy, backend)]
            lines.append(
                f"| {mission} | {policy} | {backend} | {len(group)} | {sum(r['success'] for r in group)} "
                f"| {np.mean([r['time_s'] for r in group]):.1f} | {sum(r['collisions'] for r in group)} "
                f"| {sum(r['physical_contacts'] for r in group)} "
                f"| {np.mean([r['unsafe_contact_s'] for r in group]):.2f} |"
            )
    (args.out / "physics.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
