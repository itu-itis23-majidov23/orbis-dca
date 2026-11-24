"""Command line entry point: run one episode or a repeated-seed batch."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from .experiments import POLICIES, run_matrix, write_results
from .experiments import summarize as summarize_matrix
from .scaled import PROFILES
from .scenario import NOISE_LEVELS, SCENARIOS, build_scenario
from .search.mission import PROFILES as SEARCH_PROFILES
from .search.run import SEARCH_POLICIES, run_search_matrix, write_search_results
from .sim import RunResult, run_episode
from .station.run import PROFILE_NAMES as STATION_PROFILES
from .station.run import STATION_POLICIES, run_station_matrix, write_station_results


def summarize(name: str, runs: list[RunResult]) -> dict[str, float | int | str | None]:
    times = [r.completion_time_s for r in runs if r.completion_time_s is not None]
    return {
        "scenario": name,
        "seeds": len(runs),
        "success_rate": sum(r.success for r in runs) / len(runs),
        "time_mean_s": round(float(np.mean(times)), 2) if times else None,
        "time_std_s": round(float(np.std(times)), 2) if times else None,
        "kB_mean": round(float(np.mean([r.comms["bytes_tx"] for r in runs])) / 1000, 2),
        "delivery_mean": round(float(np.mean([r.comms["delivery_ratio"] for r in runs])), 3),
        "unsafe_contact_s_mean": round(
            float(np.mean([r.safety["unsafe_contact_s"] for r in runs])), 3
        ),
        "collisions_total": int(
            sum(r.safety["robot_collisions"] + r.safety["structure_collisions"] for r in runs)
        ),
    }


def print_table(rows: list[dict]) -> None:
    headers = list(rows[0])
    cells = [[("-" if row[h] is None else str(row[h])) for h in headers] for row in rows]
    widths = [max(len(h), *(len(c[i]) for c in cells)) for i, h in enumerate(headers)]
    print("  ".join(h.ljust(w) for h, w in zip(headers, widths)))
    for row in cells:
        print("  ".join(c.ljust(w) for c, w in zip(row, widths)))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="orbis-dca")
    commands = parser.add_subparsers(dest="command", required=True)

    run = commands.add_parser("run", help="run one episode and print its JSON result")
    run.add_argument("scenario", choices=sorted(SCENARIOS))
    run.add_argument("--seed", type=int, default=0)
    run.add_argument("--out", type=Path)

    batch = commands.add_parser("batch", help="run repeated seeds and print a summary")
    batch.add_argument("--scenarios", nargs="+", choices=sorted(SCENARIOS), default=sorted(SCENARIOS))
    batch.add_argument("--seeds", type=int, default=20)
    batch.add_argument("--out", type=Path)

    compare = commands.add_parser("compare", help="compare policies on scaled missions")
    compare.add_argument("--policies", nargs="+", choices=sorted(POLICIES), default=sorted(POLICIES))
    compare.add_argument("--teams", nargs="+", type=int, default=[12, 30, 51, 99])
    compare.add_argument("--profiles", nargs="+", choices=sorted(PROFILES), default=sorted(PROFILES))
    compare.add_argument("--seeds", type=int, default=10)
    compare.add_argument("--seed-start", type=int, default=0)
    compare.add_argument("--noise", nargs="+", choices=sorted(NOISE_LEVELS), default=["none"])
    compare.add_argument("--workers", type=int, default=10)
    compare.add_argument("--out", type=Path)

    search = commands.add_parser("search", help="compare policies on the search-and-report mission")
    search.add_argument("--policies", nargs="+", choices=sorted(SEARCH_POLICIES), default=sorted(SEARCH_POLICIES))
    search.add_argument("--teams", nargs="+", type=int, default=[10, 20])
    search.add_argument("--profiles", nargs="+", choices=sorted(SEARCH_PROFILES), default=sorted(SEARCH_PROFILES))
    search.add_argument("--seeds", type=int, default=10)
    search.add_argument("--seed-start", type=int, default=0)
    search.add_argument("--workers", type=int, default=4)
    search.add_argument("--out", type=Path)

    station = commands.add_parser("station", help="compare orchestration policies in the station corridor")
    station.add_argument("--policies", nargs="+", choices=sorted(STATION_POLICIES), default=sorted(STATION_POLICIES))
    station.add_argument("--teams", nargs="+", type=int, default=[4, 8])
    station.add_argument("--profiles", nargs="+", choices=STATION_PROFILES, default=list(STATION_PROFILES))
    station.add_argument("--seeds", type=int, default=4)
    station.add_argument("--seed-start", type=int, default=0)
    station.add_argument("--workers", type=int, default=4)
    station.add_argument("--out", type=Path)

    record = commands.add_parser("station-record", help="record one station run as a trajectory for Blender")
    record.add_argument("--team", type=int, default=8)
    record.add_argument("--profile", choices=STATION_PROFILES, default="constrained")
    record.add_argument("--policy", choices=sorted(STATION_POLICIES), default="orbis")
    record.add_argument("--seed", type=int, default=0)
    record.add_argument("--fps", type=int, default=30)
    record.add_argument("--speed", type=float, default=8.0)
    record.add_argument("--out", type=Path, required=True)

    args = parser.parse_args(argv)
    if args.command == "station":
        seeds = list(range(args.seed_start, args.seed_start + args.seeds))
        rows = run_station_matrix(args.policies, args.teams, args.profiles, seeds, args.workers)
        columns = ("team", "profile", "policy", "seed", "success", "time_censored_s", "sites_verified",
                   "kB_per_robot", "robot_collisions", "structure_contacts", "min_clearance_m")
        print_table([{key: row[key] for key in columns} for row in rows])
        if args.out:
            write_station_results(rows, args.out)
        return 0

    if args.command == "station-record":
        from .station.export import record_station

        result = record_station(args.team, args.profile, args.policy, args.seed, args.out, args.fps, args.speed)
        print(json.dumps({"success": result.success, "completion_time_s": result.completion_time_s,
                          "robot_collisions": result.robot_collisions, "out": str(args.out)}))
        return 0

    if args.command == "search":
        seeds = list(range(args.seed_start, args.seed_start + args.seeds))
        rows = run_search_matrix(args.policies, args.teams, args.profiles, seeds, args.workers)
        columns = ("team", "profile", "policy", "seed", "persons_reported", "mean_report_time_s", "kB_per_agent", "collisions")
        print_table([{key: row[key] for key in columns} for row in rows])
        if args.out:
            write_search_results(rows, args.out)
        return 0

    if args.command == "compare":
        seeds = list(range(args.seed_start, args.seed_start + args.seeds))
        rows = run_matrix(args.policies, args.teams, args.profiles, seeds, args.workers, tuple(args.noise))
        summary = summarize_matrix(rows)
        columns = (
            "profile", "team", "policy", "seeds", "success", "time_censored_s",
            "kB_per_agent", "unsafe_contact_s", "robot_collisions", "act_us_mean",
        )
        print_table([{key: entry[key] for key in columns} for entry in summary])
        if args.out:
            write_results(rows, summary, args.out)
        return 0

    if args.command == "run":
        result = run_episode(build_scenario(args.scenario), args.seed).to_dict()
        text = json.dumps(result, indent=2)
        print(text)
        if args.out:
            args.out.parent.mkdir(parents=True, exist_ok=True)
            args.out.write_text(text + "\n")
        return 0

    rows, details = [], {}
    for name in args.scenarios:
        scenario = build_scenario(name)
        runs = [run_episode(scenario, seed) for seed in range(args.seeds)]
        rows.append(summarize(name, runs))
        details[name] = [r.to_dict() for r in runs]
    print_table(rows)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps({"summary": rows, "runs": details}, indent=2) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
