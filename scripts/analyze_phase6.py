"""Paired analysis of the Phase 6 station corridor runs, following docs/phase6_protocol.md.

Usage: analyze_phase6.py <results.json>... --out <comparison.md>
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

ORBIS = "orbis"
BASELINES = ("orbis_relay", "gossip_1s", "gossip_3s", "central")
PROFILES = ("nominal", "constrained", "contested")
DEGRADED = ("constrained", "contested")
HORIZON_S = 3600.0
RNG = np.random.default_rng(0)


def load(paths: list[Path]) -> list[dict]:
    rows = []
    for path in paths:
        rows += json.loads(path.read_text())["runs"]
    return rows


def paired_ratio(a: dict[int, float], b: dict[int, float]) -> tuple[float, float, float]:
    """Geometric mean of a/b over shared seeds, with a 95% bootstrap interval."""
    seeds = sorted(set(a) & set(b))
    logs = np.log([max(a[s], 1e-9) / max(b[s], 1e-9) for s in seeds])
    samples = RNG.choice(logs, size=(4000, logs.size), replace=True).mean(axis=1)
    low, high = np.percentile(samples, [2.5, 97.5])
    return float(np.exp(logs.mean())), float(np.exp(low)), float(np.exp(high))


def verdict(ratio: tuple[float, float, float], lower: str, higher: str) -> str:
    if ratio[2] < 1.0:
        return lower
    if ratio[1] > 1.0:
        return higher
    return "unclear"


def fmt(ratio: tuple[float, float, float]) -> str:
    return f"{ratio[0]:.2f} [{ratio[1]:.2f}, {ratio[2]:.2f}]"


def by_seed(rows: list[dict], key: str) -> dict[int, float]:
    return {r["seed"]: float(r[key]) for r in rows}


def by_rate(rows: list[dict]) -> dict[int, float]:
    """Data per robot per minute of run, so runs that keep talking until the horizon are not penalised twice."""
    return {r["seed"]: float(r["kB_per_robot"]) / (float(r["time_censored_s"]) / 60.0) for r in rows}


def completion_rate(rows: list[dict]) -> tuple[int, int]:
    """Completed runs, and runs that were possible (not physically blocked by the failed robot)."""
    possible = [r for r in rows if r["success"] or not r["blocked_by_failed_robot"]]
    return sum(r["success"] for r in rows), len(possible)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("inputs", nargs="+", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    rows = load(args.inputs)
    cell: dict[tuple, list[dict]] = {}
    for r in rows:
        cell.setdefault((r["team"], r["profile"], r["policy"]), []).append(r)
    teams = sorted({r["team"] for r in rows})
    policies = [p for p in (ORBIS, *BASELINES) if any(k[2] == p for k in cell)]
    seeds = sorted({r["seed"] for r in rows})

    lines = [
        "# Phase 6 station corridor comparison",
        "",
        f"Seeds {seeds[0]}-{seeds[-1]}. Time is the completion time, or the {HORIZON_S:.0f} s horizon for",
        "runs that did not finish. A run is *blocked* when it failed and the failed robot physically",
        "overlaps every posture for the next operation on an unfinished site (no policy could finish it).",
        "Ratios are ORBİS divided by the other policy: geometric mean over paired seeds with a 95%",
        "bootstrap interval. Below 1 means ORBİS was faster or sent less data.",
        "",
        "## Results by condition",
        "",
        "| Team | Profile | Policy | Runs | Completed | Blocked | Completed of possible | Mean time (s) | Median time (s) | kB per robot | Robot contacts | Structure contacts | Min clearance (m) |",
        "| ---: | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for team in teams:
        for profile in PROFILES:
            for policy in policies:
                group = cell.get((team, profile, policy))
                if not group:
                    continue
                done, possible = completion_rate(group)
                times = [r["time_censored_s"] for r in group]
                lines.append(
                    f"| {team} | {profile} | {policy} | {len(group)} | {done} "
                    f"| {sum(r['blocked_by_failed_robot'] for r in group)} "
                    f"| {done}/{possible} | {np.mean(times):.0f} | {np.median(times):.0f} "
                    f"| {np.mean([r['kB_per_robot'] for r in group]):.1f} "
                    f"| {sum(r['robot_collisions'] for r in group)} | {sum(r['structure_contacts'] for r in group)} "
                    f"| {min(r['min_clearance_m'] for r in group):.3f} |"
                )

    lines += [
        "",
        "## ORBİS against each policy",
        "",
        "| Team | Profile | Policy | Time ratio | Time | Data ratio | Data |",
        "| ---: | --- | --- | --- | --- | --- | --- |",
    ]
    outcome: dict[tuple, tuple[str, str]] = {}
    for team in teams:
        for profile in PROFILES:
            mine = cell.get((team, profile, ORBIS))
            if not mine:
                continue
            for policy in policies[1:]:
                other = cell.get((team, profile, policy))
                if not other:
                    continue
                time = paired_ratio(by_seed(mine, "time_censored_s"), by_seed(other, "time_censored_s"))
                data = paired_ratio(by_seed(mine, "kB_per_robot"), by_seed(other, "kB_per_robot"))
                words = (verdict(time, "faster", "slower"), verdict(data, "less", "more"))
                outcome[(team, profile, policy)] = words
                lines.append(f"| {team} | {profile} | {policy} | {fmt(time)} | {words[0]} | {fmt(data)} | {words[1]} |")

    # Pre-registered criterion (docs/phase6_protocol.md).
    orbis_rows = [r for r in rows if r["policy"] == ORBIS]
    contacts = sum(r["robot_collisions"] + r["structure_contacts"] for r in orbis_rows)
    reliability = []
    for team in teams:
        for profile in PROFILES:
            group = cell.get((team, profile, ORBIS))
            if group:
                done, possible = completion_rate(group)
                reliability.append((team, profile, done, possible, possible > 0 and done >= 0.8 * possible))
    degraded = []
    for team in teams:
        for profile in DEGRADED:
            central = outcome.get((team, profile, "central"), ("unclear", ""))[0]
            gossip_time, gossip_data = outcome.get((team, profile, "gossip_1s"), ("unclear", "unclear"))
            met = central == "faster" and gossip_time != "slower" and gossip_data == "less"
            degraded.append((team, profile, central, gossip_time, gossip_data, met))
    safe = contacts == 0
    reliable = all(r[4] for r in reliability)
    better = sum(d[5] for d in degraded)
    met = safe and reliable and better >= 3
    lines += [
        "",
        "## Pre-registered criterion",
        "",
        "1. Safety: no robot-robot or robot-structure contact in any ORBİS run.",
        "2. Reliability: in every condition, ORBİS completes at least 80% of the runs that were possible.",
        "3. Degraded networks: in at least 3 of the 4 constrained/contested conditions, ORBİS is clearly",
        "   faster than the central coordinator, not clearly slower than 1 s gossip, and sends clearly",
        "   less data than 1 s gossip.",
        "",
        f"Safety: {contacts} contacts in {len(orbis_rows)} ORBİS runs ({'met' if safe else 'not met'}).",
        "",
        "| Team | Profile | Completed of possible | Met |",
        "| ---: | --- | ---: | --- |",
        *[f"| {t} | {p} | {d}/{n} | {'yes' if ok else 'no'} |" for t, p, d, n, ok in reliability],
        "",
        f"Reliability {'met' if reliable else 'not met'}.",
        "",
        "| Team | Profile | vs central (time) | vs gossip_1s (time) | vs gossip_1s (data) | Met |",
        "| ---: | --- | --- | --- | --- | --- |",
        *[f"| {t} | {p} | {c} | {g} | {d} | {'yes' if ok else 'no'} |" for t, p, c, g, d, ok in degraded],
        "",
        f"Degraded-network conditions met: {better} of {len(degraded)}.",
        "",
        f"**Criterion {'met' if met else 'not met'}.**",
        "",
    ]
    # Secondary criterion (docs/phase6_protocol.md), written after development, before held-out.
    secondary = []
    for team in teams:
        for profile in PROFILES:
            mine = cell.get((team, profile, ORBIS))
            if not mine:
                continue
            less = all(
                (team, profile, g) in cell and verdict(paired_ratio(by_rate(mine), by_rate(cell[(team, profile, g)])), "less", "more") == "less"
                for g in ("gossip_1s", "gossip_3s"))
            done, _ = completion_rate(mine)
            best = max(completion_rate(cell[(team, profile, q)])[0] for q in policies if (team, profile, q) in cell)
            secondary.append((team, profile, less, done, best, less and done >= best - 1))
    lines += [
        "## Secondary criterion",
        "",
        "In every condition: clearly less data per robot per minute than both gossip policies, and",
        "completed runs no fewer than the best policy's, less one.",
        "",
        "| Team | Profile | Less data than both gossip | ORBİS completed | Best completed | Met |",
        "| ---: | --- | --- | ---: | ---: | --- |",
        *[f"| {t} | {p} | {'yes' if l else 'no'} | {d} | {b} | {'yes' if ok else 'no'} |" for t, p, l, d, b, ok in secondary],
        "",
        f"**Secondary criterion {'met' if secondary and all(x[5] for x in secondary) else 'not met'}.**",
        "",
    ]
    args.out.write_text("\n".join(lines))
    print("\n".join(lines[-22:]))


if __name__ == "__main__":
    main()
