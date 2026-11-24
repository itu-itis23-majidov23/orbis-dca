"""Paired analysis of the Phase 3 held-out runs, following docs/phase3_protocol.md.

Usage: analyze_phase3.py <results.json>... --out <comparison.md>
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

CLASSES = {
    "neither": ("fixed_forward", "fixed_forward_slow", "fixed_linked"),
    "comm-only": ("comm_forward", "comm_linked"),
    "motion-only": ("motion", "motion_slow"),
    "scripted relay": ("scripted_relay",),
    "CBBA": ("cbba",),
}
PROFILES = ("clear", "dead_zone", "multi_zone", "harsh")
DEAD_ZONE_PROFILES = ("dead_zone", "multi_zone", "harsh")
RNG = np.random.default_rng(0)


def load(paths: list[Path]) -> list[dict]:
    rows = []
    for path in paths:
        rows += json.loads(path.read_text())["runs"]
    return rows


def paired_ratio(joint: dict[int, float], other: dict[int, float]) -> tuple[float, float, float]:
    seeds = sorted(set(joint) & set(other))
    logs = np.log([max(joint[s], 1e-9) / max(other[s], 1e-9) for s in seeds])
    if logs.size < 2:
        value = float(np.exp(logs.mean()))
        return value, value, value
    samples = RNG.choice(logs, size=(4000, logs.size), replace=True).mean(axis=1)
    low, high = np.percentile(samples, [2.5, 97.5])
    return float(np.exp(logs.mean())), float(np.exp(low)), float(np.exp(high))


def verdict(ratio: tuple[float, float, float], lower: str, higher: str) -> str:
    _, low, high = ratio
    if high < 1.0:
        return lower
    if low > 1.0:
        return higher
    return "unclear"


def by_seed(rows: list[dict], key: str) -> dict[int, float]:
    return {r["seed"]: float(r[key]) for r in rows}


def fmt_ratio(ratio: tuple[float, float, float]) -> str:
    return f"{ratio[0]:.2f} [{ratio[1]:.2f}, {ratio[2]:.2f}]"


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("inputs", nargs="+", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    rows = load(args.inputs)
    teams = sorted({r["team"] for r in rows})
    cell = {}
    for r in rows:
        cell.setdefault((r["team"], r["profile"], r["policy"]), []).append(r)

    lines = ["# Phase 3 held-out comparison", ""]
    lines += [
        "Mean report time counts unreported persons at the 6-hour horizon. Ratios are joint",
        "divided by the comparison policy: the geometric mean over paired seeds, with a 95%",
        "bootstrap interval. Below 1 means the joint policy was faster or used less data.",
        "Each class is represented by its fastest variant in that condition.",
        "",
        "## Results by condition",
        "",
        "| Team | Profile | Policy | Seeds | Reported | Mean report time (min) | Latency after confirmation (min) | kB per robot | Collisions | Extra UAVs lost |",
        "| ---: | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for team in teams:
        for profile in PROFILES:
            for policy in sorted({p for (t, f, p) in cell if t == team and f == profile}):
                group = cell[(team, profile, policy)]
                latency = [r["report_latency_s"] for r in group if r["report_latency_s"] is not None]
                injected = team // 10
                lines.append(
                    f"| {team} | {profile} | {policy} | {len(group)} "
                    f"| {100 * np.mean([r['persons_reported'] / r['persons'] for r in group]):.0f}% "
                    f"| {np.mean([r['mean_report_time_s'] for r in group]) / 60:.1f} "
                    f"| {np.mean(latency) / 60 if latency else float('nan'):.1f} "
                    f"| {np.mean([r['kB_per_agent'] for r in group]):.1f} "
                    f"| {sum(r['collisions'] for r in group)} "
                    f"| {np.mean([r['uav_lost'] - injected for r in group]):.2f} |"
                )

    lines += ["", "## Joint policy against each class", ""]
    lines += [
        "| Team | Profile | Class | Fastest variant | Time ratio | Time | Data ratio | Data |",
        "| ---: | --- | --- | --- | --- | --- | --- | --- |",
    ]
    tally: dict[str, dict[str, int]] = {}
    criterion_hits = 0
    criterion_rows = []
    for team in teams:
        for profile in PROFILES:
            joint = cell.get((team, profile, "joint"))
            if not joint:
                continue
            outcome = {}
            for name, members in CLASSES.items():
                present = [m for m in members if (team, profile, m) in cell]
                if not present:
                    continue
                best = min(
                    present,
                    key=lambda m: np.mean([r["mean_report_time_s"] for r in cell[(team, profile, m)]]),
                )
                other = cell[(team, profile, best)]
                time = paired_ratio(by_seed(joint, "mean_report_time_s"), by_seed(other, "mean_report_time_s"))
                data = paired_ratio(by_seed(joint, "kB_per_agent"), by_seed(other, "kB_per_agent"))
                time_word = verdict(time, "faster", "slower")
                data_word = verdict(data, "less", "more")
                outcome[name] = (time_word, data_word)
                counts = tally.setdefault(name, {})
                counts[time_word] = counts.get(time_word, 0) + 1
                counts["data " + data_word] = counts.get("data " + data_word, 0) + 1
                lines.append(
                    f"| {team} | {profile} | {name} | {best} | {fmt_ratio(time)} | {time_word} "
                    f"| {fmt_ratio(data)} | {data_word} |"
                )
            if profile in DEAD_ZONE_PROFILES and "motion-only" in outcome and "comm-only" in outcome:
                met = (
                    outcome["motion-only"][0] == "faster"
                    and outcome["comm-only"][0] == "faster"
                    and outcome["motion-only"][1] != "more"
                )
                criterion_hits += met
                criterion_rows.append(f"| {team} | {profile} | {'yes' if met else 'no'} |")

    lines += ["", "## Tally across conditions", ""]
    for name, counts in tally.items():
        time_part = ", ".join(f"{counts.get(k, 0)} {k}" for k in ("faster", "slower", "unclear"))
        data_part = ", ".join(
            f"{counts.get('data ' + k, 0)} {k}" for k in ("less", "more", "unclear")
        )
        lines.append(f"- Joint vs {name}: time {time_part}; data {data_part}.")

    collisions = sum(r["collisions"] for r in rows)
    lines += [
        "",
        "## Pre-registered criterion",
        "",
        "Joint must be clearly faster than the best motion-only and the best communication-only",
        "variant, without clearly more data than the best motion-only variant, in at least 5 of",
        "the 9 dead-zone conditions, with no collisions.",
        "",
        "| Team | Profile | Met |",
        "| ---: | --- | --- |",
        *criterion_rows,
        "",
        f"Conditions met: {criterion_hits} of {len(criterion_rows)}. "
        f"Collisions in all held-out runs: {collisions}. "
        f"Criterion {'met' if criterion_hits >= 5 and collisions == 0 else 'not met'}.",
        "",
    ]
    args.out.write_text("\n".join(lines))
    print("\n".join(lines[-14:]))


if __name__ == "__main__":
    main()
