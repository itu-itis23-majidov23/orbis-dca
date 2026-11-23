#!/usr/bin/env python3
"""Paired comparison of the DCA policies against the strongest baseline in each cell.

Ratios below 1 favor the DCA policy. Each ratio is a geometric mean over matched seeds
with a 95% bootstrap interval. A difference is called only if the interval excludes 1.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

TARGETS = {"dca": "Joint policy", "dca_no_reposition": "Message-value only"}
GOSSIP = ("event_gossip_1s", "event_gossip", "event_gossip_4s")


def load(paths: list[Path]) -> list[dict]:
    rows: list[dict] = []
    for path in paths:
        rows += json.loads(path.read_text())["runs"]
    return rows


def paired_ratio(target: dict, base: dict, key: str, rng) -> tuple[float, float, float]:
    seeds = sorted(set(target) & set(base))
    logs = np.log([target[s][key] / base[s][key] for s in seeds])
    samples = rng.choice(logs, size=(4000, logs.size), replace=True).mean(axis=1)
    return (
        float(np.exp(logs.mean())),
        float(np.exp(np.percentile(samples, 2.5))),
        float(np.exp(np.percentile(samples, 97.5))),
    )


def verdict(ratio: tuple[float, float, float], better: str, worse: str) -> str:
    if ratio[2] < 1.0:
        return better
    if ratio[1] > 1.0:
        return worse
    return "unclear"


def fmt(ratio: tuple[float, float, float]) -> str:
    return f"{ratio[0]:.2f} [{ratio[1]:.2f}, {ratio[2]:.2f}]"


def mean(group: dict, key: str) -> float:
    return float(np.mean([row[key] for row in group.values()]))


def build_report(rows: list[dict]) -> str:
    rng = np.random.default_rng(0)
    cells: dict[tuple[str, int], dict[str, dict[int, dict]]] = {}
    for row in rows:
        cells.setdefault((row["profile"], row["team"]), {}).setdefault(row["policy"], {})[
            row["seed"]
        ] = row

    lines = [
        "# Phase 2 held-out comparison",
        "",
        "Ratios are policy divided by baseline, so values below 1 favor the policy.",
        "Brackets are 95% bootstrap intervals over matched seeds.",
        "Failed missions count at the 900 s time limit.",
        "",
    ]
    tally: dict[str, dict[str, int]] = {}

    for target, title in TARGETS.items():
        lines += [
            f"## {title} vs the fastest baseline in each cell",
            "",
            "| Network | Robots | Seeds | Success | Fastest baseline | Baseline time (s) | Policy time (s) | Time ratio | Data ratio | Result |",
            "| --- | ---: | ---: | ---: | --- | ---: | ---: | --- | --- | --- |",
        ]
        counts = {"faster": 0, "slower": 0, "unclear_time": 0, "less_data": 0, "more_data": 0, "unclear_data": 0, "cells": 0}
        for (profile, team), policies in sorted(cells.items()):
            if target not in policies:
                continue
            baselines = {p: g for p, g in policies.items() if p not in TARGETS}
            fastest = min(baselines, key=lambda p: mean(baselines[p], "time_censored_s"))
            time_ratio = paired_ratio(policies[target], baselines[fastest], "time_censored_s", rng)
            data_ratio = paired_ratio(policies[target], baselines[fastest], "kB_per_agent", rng)
            time_call = verdict(time_ratio, "faster", "slower")
            data_call = verdict(data_ratio, "less data", "more data")
            counts["cells"] += 1
            counts[time_call if time_call != "unclear" else "unclear_time"] += 1
            counts[{"less data": "less_data", "more data": "more_data", "unclear": "unclear_data"}[data_call]] += 1
            lines.append(
                f"| {profile} | {team} | {len(policies[target])} | {mean(policies[target], 'success'):.0%} "
                f"| {fastest} | {mean(baselines[fastest], 'time_censored_s'):.1f} "
                f"| {mean(policies[target], 'time_censored_s'):.1f} | {fmt(time_ratio)} | {fmt(data_ratio)} "
                f"| {time_call}, {data_call} |"
            )
        tally[title] = counts
        lines.append("")

    lines += [
        "## Effect of repositioning (joint policy vs message-value only)",
        "",
        "| Network | Robots | Time ratio | Data ratio | Result |",
        "| --- | ---: | --- | --- | --- |",
    ]
    for (profile, team), policies in sorted(cells.items()):
        if "dca" in policies and "dca_no_reposition" in policies:
            time_ratio = paired_ratio(policies["dca"], policies["dca_no_reposition"], "time_censored_s", rng)
            data_ratio = paired_ratio(policies["dca"], policies["dca_no_reposition"], "kB_per_agent", rng)
            lines.append(
                f"| {profile} | {team} | {fmt(time_ratio)} | {fmt(data_ratio)} "
                f"| {verdict(time_ratio, 'faster', 'slower')}, {verdict(data_ratio, 'less data', 'more data')} |"
            )

    lines += [
        "",
        "## Joint policy vs the fastest event-triggered gossip variant",
        "",
        "Auction is often fastest but sends several times more data, so gossip is the closer",
        "comparison for communication efficiency.",
        "",
        "| Network | Robots | Gossip variant | Time ratio | Data ratio | Result |",
        "| --- | ---: | --- | --- | --- | --- |",
    ]
    gossip_counts = {"faster": 0, "slower": 0, "unclear": 0, "less data": 0, "more data": 0, "unclear data": 0}
    beaten_on_both = 0
    for (profile, team), policies in sorted(cells.items()):
        if "dca" not in policies:
            continue
        variants = {p: policies[p] for p in GOSSIP if p in policies}
        gossip = min(variants, key=lambda p: mean(variants[p], "time_censored_s"))
        time_ratio = paired_ratio(policies["dca"], variants[gossip], "time_censored_s", rng)
        data_ratio = paired_ratio(policies["dca"], variants[gossip], "kB_per_agent", rng)
        time_call = verdict(time_ratio, "faster", "slower")
        data_call = verdict(data_ratio, "less data", "more data")
        gossip_counts[time_call] += 1
        gossip_counts["unclear data" if data_call == "unclear" else data_call] += 1
        lines.append(
            f"| {profile} | {team} | {gossip} | {fmt(time_ratio)} | {fmt(data_ratio)} | {time_call}, {data_call} |"
        )
        for name, group in policies.items():
            if name in TARGETS:
                continue
            slower = paired_ratio(policies["dca"], group, "time_censored_s", rng)[1] > 1.0
            heavier = paired_ratio(policies["dca"], group, "kB_per_agent", rng)[1] > 1.0
            beaten_on_both += int(slower and heavier)

    lines += [
        "",
        "## Collisions by team size",
        "",
        "Each cell is the share of runs with any collision, then mean robot and structure",
        "collisions per run.",
        "",
    ]
    collision_teams = sorted({row["team"] for row in rows})
    lines += [
        "| Policy | " + " | ".join(f"{t} robots" for t in collision_teams) + " |",
        "| --- | " + " | ".join("---" for _ in collision_teams) + " |",
    ]
    for policy in sorted({row["policy"] for row in rows}):
        entries = []
        for team in collision_teams:
            group = [r for r in rows if r["policy"] == policy and r["team"] == team]
            any_hit = np.mean([r["robot_collisions"] + r["structure_collisions"] > 0 for r in group])
            entries.append(
                f"{any_hit:.0%}, {np.mean([r['robot_collisions'] for r in group]):.2f} / "
                f"{np.mean([r['structure_collisions'] for r in group]):.2f}"
            )
        lines.append(f"| {policy} | " + " | ".join(entries) + " |")

    lines += [
        "",
        "## Safety by policy, all cells",
        "",
        "| Policy | Runs | Success | Unsafe contact (s per run) | Robot collisions per run | Structure collisions per run |",
        "| --- | ---: | ---: | ---: | ---: | ---: |",
    ]
    by_policy: dict[str, list[dict]] = {}
    for row in rows:
        by_policy.setdefault(row["policy"], []).append(row)
    for policy, group in sorted(by_policy.items()):
        lines.append(
            f"| {policy} | {len(group)} | {np.mean([r['success'] for r in group]):.1%} "
            f"| {np.mean([r['unsafe_contact_s'] for r in group]):.2f} "
            f"| {np.mean([r['robot_collisions'] for r in group]):.2f} "
            f"| {np.mean([r['structure_collisions'] for r in group]):.2f} |"
        )

    teams = sorted({row["team"] for row in rows})
    lines += [
        "",
        "## Mean policy compute per robot per step (microseconds)",
        "",
        "Measured while experiments shared the CPU, so treat these as rough.",
        "",
        "| Policy | " + " | ".join(str(t) for t in teams) + " |",
        "| --- | " + " | ".join("---:" for _ in teams) + " |",
    ]
    for policy, group in sorted(by_policy.items()):
        values = [
            np.mean([r["act_us_mean"] for r in group if r["team"] == team]) if any(r["team"] == team for r in group) else float("nan")
            for team in teams
        ]
        lines.append(f"| {policy} | " + " | ".join(f"{v:.0f}" for v in values) + " |")

    lines += ["", "## Tally against the fastest baseline", ""]
    for title, counts in tally.items():
        lines.append(
            f"- **{title}** across {counts['cells']} cells: time {counts['faster']} faster, "
            f"{counts['slower']} slower, {counts['unclear_time']} unclear; data {counts['less_data']} less, "
            f"{counts['more_data']} more, {counts['unclear_data']} unclear."
        )
    lines.append(
        f"- **Joint policy vs fastest gossip variant**: time {gossip_counts['faster']} faster, "
        f"{gossip_counts['slower']} slower, {gossip_counts['unclear']} unclear; data "
        f"{gossip_counts['less data']} less, {gossip_counts['more data']} more, "
        f"{gossip_counts['unclear data']} unclear."
    )
    lines.append(
        f"- **Baseline-cell pairs where a baseline was clearly better on both time and data**: {beaten_on_both}."
    )
    return "\n".join(lines) + "\n"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inputs", nargs="+", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    report = build_report(load(args.inputs))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(report)
    print(report[report.index("## Tally"):])


if __name__ == "__main__":
    main()
