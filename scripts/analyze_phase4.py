"""Summarize the Phase 4 sensing-noise runs, following docs/phase4_protocol.md.

Usage: analyze_phase4.py <results.json>... --out <comparison.md>
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

LEVELS = ("none", "low", "medium", "high")
BASES = ("dca", "event_gossip_1s", "auction")
RNG = np.random.default_rng(0)


def paired_ratio(a: dict, b: dict) -> tuple[float, float, float]:
    seeds = sorted(set(a) & set(b))
    logs = np.log([a[s] / b[s] for s in seeds])
    samples = RNG.choice(logs, size=(4000, logs.size), replace=True).mean(axis=1)
    low, high = np.percentile(samples, [2.5, 97.5])
    return float(np.exp(logs.mean())), float(np.exp(low)), float(np.exp(high))


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("inputs", nargs="+", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    rows = []
    for path in args.inputs:
        rows += json.loads(path.read_text())["runs"]
    groups: dict[tuple, list[dict]] = {}
    for r in rows:
        groups.setdefault((r.get("noise", "none"), r["policy"]), []).append(r)

    lines = [
        "# Phase 4 sensing-noise comparison",
        "",
        "Pooled over teams of 12 and 30 robots, `constrained` and `contested` profiles, and",
        "seeds 400-404 (20 runs per row). Collisions count robot-robot plus robot-structure.",
        "",
        "| Noise | Policy | Runs | Completed | Runs with a collision | Collisions per run | Mean time (s) | Unsafe contact (s/run) |",
        "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for level in LEVELS:
        for base in BASES:
            for policy in (base, base + "_robust"):
                group = groups.get((level, policy))
                if not group:
                    continue
                hits = [r["robot_collisions"] + r["structure_collisions"] for r in group]
                lines.append(
                    f"| {level} | {policy} | {len(group)} | {sum(r['success'] for r in group)} "
                    f"| {sum(h > 0 for h in hits)} | {np.mean(hits):.2f} "
                    f"| {np.mean([r['time_censored_s'] for r in group]):.0f} "
                    f"| {np.mean([r['unsafe_contact_s'] for r in group]):.1f} |"
                )

    lines += [
        "",
        "## Cost of the margins",
        "",
        "Completion time of each robust policy divided by the same policy without margins at the",
        "same noise level, paired by team, profile, and seed (geometric mean, 95% bootstrap interval).",
        "",
        "| Noise | Policy | Time ratio |",
        "| --- | --- | --- |",
    ]
    for level in LEVELS[1:]:
        for base in BASES:
            plain = groups.get((level, base))
            robust = groups.get((level, base + "_robust"))
            if not plain or not robust:
                continue
            key = lambda r: (r["team"], r["profile"], r["seed"])  # noqa: E731
            ratio = paired_ratio(
                {key(r): r["time_censored_s"] for r in robust},
                {key(r): r["time_censored_s"] for r in plain},
            )
            lines.append(f"| {level} | {base} | {ratio[0]:.2f} [{ratio[1]:.2f}, {ratio[2]:.2f}] |")

    robust_runs = [r for r in rows if r["policy"].endswith("_robust")]
    robust_hits = sum(r["robot_collisions"] + r["structure_collisions"] for r in robust_runs)
    plain_noisy = [r for r in rows if not r["policy"].endswith("_robust") and r.get("noise", "none") != "none"]
    plain_hits = sum(r["robot_collisions"] + r["structure_collisions"] for r in plain_noisy)
    lines += [
        "",
        "## Criterion",
        "",
        f"Robust runs: {len(robust_runs)}, collisions: {robust_hits}. "
        f"Runs without margins under noise: {len(plain_noisy)}, collisions: {plain_hits}. "
        f"Criterion {'met' if robust_hits == 0 and robust_runs else 'not met'}.",
        "",
    ]
    args.out.write_text("\n".join(lines))
    print("\n".join(lines))


if __name__ == "__main__":
    main()
