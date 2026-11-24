"""Top-down animation of a search-and-report mission."""

from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle

from ..search.mission import HORIZON_S, Brief, Truth
from ..search.run import PolicyFactory, SearchResult, run_search
from .video import VideoWriter


def render_search(
    brief: Brief, truth: Truth, seed: int, policy: PolicyFactory, out: Path, title: str
) -> SearchResult:
    record: list = []
    result = run_search(brief, truth, seed, policy, record=record)
    figure, axis = plt.subplots(figsize=(9.6, 10.8), dpi=100)
    figure.patch.set_facecolor("#0d1117")
    is_uav = np.array([n.kind == "uav" for n in brief.nodes])
    persons = truth.objects[truth.is_person]
    writer = None
    end = record[-1][0] if record else HORIZON_S
    for t, pos, alive, docked, reported in record:
        axis.clear()
        axis.set_facecolor("#0d1117")
        for x, y, r in truth.zones:
            axis.add_patch(Circle((x, y), r, color="#ff5d5d", alpha=0.13, lw=0))
        for trail in brief.trails:
            axis.plot(*trail.points.T, color="#6e7681", lw=1.2)
        for x0, y0, x1, y1 in brief.ridges:
            axis.plot([x0, x1], [y0, y1], color="#8b6d4a", lw=2.5)
        axis.scatter(*brief.cell_centers.T, s=3, color="#30363d")
        found = np.isfinite(reported[truth.is_person])
        axis.scatter(*persons[~found].T, s=22, marker="x", color="#d29922")
        axis.scatter(*persons[found].T, s=40, marker="o", color="#3fb950")
        axis.scatter(*brief.cc, s=160, marker="*", color="#f0f6fc")
        flying = alive & is_uav & (docked < 0)
        axis.scatter(*pos[flying].T, s=16, color="#58a6ff")
        axis.scatter(*pos[alive & ~is_uav].T, s=70, marker="s", color="#bc8cff")
        x0, y0, x1, y1 = brief.bounds
        axis.set_xlim(x0, x1)
        axis.set_ylim(y0, y1)
        axis.set_aspect("equal")
        axis.axis("off")
        axis.set_title(
            f"{title}\nt = {t / 60:5.1f} min   reported {int(found.sum())}/{brief.persons}",
            color="#f0f6fc",
            fontsize=14,
        )
        axis.text(
            0.01, 0.995,
            "Simulation. Red: hidden dead zones (unknown to robots). Purple: UGVs. Blue: UAVs.\n"
            "Green: reported person. Yellow: not yet reported. Star: command center.",
            transform=axis.transAxes, color="#8b949e", fontsize=9, va="top",
        )
        figure.canvas.draw()
        frame = np.asarray(figure.canvas.buffer_rgba())[..., :3]
        if writer is None:
            writer = VideoWriter(out, frame.shape[1], frame.shape[0], fps=20)
        writer.write(frame)
        if t >= end:
            break
    if writer is not None:
        writer.close()
    plt.close(figure)
    return result
