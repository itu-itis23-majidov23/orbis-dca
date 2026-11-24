"""Render the Phase 5 demonstration videos into media/.

Usage: MUJOCO_GL=egl python scripts/make_media.py [--quick]

All videos replay simulations. They show what the code does, not a real system.
"""

from __future__ import annotations

import argparse
import shutil
import subprocess
import tempfile
from pathlib import Path

from orbis_dca import build_scenario
from orbis_dca.experiments import POLICIES
from orbis_dca.scaled import scaled_scenario
from orbis_dca.search import SEARCH_POLICIES, build_search_mission
from orbis_dca.viz.assembly_video import export_trajectory, render_assembly
from orbis_dca.viz.search_video import render_search

MEDIA = Path(__file__).resolve().parent.parent / "media"
BLENDER_SCRIPT = Path(__file__).resolve().parent / "blender_assembly.py"


def blender_video(trajectory: Path, out: Path, every: int, samples: int) -> None:
    with tempfile.TemporaryDirectory() as frames:
        subprocess.run(
            ["blender", "-b", "-P", str(BLENDER_SCRIPT), "--", str(trajectory), frames,
             "--every", str(every), "--samples", str(samples)],
            check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
        subprocess.run(
            ["ffmpeg", "-y", "-loglevel", "error", "-framerate", "30", "-i", f"{frames}/frame_%04d.png",
             "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "22", "-movflags", "+faststart", str(out)],
            check=True,
        )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--quick", action="store_true", help="small renders for checking the pipeline")
    args = parser.parse_args()
    MEDIA.mkdir(exist_ok=True)
    team = 6 if args.quick else 18

    result = render_assembly(
        build_scenario("degraded"), 0, POLICIES["dca"], MEDIA / "assembly_3_robots_mujoco.mp4",
        "ORBİS-DCA: 3 robots, degraded network",
    )
    print("3-robot assembly:", result.success, result.completion_time_s, "s")

    scaled = scaled_scenario(team, "constrained", layout_seed=0)
    result = render_assembly(
        scaled, 0, POLICIES["dca"], MEDIA / f"assembly_{team}_robots_mujoco.mp4",
        f"ORBİS-DCA: {team} robots, constrained network", every=2,
    )
    print(f"{team}-robot assembly:", result.success, result.completion_time_s, "s")

    if shutil.which("blender"):
        trajectory = MEDIA / f"assembly_{team}_robots.json"
        export_trajectory(scaled, 0, POLICIES["dca"], trajectory)
        blender_video(trajectory, MEDIA / f"assembly_{team}_robots_blender.mp4",
                      every=6 if args.quick else 2, samples=8 if args.quick else 16)
        trajectory.unlink()
        print("Blender render done")

    for robots, profile in ((10, "dead_zone"), (50, "multi_zone")):
        if args.quick and robots > 10:
            continue
        brief, truth = build_search_mission(robots, profile, 0)
        result = render_search(
            brief, truth, 0, SEARCH_POLICIES["joint"],
            MEDIA / f"search_{robots}_robots_{profile}.mp4",
            f"Joint adaptation: {robots} robots, {profile.replace('_', ' ')}",
        )
        print(f"search {robots}:", result.persons_reported, "of", result.persons, "reported")


if __name__ == "__main__":
    main()
