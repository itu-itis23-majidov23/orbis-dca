"""Record a station corridor run and render it in Blender as an MP4.

Usage:
  python scripts/make_station_video.py --team 8 --profile constrained --seed 0 \
      --out media/station_8_robots.mp4 [--speed 8] [--fps 30] [--engine eevee] [--samples 32]
      [--every 1] [--keep-frames DIR]

The video replays the simulation: the arms move exactly as the simulator computed. Parts
come from assets/station (made by scripts/station_assets.py). Nothing here is hardware.
"""

from __future__ import annotations

import argparse
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

from orbis_dca.station.export import record_station  # noqa: E402


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--team", type=int, default=8)
    parser.add_argument("--profile", default="constrained")
    parser.add_argument("--policy", default="orbis")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--speed", type=float, default=8.0)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--engine", default="eevee")
    parser.add_argument("--samples", type=int, default=32)
    parser.add_argument("--every", type=int, default=1)
    parser.add_argument("--keep-frames", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()

    work = Path(tempfile.mkdtemp(prefix="station_video_"))
    frames = args.keep_frames or work / "frames"
    trajectory = work / "trajectory.json"
    result = record_station(args.team, args.profile, args.policy, args.seed, trajectory, args.fps, args.speed)
    print(f"simulated: success={result.success} time={result.completion_time_s} s "
          f"collisions={result.robot_collisions} wall contacts={result.structure_contacts}", flush=True)
    subprocess.run(
        ["blender", "-b", "-P", str(ROOT / "scripts" / "blender_station.py"), "--", str(trajectory), str(frames),
         "--engine", args.engine, "--samples", str(args.samples), "--every", str(args.every)],
        check=True, stdout=subprocess.DEVNULL,
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run(
        ["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(args.fps // args.every),
         "-i", str(frames / "frame_%04d.png"), "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "21",
         "-movflags", "+faststart", str(args.out)],
        check=True,
    )
    shutil.rmtree(work, ignore_errors=True)
    print(f"wrote {args.out}", flush=True)


if __name__ == "__main__":
    main()
