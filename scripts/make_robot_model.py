"""Assemble the ORBİS walking arm from its parts: STL files, a Blender file and preview renders.

Usage:
  blender -b -P scripts/station_assets.py -- assets/station     # rebuild the parts first
  uv run python scripts/make_robot_model.py [--out assets/station/robot] [--no-render]

The arm poses come from the simulator's own kinematics (src/orbis_dca/station/kinematics.py),
so the assembled model is the arm the simulation moves. Needs Blender on the path.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

from orbis_dca.station.kinematics import Pose, configure, forward, frame, part_poses, quaternion  # noqa: E402

UP = np.array([0.0, 0.0, 1.0])


def arm_pose(free_sole: np.ndarray) -> list[list[float]]:
    """Part poses with foot A latched at the origin (face down on the floor) and foot B's sole
    at `free_sole`, also facing down."""
    base = Pose(frame(UP, np.array([1.0, 0.0, 0.0])), np.zeros(3))
    config = configure("a", base, free_sole, UP)
    if config is None:
        raise ValueError(f"foot B cannot reach {free_sole}")
    base, q = config
    bodies, sole_b = forward(q, base)
    return [[*p.p.tolist(), *quaternion(p.R).tolist()] for p in part_poses(bodies, sole_b)]


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, default=ROOT / "assets" / "station" / "robot")
    parser.add_argument("--no-render", action="store_true")
    args = parser.parse_args()
    spec = {
        # Both feet latched on floor discs one 0.5 m grid step apart.
        "standing": arm_pose(np.array([0.5, 0.0, 0.0])),
        # Foot B lifted 0.3 m over the next disc with its gripper out, as when picking up a unit.
        "reaching": arm_pose(np.array([0.55, 0.0, 0.30])),
        "render": not args.no_render,
    }
    args.out.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as work:
        poses = Path(work) / "poses.json"
        poses.write_text(json.dumps(spec))
        subprocess.run(
            ["blender", "-b", "-P", str(ROOT / "scripts" / "blender_robot.py"), "--", str(poses), str(args.out)],
            check=True,
        )


if __name__ == "__main__":
    main()
