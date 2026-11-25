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
    if not args.no_render:
        contact_sheet(args.out)


SHEET = (
    ("end_module_face", "Magnetic ring, gripper stowed in the open centre"),
    ("end_module_gripper_out", "Gripper out, folding fingers open"),
    ("section_stowed", "Half section: fingers folded flat inside the bore"),
    ("section_out", "Half section: carriage out 60 mm, fingers open"),
    ("unfold_sequence", "Stowed, pushed out and unfolding, open"),
    ("gripper_closeup", "Two-finger parallel gripper, 40 mm folding fingers"),
    ("robot_reaching", "Whole arm: one foot latched, gripper reaching"),
    ("robot_standing", "Whole arm: both feet latched on floor discs"),
)


def contact_sheet(out: Path) -> None:
    """All previews on one labelled page: overview.jpg."""
    from PIL import Image, ImageDraw, ImageFont

    tile_w, tile_h, label_h, cols = 700, 525, 44, 2
    rows = (len(SHEET) + cols - 1) // cols
    sheet = Image.new("RGB", (cols * tile_w, rows * (tile_h + label_h)), (24, 26, 30))
    draw = ImageDraw.Draw(sheet)
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", 22)
    except OSError:
        font = ImageFont.load_default()
    for k, (name, label) in enumerate(SHEET):
        x, y = (k % cols) * tile_w, (k // cols) * (tile_h + label_h)
        sheet.paste(Image.open(out / f"{name}.jpg").resize((tile_w, tile_h)), (x, y))
        draw.text((x + 16, y + tile_h + 10), label, fill=(225, 228, 235), font=font)
    sheet.save(out / "overview.jpg", quality=90)


if __name__ == "__main__":
    main()
