"""Render an assembly mission running in the MuJoCo backend."""

from __future__ import annotations

import os
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from ..physics.mujoco_world import MujocoWorld
from ..scenario import Scenario
from ..sim import PolicyFactory, RunResult, run_episode
from .video import VideoWriter

WIDTH, HEIGHT = 1280, 720


def _font(size: int) -> ImageFont.ImageFont:
    for name in ("DejaVuSans.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            continue
    return ImageFont.load_default()


def render_assembly(
    scenario: Scenario,
    seed: int,
    policy: PolicyFactory,
    out: Path,
    title: str,
    distance: float | None = None,
    every: int = 1,
) -> RunResult:
    boxes = np.array([[*b.lo, *b.hi] for b in scenario.boxes])
    center = (boxes[:, :3].min(axis=0) + boxes[:, 3:].max(axis=0)) / 2.0
    span = float(np.ptp(np.vstack((boxes[:, :3], boxes[:, 3:])), axis=0).max())
    camera = mujoco.MjvCamera()
    camera.lookat[:] = center
    camera.distance = distance or 0.85 * span + 5.0
    camera.elevation = -32.0
    font, small = _font(30), _font(22)
    state: dict = {}

    def on_step(t: float, world: MujocoWorld) -> None:
        if "renderer" not in state:
            state["renderer"] = mujoco.Renderer(world.model, HEIGHT, WIDTH)
            state["writer"] = VideoWriter(out, WIDTH, HEIGHT)
            state["step"] = 0
        state["step"] += 1
        if state["step"] % every:
            return
        camera.azimuth = 135.0 + 6.0 * t / every
        renderer = state["renderer"]
        renderer.update_scene(world.data, camera)
        image = Image.fromarray(renderer.render())
        draw = ImageDraw.Draw(image)
        done = len(world.done_at)
        draw.text((28, 22), title, font=font, fill=(235, 238, 245))
        draw.text(
            (28, 62),
            f"t = {t:5.1f} s    tasks {done}/{len(scenario.tasks)}    "
            f"collisions {world.safety.robot_collisions + world.safety.structure_collisions}",
            font=small,
            fill=(190, 198, 210),
        )
        draw.text(
            (28, HEIGHT - 44),
            "Simulation. MuJoCo rigid bodies, zero gravity, force-limited thrust. Not a real system.",
            font=small,
            fill=(150, 156, 168),
        )
        state["writer"].write(np.asarray(image))

    result = run_episode(scenario, seed, policy, world_factory=MujocoWorld, on_step=on_step)
    if "writer" in state:
        state["writer"].close()
        state["renderer"].close()
    return result


def export_trajectory(scenario: Scenario, seed: int, policy: PolicyFactory, path: Path) -> RunResult:
    """Save structure, robot, and component positions per step for rendering in Blender."""
    import json

    frames: list[dict] = []

    def on_step(t: float, world: MujocoWorld) -> None:
        frames.append(
            {
                "t": round(t, 3),
                "robots": [[round(float(v), 4) for v in world.pos[r.id]] for r in scenario.robots],
                "components": [
                    [round(float(v), 4) for v in world.data.mocap_pos[k]]
                    for k in range(len(scenario.components))
                ],
                "done": len(world.done_at),
            }
        )

    result = run_episode(scenario, seed, policy, world_factory=MujocoWorld, on_step=on_step)
    payload = {
        "title": scenario.name,
        "boxes": [[*b.lo, *b.hi] for b in scenario.boxes],
        "robots": [{"id": r.id, "capabilities": list(r.capabilities), "radius": r.radius} for r in scenario.robots],
        "tasks": len(scenario.tasks),
        "dt": scenario.dt,
        "frames": frames,
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload))
    return result
