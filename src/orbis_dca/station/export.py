"""Record a station run as a trajectory file for Blender (scripts/blender_station.py)."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from .kinematics import part_poses, quaternion
from .run import StationResult, run_station
from .world import StationWorld

TASK_TEXT = {
    "inspect": "inspecting site {n}",
    "prep": "preparing site {n}",
    "carry": "carrying unit {n}",
    "relay": "waiting to relay unit {n}",
    "hold": "holding unit {n} in place",
    "fasten": "fastening unit {n}",
    "verify": "verifying site {n}",
}


def _pose(pose) -> list[float]:
    return [round(float(v), 4) for v in (*pose.p, *quaternion(pose.R))]


class TrajectoryRecorder:
    """Samples the world at the video frame rate and builds the trajectory dictionary."""

    def __init__(self, fps: int = 30, speed: float = 8.0) -> None:
        self.fps = fps
        self.speed = speed
        self.frame_dt = speed / fps
        self.next_t = 0.0
        self.frames: list[dict] = []
        self.scene: dict | None = None
        self.robots: list[dict] = []
        self.ext: dict = {}

    def __call__(self, world: StationWorld, policies: list) -> None:
        if self.scene is None:
            self.scene = world.layout.to_dict()
            self.robots = [{"id": arm.name, "label": f"R{arm.index + 1}"} for arm in world.arms]
        while world.t + 1e-9 >= self.next_t:
            self.frames.append(self._frame(world, policies))
            self.next_t += self.frame_dt

    def _frame(self, world: StationWorld, policies: list) -> dict:
        robots = []
        for arm, policy in zip(world.arms, policies):
            bodies, sole_b = arm.kinematics()
            tools = []
            for foot in "ab":
                working = arm.latched[foot] is None and (
                    arm.holding[foot] is not None
                    or (arm.prim is not None and arm.prim.kind in ("op", "hold") and arm.prim.foot == foot)
                )
                key = (arm.index, foot)
                ext = self.ext.get(key, 0.0)
                step = self.frame_dt * 2.0
                ext = min(1.0, ext + step) if working else max(0.0, ext - step)
                self.ext[key] = ext
                tools.append([arm.tools[foot], round(ext, 2)])
            if not arm.alive:
                state = "failed"
            elif policy.task is None:
                state = "idle"
            else:
                state = policy.task[0]
            robots.append({"parts": [_pose(p) for p in part_poses(bodies, sole_b)], "tools": tools, "state": state})
        return {
            "t": round(world.t, 2),
            "robots": robots,
            "units": [_pose(u.pose) for u in world.units],
            "slots": list(world.slots),
            "sites": [s.label() for s in world.sites],
            "caption": self._caption(world, policies),
        }

    def _caption(self, world: StationWorld, policies: list) -> str:
        t = world.t
        faults = world.faults
        if world.robot_fault_at is not None and 0.0 <= t - world.robot_fault_at < 15.0:
            return f"R{faults.robot_fault[1] + 1} stopped responding. Its claims expire and teammates take its work."
        if faults.tool_fault and 0.0 <= t - faults.tool_fault[0] < 12.0:
            _, robot, foot = faults.tool_fault
            tool = world.arms[robot].tools[foot] or "tool"
            return f"R{robot + 1}'s {tool} failed. The team reassigns what needed it."
        busy = [(policy.task, arm) for arm, policy in zip(world.arms, policies) if arm.alive and policy.task]
        order = {"hold": 0, "fasten": 1, "carry": 2, "inspect": 3, "prep": 4, "verify": 5, "relay": 6}
        busy.sort(key=lambda item: order.get(item[0][0], 9))
        parts = [f"R{arm.index + 1} {self._describe(task, arm, world)}" for task, arm in busy[:3]]
        done = sum(s.verified for s in world.sites)
        return f"{done}/{len(world.sites)} sites done   " + "   ".join(parts)

    @staticmethod
    def _describe(task: tuple, arm, world: StationWorld) -> str:
        op, k = task
        n = k + 1
        holding = any(arm.holding[f] is not None for f in "ab")
        site = world.sites[k]
        holder = site.held_by is not None and site.held_by[0] == arm.index
        if op == "carry":
            return f"carrying unit {n}" if holding else f"picking up unit {n}"
        if op == "hold":
            if holder:
                return f"holding unit {n} in site {n}"
            return f"bringing unit {n} to site {n}" if holding else f"picking up unit {n} for site {n}"
        if op == "fasten":
            return f"fastening unit {n}" if site.held_by is not None else f"waiting to fasten unit {n}"
        return TASK_TEXT[op].format(n=n)

    def to_dict(self) -> dict:
        return {"scene": self.scene, "fps": self.fps, "speed": self.speed, "robots": self.robots, "frames": self.frames}


def record_station(team: int, profile: str, policy: str, seed: int, out: Path, fps: int = 30,
                   speed: float = 8.0) -> StationResult:
    recorder = TrajectoryRecorder(fps, speed)
    result = run_station(team, profile, policy, seed, record=recorder)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(recorder.to_dict(), separators=(",", ":")))
    return result


def _check(data: dict) -> None:  # pragma: no cover - debugging helper
    assert np.isfinite([v for f in data["frames"] for r in f["robots"] for p in r["parts"] for v in p]).all()
