"""MuJoCo backend for the assembly missions.

Robots become rigid spheres with three force-limited thrust axes, in zero gravity, that
collide with each other and with the structure. Policies are unchanged: they still send a
velocity command each step, and a thrust controller tracks it within the same acceleration
limit as the point-mass model. Everything else (tasks, radio, safety accounting) is shared
with `World`, so results are directly comparable.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

try:
    import mujoco
except ImportError as error:  # pragma: no cover - exercised only without the extra
    raise ImportError("MuJoCo support needs the viz extra: uv sync --extra viz") from error

from ..scenario import Scenario
from ..world import Action, World

ROLE_COLORS = {
    "transport": "0.95 0.62 0.15 1",
    "manipulate": "0.25 0.55 0.95 1",
    "inspect": "0.35 0.85 0.45 1",
}
MASS_KG = 10.0
SUBSTEP_S = 0.01
TRACKING_S = 0.05  # time constant of the velocity-tracking thrust controller


def _color(capabilities: tuple[str, ...]) -> str:
    for capability in ("transport", "manipulate", "inspect"):
        if capability in capabilities:
            return ROLE_COLORS[capability]
    return "0.8 0.8 0.8 1"


def build_model_xml(scenario: Scenario) -> str:
    parts = [
        '<mujoco model="orbis">',
        f'<option timestep="{SUBSTEP_S}" gravity="0 0 0" integrator="implicitfast"/>',
        '<visual><global offwidth="1920" offheight="1080"/><quality shadowsize="4096"/>'
        '<headlight ambient="0.25 0.25 0.3" diffuse="0.5 0.5 0.5"/></visual>',
        "<asset>",
        '<texture name="sky" type="skybox" builtin="gradient" rgb1="0.02 0.03 0.08" rgb2="0 0 0" width="512" height="512"/>',
        '<material name="truss" rgba="0.72 0.74 0.78 1" specular="0.6" shininess="0.6"/>',
        "</asset>",
        "<worldbody>",
        '<light directional="true" pos="0 0 40" dir="-0.4 -0.3 -1" diffuse="0.9 0.9 0.85" castshadow="false"/>',
    ]
    for k, box in enumerate(scenario.boxes):
        lo, hi = np.array(box.lo), np.array(box.hi)
        center, half = (lo + hi) / 2.0, (hi - lo) / 2.0
        parts.append(
            f'<geom name="structure{k}" type="box" pos="{center[0]:.3f} {center[1]:.3f} {center[2]:.3f}" '
            f'size="{half[0]:.3f} {half[1]:.3f} {half[2]:.3f}" material="truss"/>'
        )
    for i, robot in enumerate(scenario.robots):
        x, y, z = robot.start
        parts += [
            f'<body name="robot{i}" pos="{x:.3f} {y:.3f} {z:.3f}">',
            *(
                f'<joint name="robot{i}_{axis}" type="slide" axis="{vector}" damping="0"/>'
                for axis, vector in (("x", "1 0 0"), ("y", "0 1 0"), ("z", "0 0 1"))
            ),
            f'<geom type="sphere" size="{robot.radius}" mass="{MASS_KG}" rgba="{_color(robot.capabilities)}"/>',
            "</body>",
        ]
    for k, component in enumerate(scenario.components):
        x, y, z = scenario.task(component.carry_task).location
        parts.append(
            f'<body name="component{k}" mocap="true" pos="{x:.3f} {y:.3f} {z:.3f}">'
            '<geom type="box" size="0.45 0.45 0.12" rgba="0.95 0.85 0.3 1" contype="0" conaffinity="0"/></body>'
        )
    parts.append("</worldbody><actuator>")
    limit = MASS_KG * max(r.max_accel for r in scenario.robots)
    for i in range(len(scenario.robots)):
        for axis in "xyz":
            parts.append(
                f'<motor joint="robot{i}_{axis}" gear="1" ctrllimited="true" ctrlrange="{-limit} {limit}"/>'
            )
    parts.append("</actuator></mujoco>")
    return "\n".join(parts)


@dataclass
class MujocoWorld(World):
    physical_contacts: int = field(init=False, default=0)

    def __post_init__(self) -> None:
        super().__post_init__()
        self.model = mujoco.MjModel.from_xml_string(build_model_xml(self.scenario))
        self.data = mujoco.MjData(self.model)
        self._order = [r.id for r in self.scenario.robots]
        self._starts = np.array([r.start for r in self.scenario.robots], dtype=float)
        self._accel = np.array([r.max_accel for r in self.scenario.robots])
        self._speed = np.array([r.max_speed for r in self.scenario.robots])
        self._robot_geoms = {
            int(self.model.body_geomadr[self.model.body(f"robot{i}").id]) for i in range(len(self._order))
        }
        self._touching: set[tuple[int, int]] = set()
        mujoco.mj_forward(self.model, self.data)

    def _integrate(self, dt: float, actions: dict[str, Action]) -> None:
        count = len(self._order)
        # Disturbances change self.vel between steps; carry them into the physics state.
        self.data.qpos[: 3 * count] = (np.array([self.pos[r] for r in self._order]) - self._starts).ravel()
        self.data.qvel[: 3 * count] = np.array([self.vel[r] for r in self._order]).ravel()
        commands = np.zeros((count, 3))
        for i, rid in enumerate(self._order):
            if rid in actions:
                command = np.asarray(actions[rid].cmd_vel, dtype=float)
                speed = np.linalg.norm(command)
                commands[i] = command * min(1.0, self._speed[i] / speed) if speed > 0 else command
        for _ in range(int(round(dt / SUBSTEP_S))):
            velocity = self.data.qvel[: 3 * count].reshape(count, 3)
            wanted = (commands - velocity) / TRACKING_S
            size = np.linalg.norm(wanted, axis=1, keepdims=True)
            wanted = wanted * np.minimum(1.0, self._accel[:, None] / np.maximum(size, 1e-9))
            self.data.ctrl[: 3 * count] = (MASS_KG * wanted).ravel()
            mujoco.mj_step(self.model, self.data)
            self._count_contacts()
        positions = self.data.qpos[: 3 * count].reshape(count, 3) + self._starts
        velocities = self.data.qvel[: 3 * count].reshape(count, 3)
        for i, rid in enumerate(self._order):
            self.pos[rid] = positions[i].copy()
            self.vel[rid] = velocities[i].copy()
        self._place_components()

    def _count_contacts(self) -> None:
        touching = set()
        for k in range(self.data.ncon):
            contact = self.data.contact[k]
            pair = tuple(sorted((int(contact.geom1), int(contact.geom2))))
            if pair[0] in self._robot_geoms or pair[1] in self._robot_geoms:
                touching.add(pair)
        self.physical_contacts += len(touching - self._touching)
        self._touching = touching

    def _place_components(self) -> None:
        for k, component in enumerate(self.scenario.components):
            holder = self.holder[component.id]
            if holder is not None:
                position = self.pos[holder] + np.array([0.0, 0.0, -0.5])
            elif component.release_after in self.done_at:
                position = np.array(self.scenario.site_of(component.id)) + np.array([0.0, 0.0, -0.5])
            else:
                continue
            self.data.mocap_pos[k] = position
