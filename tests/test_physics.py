import pytest

mujoco = pytest.importorskip("mujoco")

from orbis_dca import build_scenario  # noqa: E402
from orbis_dca.experiments import POLICIES  # noqa: E402
from orbis_dca.physics.mujoco_world import MujocoWorld, build_model_xml  # noqa: E402
from orbis_dca.scaled import scaled_scenario  # noqa: E402
from orbis_dca.sim import run_episode  # noqa: E402


def test_model_has_three_thrust_axes_per_robot():
    scenario = scaled_scenario(12, "constrained", layout_seed=0)
    model = mujoco.MjModel.from_xml_string(build_model_xml(scenario))
    assert model.nu == 3 * len(scenario.robots)
    assert model.nbody == 1 + len(scenario.robots) + len(scenario.components)


def test_rigid_body_run_matches_point_mass_outcome():
    scenario = build_scenario("nominal")
    point = run_episode(scenario, 0, POLICIES["dca"])
    rigid = run_episode(scenario, 0, POLICIES["dca"], world_factory=MujocoWorld)
    assert point.success and rigid.success
    assert abs(rigid.completion_time_s - point.completion_time_s) < 0.1 * point.completion_time_s
    assert rigid.safety["robot_collisions"] == 0
