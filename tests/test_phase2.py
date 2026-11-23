import numpy as np
import pytest

from orbis_dca import build_scenario, run_episode
from orbis_dca.dca import DCAPolicy
from orbis_dca.experiments import POLICIES
from orbis_dca.geometry import Box, line_of_sight, los_blocked, path_clear, plan_path, segment_hits_box
from orbis_dca.policy import CoordinationPolicy
from orbis_dca.scaled import scaled_scenario
from orbis_dca.world import Observation


def test_vectorized_line_of_sight_matches_scalar():
    rng = np.random.default_rng(0)
    boxes = (Box((-1.0, -1.0, -1.0), (1.0, 1.0, 1.0)), Box((3.0, -2.0, 0.0), (3.5, 2.0, 4.0)))
    lo, hi = np.array([b.lo for b in boxes]), np.array([b.hi for b in boxes])
    origin = np.array([-5.0, 0.3, 0.2])
    points = rng.uniform(-6.0, 6.0, (300, 3))
    expected = [not line_of_sight(origin, p, boxes) for p in points]
    assert los_blocked(origin, points, lo, hi).tolist() == expected


def test_scaled_mission_is_a_valid_dag():
    scenario = scaled_scenario(30, "constrained", layout_seed=2)
    assert len(scenario.robots) == 30
    assert len(scenario.tasks) == 50
    seen = set()
    pending = list(scenario.tasks)
    while pending:
        ready = [t for t in pending if set(t.depends_on) <= seen]
        assert ready, "dependency cycle"
        seen |= {t.id for t in ready}
        pending = [t for t in pending if t.id not in seen]


@pytest.mark.parametrize("policy", sorted(POLICIES))
def test_every_policy_finishes_a_small_mission(policy):
    scenario = scaled_scenario(12, "nominal", layout_seed=0)
    result = run_episode(scenario, 0, POLICIES[policy])
    assert result.success, result.task_done_at
    assert result.safety["premature_releases"] == 0


@pytest.mark.parametrize("policy", sorted(POLICIES))
def test_comparison_runs_are_reproducible(policy):
    scenario = scaled_scenario(12, "contested", layout_seed=1)
    first = run_episode(scenario, 1, POLICIES[policy])
    second = run_episode(scenario, 1, POLICIES[policy])
    assert first.trace_sha256 == second.trace_sha256


@pytest.mark.parametrize("policy", sorted(POLICIES))
def test_no_policy_makes_contact_without_messages(policy):
    scenario = build_scenario("blackout")
    result = run_episode(scenario, 0, POLICIES[policy])
    assert not result.success
    assert result.safety["unsafe_contact_s"] == 0


def test_dca_only_uses_nominal_radio_range_from_network_config():
    scenario = scaled_scenario(12, "contested", layout_seed=0)
    policy = DCAPolicy(scenario.robots[0], scenario)
    assert policy.range_m == scenario.comms.range_m
    assert not hasattr(policy, "comms")


def test_planner_does_not_cross_a_wall_from_inside_its_margin():
    wall = Box((4.35, -20.0, 0.6), (4.65, 20.0, 4.0))
    start = np.array([3.9, 0.0, 2.0])  # clear of the body but inside the planning margin
    goal = np.array([7.0, 0.0, 2.0])
    assert not path_clear(start, goal, (wall,), 0.6, body=0.4)

    path = plan_path(start, goal, (wall,), 0.6, body=0.4)
    points = [start, *path]
    assert not any(segment_hits_box(a, b, wall) for a, b in zip(points, points[1:]))


def _advance(pos, vel, command, robot, dt):
    delta = command - vel
    size = np.linalg.norm(delta)
    if size > robot.max_accel * dt:
        delta = delta * robot.max_accel * dt / size
    vel = vel + delta
    return pos + vel * dt, vel


def _observe(robot, pos, vel, nearby):
    return Observation(0.0, robot.id, pos, vel, None, (), (), nearby)


def test_safety_filter_stops_a_robot_before_a_wall():
    scenario = scaled_scenario(12, "nominal", layout_seed=0)
    robot = scenario.robots[0]
    policy = CoordinationPolicy(robot, scenario)
    wall = next(box for box in scenario.boxes if box.hi[2] > 1.0)
    pos = np.array([wall.lo[0] - 3.0, 0.0, 2.0])
    vel = np.array([robot.max_speed, 0.0, 0.0])
    into_wall = np.array([robot.max_speed, 0.0, 0.0])

    for _ in range(80):
        command = policy._safety_filter(_observe(robot, pos, vel, np.empty((0, 3))), into_wall, False)
        pos, vel = _advance(pos, vel, command, robot, scenario.dt)
        assert wall.distance(pos) >= robot.radius


def test_safety_filter_keeps_head_on_robots_apart():
    scenario = scaled_scenario(12, "nominal", layout_seed=0)
    first, second = scenario.robots[:2]
    policies = (CoordinationPolicy(first, scenario), CoordinationPolicy(second, scenario))
    robots = (first, second)
    pos = [np.array([-3.0, 0.0, 10.0]), np.array([3.0, 0.0, 10.0])]
    vel = [np.array([1.0, 0.0, 0.0]), np.array([-1.0, 0.0, 0.0])]

    for _ in range(100):
        commands = []
        for i in (0, 1):
            other = pos[1 - i]
            sensed = other[None] if np.linalg.norm(other - pos[i]) <= 4.0 else np.empty((0, 3))
            goal = np.sign(other[0] - pos[i][0]) * np.array([1.0, 0.0, 0.0])
            commands.append(policies[i]._safety_filter(_observe(robots[i], pos[i], vel[i], sensed), goal, False))
        for i in (0, 1):
            pos[i], vel[i] = _advance(pos[i], vel[i], commands[i], robots[i], scenario.dt)
        assert np.linalg.norm(pos[0] - pos[1]) >= first.radius + second.radius
