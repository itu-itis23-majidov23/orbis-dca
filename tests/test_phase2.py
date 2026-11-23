import numpy as np
import pytest

from orbis_dca import build_scenario, run_episode
from orbis_dca.dca import DCAPolicy
from orbis_dca.experiments import POLICIES
from orbis_dca.geometry import Box, line_of_sight, los_blocked
from orbis_dca.scaled import scaled_scenario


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
