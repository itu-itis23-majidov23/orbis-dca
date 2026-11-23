import pytest

from orbis_dca import AuctionPolicy, build_scenario, run_episode

SEEDS = range(10)


def test_same_seed_reproduces_exact_trajectory():
    scenario = build_scenario("degraded")
    assert run_episode(scenario, 3).trace_sha256 == run_episode(scenario, 3).trace_sha256


def test_different_seeds_change_degraded_run():
    scenario = build_scenario("degraded")
    hashes = {run_episode(scenario, seed).trace_sha256 for seed in SEEDS}
    assert len(hashes) > 1


@pytest.mark.parametrize("name", ["nominal", "disturbed", "degraded"])
def test_mission_completes_in_task_order(name):
    scenario = build_scenario(name)
    for seed in SEEDS:
        result = run_episode(scenario, seed)
        assert result.success, f"{name} seed {seed} failed: {result.task_done_at}"
        done = result.task_done_at
        for task in scenario.tasks:
            for dep in task.depends_on:
                assert done[dep] <= done[task.id]


@pytest.mark.parametrize("name", ["nominal", "disturbed", "degraded"])
def test_no_collisions(name):
    scenario = build_scenario(name)
    for seed in SEEDS:
        safety = run_episode(scenario, seed).safety
        assert safety["robot_collisions"] == 0
        assert safety["structure_collisions"] == 0
        assert safety["premature_releases"] == 0


def test_nominal_has_no_unsafe_contact():
    scenario = build_scenario("nominal")
    for seed in SEEDS:
        assert run_episode(scenario, seed).safety["unsafe_contact_s"] == 0


def test_blackout_stalls_safely_because_robots_share_no_hidden_state():
    scenario = build_scenario("blackout")
    result = run_episode(scenario, 0)
    assert not result.success
    assert "align_component" not in result.task_done_at
    assert result.comms["receptions"] == 0
    assert result.safety["unsafe_contact_s"] == 0


def test_safety_gate_reduces_unsafe_contact():
    scenario = build_scenario("disturbed")
    ungated = lambda robot, scn: AuctionPolicy(robot, scn, safety_gate=False)
    with_gate = sum(run_episode(scenario, s).safety["unsafe_contact_s"] for s in SEEDS)
    without_gate = sum(
        run_episode(scenario, s, ungated).safety["unsafe_contact_s"] for s in SEEDS
    )
    assert with_gate < without_gate
