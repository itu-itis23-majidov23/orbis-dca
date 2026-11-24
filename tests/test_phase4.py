import numpy as np

from orbis_dca.experiments import POLICIES
from orbis_dca.policy import CoordinationPolicy
from orbis_dca.scaled import scaled_scenario
from orbis_dca.scenario import NOISE_LEVELS
from orbis_dca.sim import run_episode
from orbis_dca.world import World


def test_noise_free_world_reports_true_positions():
    scenario = scaled_scenario(12, "constrained", layout_seed=0)
    world = World(scenario, rng=np.random.default_rng(0))
    robot = scenario.robots[0].id
    assert np.array_equal(world.observe(robot, 0.0, []).pos, world.pos[robot])


def test_noisy_world_errors_match_the_specification():
    noise = NOISE_LEVELS["high"]
    scenario = scaled_scenario(12, "constrained", layout_seed=0, sensing=noise)
    world = World(scenario, rng=np.random.default_rng(1))
    robot = scenario.robots[0].id
    errors = np.array([world.observe(robot, 0.0, []).pos - world.pos[robot] for _ in range(4000)])
    expected = np.hypot(noise.position_bias_m, noise.position_jitter_m)
    assert abs(errors.std() - expected) < 0.25 * expected


def test_neighbor_offsets_do_not_carry_own_position_error():
    noise = NOISE_LEVELS["medium"]
    scenario = scaled_scenario(12, "constrained", layout_seed=0, sensing=noise)
    world = World(scenario, rng=np.random.default_rng(2))
    first, second = scenario.robots[0].id, scenario.robots[1].id
    for k, robot in enumerate(scenario.robots[2:]):
        world.pos[robot.id] = np.array([100.0 + 10.0 * k, 100.0, 100.0])  # out of sensor range
    world.pos[second] = world.pos[first] + np.array([1.0, 0.0, 0.0])
    world._check_collisions()
    world._check_collisions()
    offsets = []
    for _ in range(2000):
        obs = world.observe(first, 0.0, [])
        if len(obs.nearby):
            offsets.append(obs.nearby[0] - obs.pos)
    offsets = np.array(offsets)
    assert np.allclose(offsets.mean(axis=0), [1.0, 0.0, 0.0], atol=0.02)
    assert abs(offsets[:, 0].std() - noise.neighbor_noise_m) < 0.03
    assert 0.75 < len(offsets) / 2000 < 0.95  # dropouts


def test_robust_margins_grow_with_the_specification():
    plain = scaled_scenario(12, "constrained", layout_seed=0)
    noisy = scaled_scenario(12, "constrained", layout_seed=0, sensing=NOISE_LEVELS["high"])
    robot = plain.robots[0]
    assert CoordinationPolicy(robot, plain, robust_sensing=True)._neighbor_margin == 0.0
    nominal = CoordinationPolicy(robot, noisy)
    robust = CoordinationPolicy(robot, noisy, robust_sensing=True)
    assert nominal._neighbor_margin == 0.0
    assert robust._neighbor_margin > 0.6 and robust._surface_margin > 0.4


def test_noisy_runs_are_reproducible():
    scenario = scaled_scenario(12, "contested", layout_seed=1, sensing=NOISE_LEVELS["medium"])
    first = run_episode(scenario, 1, POLICIES["dca_robust"])
    second = run_episode(scenario, 1, POLICIES["dca_robust"])
    assert first.trace_sha256 == second.trace_sha256
