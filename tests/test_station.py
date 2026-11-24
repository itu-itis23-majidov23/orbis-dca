from collections import deque

import numpy as np

from orbis_dca.station.kinematics import (
    Pose,
    configure,
    elbows,
    forward,
    frame,
    reachable,
    solve,
    solve_from_b,
    unit,
)
from orbis_dca.station.layout import build_corridor
from orbis_dca.station.run import build_station_mission, run_station
from orbis_dca.station.world import Faults, Primitive, StationWorld, place_arm


def _random_pose(rng: np.random.Generator) -> Pose:
    return Pose(frame(unit(rng.normal(size=3)), unit(rng.normal(size=3))), rng.normal(size=3))


def test_inverse_kinematics_reaches_the_target_exactly():
    rng = np.random.default_rng(0)
    base = Pose(frame(np.array([0.0, 0.0, 1.0]), np.array([1.0, 0.0, 0.0])), np.zeros(3))
    solved = 0
    for _ in range(500):
        d, angle = rng.uniform(0.35, 1.1), rng.uniform(-np.pi, np.pi)
        target = np.array([d * np.cos(angle), d * np.sin(angle), 0.0])
        q = solve(base, target, np.array([0.0, 0.0, 1.0]))
        if q is None:
            continue
        solved += 1
        _, sole_b = forward(q, base)
        assert np.allclose(sole_b.p, target, atol=1e-9)
        assert np.allclose(sole_b.R[:, 2], [0.0, 0.0, 1.0], atol=1e-9)
    assert solved > 450


def test_foot_b_keeps_its_latched_yaw_when_foot_a_moves():
    latched = Pose(frame(np.array([0.0, 0.0, 1.0]), np.array([0.0, 1.0, 0.0])), np.array([2.0, 1.0, 0.0]))
    base, q = solve_from_b(latched, np.array([2.8, 1.0, 0.0]), np.array([0.0, 0.0, 1.0]))
    _, sole_b = forward(q, base)
    assert np.allclose(sole_b.p, latched.p, atol=1e-9)
    assert np.allclose(sole_b.R, latched.R, atol=1e-9)


def test_batch_reachability_and_elbows_match_the_solver():
    rng = np.random.default_rng(1)
    for _ in range(40):
        anchor = _random_pose(rng)
        soles = anchor.p + rng.normal(size=(25, 3)) * 0.7
        normals = np.array([unit(anchor.R[:, 2] + rng.normal(size=3) * 0.7) for _ in range(25)])
        for foot in "ab":
            mask = reachable(foot, anchor, soles, normals)
            elbow = elbows(foot, anchor, soles, normals)
            for i, (sole, normal) in enumerate(zip(soles, normals)):
                config = configure(foot, anchor, sole, normal)
                assert mask[i] == (config is not None)
                if config is not None:
                    bodies, _ = forward(config[1], config[0])
                    assert np.allclose(bodies[3].p, elbow[i], atol=1e-9)


def test_every_disc_and_site_is_reachable_by_walking():
    layout = build_corridor(4, 12.0, 0)
    seen, queue = {0}, deque([0])
    while queue:
        for n in layout.neighbors[queue.popleft()]:
            if int(n) not in seen:
                seen.add(int(n))
                queue.append(int(n))
    assert len(seen) == len(layout.discs)
    for site in layout.sites:
        point, normal = site.work_point()
        assert len(layout.anchors_for(point, normal)) > 0


def test_an_arm_never_releases_its_last_latched_foot():
    mission = build_station_mission(4, 0)
    a, b, tools = mission.starts[0]
    arm = place_arm(mission.layout, "r0", 0, a, b, tools)
    world = StationWorld(mission.layout, [arm], Faults(frozenset(), frozenset(), None, None), np.random.default_rng(0))
    world.start(arm, Primitive("release", "a"))
    for _ in range(5):
        world.step(0.2)
    assert arm.latched["a"] is None and arm.latched["b"] is not None
    world.start(arm, Primitive("release", "b"))
    assert arm.prim is None and arm.latched["b"] is not None
    assert world.release_refused == 1


def test_four_arms_finish_the_corridor_mission_without_contact():
    result = run_station(4, "nominal", "orbis", 0)
    assert result.success
    assert result.robot_collisions == 0 and result.structure_contacts == 0
    assert result.min_clearance_m > 0.0


def test_station_runs_are_reproducible():
    first = run_station(4, "constrained", "orbis", 1, max_time_s=150.0)
    second = run_station(4, "constrained", "orbis", 1, max_time_s=150.0)
    assert first.trace_sha256 == second.trace_sha256
    assert first.bytes_tx == second.bytes_tx
