from collections import deque

import numpy as np

from orbis_dca.station.kinematics import (
    SAMPLE_M,
    Pose,
    capsule_gap,
    capsules,
    chain_capsules,
    chain_points,
    configure,
    elbows,
    forward,
    frame,
    plan_swing,
    _segment_core,
    reachable,
    segment_distances,
    solve,
    solve_from_b,
    unit,
)
from orbis_dca.station.controller import CLEARANCE_M, SENSE_M, SWING_REACH_M, swing_volume
from orbis_dca.station.layout import UNIT_STANDOFF, build_corridor
from orbis_dca.station.run import build_station_mission, run_station
from orbis_dca.station.world import Faults, Primitive, StationWorld, merge_capsules, place_arm, unit_box_capsules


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


def test_batch_capsules_match_forward_kinematics():
    rng = np.random.default_rng(2)
    for _ in range(40):
        anchor = _random_pose(rng)
        soles = anchor.p + rng.normal(size=(25, 3)) * 0.7
        normals = np.array([unit(anchor.R[:, 2] + rng.normal(size=3) * 0.7) for _ in range(25)])
        for foot in "ab":
            mask = reachable(foot, anchor, soles, normals)
            if not mask.any():
                continue
            batch = chain_capsules(chain_points(foot, anchor, soles[mask], normals[mask]))
            for k, (sole, normal) in enumerate(zip(soles[mask], normals[mask])):
                base, q = configure(foot, anchor, sole, normal)
                single = capsules(*forward(q, base))
                for got, want in zip(batch, single):
                    assert np.allclose(got[6 * k:6 * k + 6], want, atol=1e-9)


def test_swings_are_sampled_densely_enough_to_check():
    layout = build_corridor(4, 12.0, 0)
    a, b = 40, int(layout.neighbors[40][0])
    arm = place_arm(layout, "r0", 0, a, b, ("gripper", "camera"))
    far = [int(n) for n in layout.neighbors[a] if np.linalg.norm(layout.disc_pos[int(n)] - layout.disc_pos[b]) > 0.8]
    disc = layout.discs[far[0]]
    swing = plan_swing("a", arm.soles["a"], arm.soles["b"].p, arm.soles["b"].R[:, 2], disc.pos, disc.normal)
    assert swing is not None
    steps = np.linalg.norm(np.diff(swing.soles + 0.16 * swing.normals, axis=0), axis=1)
    assert steps.max() <= SAMPLE_M + 1e-9
    assert np.allclose(swing.points[-1, -1], disc.pos)


def test_capsule_gap_matches_brute_force():
    rng = np.random.default_rng(3)
    for _ in range(200):
        a = (rng.normal(size=(7, 3)), rng.normal(size=(7, 3)), rng.uniform(0.02, 0.2, 7))
        b = (rng.normal(size=(5, 3)) + rng.normal(size=3) * 2, rng.normal(size=(5, 3)), rng.uniform(0.02, 0.2, 5))
        brute = float((segment_distances(a[0], a[1], b[0], b[1]) - a[2][:, None] - b[2][None, :]).min())
        cutoff = 0.3
        got = capsule_gap(a, b, cutoff)
        if brute < cutoff:
            assert np.isclose(got, brute)
        else:
            assert got >= cutoff - 1e-12 or np.isclose(got, brute)
            assert got <= brute + 1e-12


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
    result = run_station(4, "nominal", "orbis", 1)
    assert result.success
    assert result.robot_collisions == 0 and result.structure_contacts == 0
    assert result.min_clearance_m > 0.0
    assert not result.blocked_by_failed_robot


def test_a_failing_robot_stops_latched_and_never_mid_air():
    checked = 0
    for seed in range(40):
        fault_time, robot = build_station_mission(4, seed).faults.robot_fault
        if fault_time > 380.0:
            continue
        seen = {}

        def watch(world, policies):
            arm = world.arms[robot]
            if not arm.alive and "state" not in seen:
                clamped = any(s.held_by is not None and s.held_by[0] == robot for s in world.sites)
                seen["state"] = (dict(arm.latched), dict(arm.holding), world.robot_fault_at, clamped)

        run_station(4, "nominal", "orbis", seed, record=watch, max_time_s=fault_time + 120.0)
        latched, holding, at, clamped = seen["state"]
        assert fault_time - 0.2 <= at <= fault_time + 120.0  # it finishes the step it is on, then stops
        assert all(v is None for v in holding.values())  # it set down anything it carried
        assert clamped or all(v is not None for v in latched.values())  # both feet latched
        checked += 1
        if checked == 2:
            break
    assert checked == 2


def test_station_runs_are_reproducible():
    first = run_station(4, "constrained", "orbis", 1, max_time_s=150.0)
    second = run_station(4, "constrained", "orbis", 1, max_time_s=150.0)
    assert first.trace_sha256 == second.trace_sha256
    assert first.bytes_tx == second.bytes_tx


def _swing_reach(swing, carrying: bool) -> float:
    """How far the rest of a swing reaches beyond the arm's body, from any sampled moment of it."""
    times = swing.sample_times()
    along = np.linspace(0.0, 1.0, 9)
    worst = 0.0
    for k in range(len(swing.soles)):
        body = chain_capsules(swing.points[k:k + 1])
        if carrying:
            rotations = swing.free_rotations[k:k + 1]
            body = merge_capsules(body, unit_box_capsules(swing.soles[k:k + 1] - UNIT_STANDOFF * rotations[:, :, 2], rotations))
        starts, ends, radii = swing_volume(swing, carrying, times[k])
        points = (starts[:, None, :] + along[None, :, None] * (ends - starts)[:, None, :]).reshape(-1, 3)
        gap = _segment_core(points[:, None, :], points[:, None, :], body[0][None], body[1][None]) - body[2][None]
        worst = max(worst, float((np.maximum(gap.min(axis=1), 0.0) + np.repeat(radii, len(along))).max()))
    return worst


def test_swings_stay_within_the_reach_the_sensing_range_allows():
    # Arms more than SENSE_M apart are not checked against each other, which is safe only if
    # neither swing can close the distance: 2 * SWING_REACH_M + CLEARANCE_M < SENSE_M.
    assert 2 * SWING_REACH_M + CLEARANCE_M < SENSE_M
    seen, reach, loaded = {}, [], []

    def watch(world, policies):
        for arm in world.arms:
            prim = arm.prim
            if prim is not None and prim.kind == "move" and seen.get(arm.index) is not prim:
                seen[arm.index] = prim
                carrying = arm.holding["b" if prim.swing.anchor == "a" else "a"] is not None
                reach.append(_swing_reach(prim.swing, carrying))
                loaded.append(carrying)

    run_station(4, "nominal", "orbis", 1, record=watch, max_time_s=260.0)
    assert len(reach) > 50 and any(loaded)
    assert max(reach) < SWING_REACH_M
