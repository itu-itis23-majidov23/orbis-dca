import dataclasses

import numpy as np
import pytest

from orbis_dca.search import PROFILES, SEARCH_POLICIES, build_search_mission, run_search
from orbis_dca.search.cbba import LEAVE, NONE, RESET, UPDATE, resolve
from orbis_dca.search.mission import (
    CC_RANGE_M,
    DOCKS_PER_UGV,
    RATE_BYTES_S,
    UAV_RANGE_M,
    UAV_SPEED,
    UGV_RANGE_M,
    ground_speed,
)
from orbis_dca.search.policy import SearchPolicy
from orbis_dca.search.radio import Packet, ReportRecord, SearchRadio
from orbis_dca.search.world import SearchWorld


def _mission(profile="clear", team=10, seed=0):
    return build_search_mission(team, profile, seed)


def test_team_matches_the_reference_composition():
    brief, truth = _mission()
    kinds = [node.kind for node in brief.nodes]
    assert kinds.count("ugv") == 2 and kinds.count("uav") == 8
    assert brief.persons == 10 and int(truth.is_person.sum()) == 10
    uavs = [node for node in brief.nodes if node.kind == "uav"]
    assert all(len(node.sensors) == 1 for node in uavs)
    assert {node.sensors[0] for node in uavs} == {0, 1}


def test_robots_are_not_given_ground_truth():
    brief, _ = _mission("dead_zone")
    fields = {field.name for field in dataclasses.fields(brief)}
    assert not fields & {"objects", "is_person", "zones", "blocked_arc", "sensor_faults"}
    policy = SearchPolicy(brief.nodes[2], brief)
    assert not any(isinstance(value, (SearchWorld, SearchRadio)) for value in vars(policy).values())


@pytest.mark.parametrize("profile", sorted(PROFILES))
def test_mission_generation_is_deterministic(profile):
    first, first_truth = _mission(profile, seed=3)
    second, second_truth = _mission(profile, seed=3)
    assert np.array_equal(first.prior, second.prior)
    assert np.array_equal(first_truth.objects, second_truth.objects)
    assert np.array_equal(first_truth.zones, second_truth.zones)


def test_ground_speed_handles_headwind_and_tailwind():
    north = np.array([0.0, 1.0])
    assert ground_speed(north, np.array([0.0, -2.0]), UAV_SPEED) == pytest.approx(3.0)
    assert ground_speed(north, np.array([0.0, 2.0]), UAV_SPEED) == pytest.approx(7.0)


def _radio(brief, truth, positions, seed=0):
    radio = SearchRadio(brief, truth, np.random.default_rng(seed))
    full = np.zeros((brief.count + 1, 2))
    full[:] = (50000.0, 50000.0)
    for node, point in positions.items():
        full[node] = point
    return radio, full, np.ones(brief.count + 1, dtype=bool)


def _deliveries(radio, full, alive, src, receiver, steps=20):
    hits = 0
    for k in range(steps):
        radio.submit(src, Packet(src, k, k * 4.0, (0.0, 0.0)))
        hits += len(radio.step(k * 4.0, 4.0, full, alive)[receiver])
    return hits


def test_transmit_range_is_asymmetric():
    brief, truth = _mission()
    ugv, uav = 0, 2
    gap = (UAV_RANGE_M + UGV_RANGE_M) / 2.0
    radio, full, alive = _radio(brief, truth, {ugv: (0.0, 100.0), uav: (gap, 100.0)})
    assert _deliveries(radio, full, alive, ugv, uav) > 0
    radio, full, alive = _radio(brief, truth, {ugv: (0.0, 100.0), uav: (gap, 100.0)})
    assert _deliveries(radio, full, alive, uav, ugv) == 0


def test_dead_zone_blocks_both_directions():
    brief, truth = _mission("dead_zone")
    x, y, _ = truth.zones[0]
    inside, outside = (float(x), float(y)), (float(x) + 100.0, float(y))
    radio, full, alive = _radio(brief, truth, {0: inside, 1: outside})
    assert _deliveries(radio, full, alive, 0, 1) == 0
    assert _deliveries(radio, full, alive, 1, 0) == 0


def test_radio_enforces_the_data_rate():
    brief, truth = _mission()
    radio, full, alive = _radio(brief, truth, {0: (0.0, 0.0), 1: (10.0, 0.0)})
    for k in range(100):
        for _ in range(6):
            radio.submit(0, Packet(0, k, k * 4.0, (0.0, 0.0), extra_bytes=100))
        radio.step(k * 4.0, 4.0, full, alive)
    assert radio.stats.bytes_tx <= RATE_BYTES_S * 4.0 * 100 + RATE_BYTES_S * 4.0


def test_docking_respects_capacity_and_parks_extra_uavs():
    brief, truth = _mission()
    world = SearchWorld(brief, truth, np.random.default_rng(0))
    assert all(world.free_docks(u) == DOCKS_PER_UGV - 4 for u in world.ugvs)
    assert world.docked[world.uavs].min() >= 0


def test_report_needs_two_nodes_and_both_sensors():
    brief, truth = _mission()
    world = SearchWorld(brief, truth, np.random.default_rng(0))
    person = int(np.flatnonzero(truth.is_person)[0])
    x, y = truth.objects[person]
    report = ReportRecord(person, 2, 3, 0.0, float(x), float(y))
    assert not world.receive_report(report, 10.0)
    world.seen[person, 0, 2] = True
    world.seen[person, 1, 2] = True
    same_node = ReportRecord(person, 2, 2, 0.0, float(x), float(y))
    assert not world.receive_report(same_node, 10.0)
    world.seen[person, 1, 3] = True
    assert world.receive_report(report, 10.0)


def test_report_for_a_decoy_is_rejected():
    brief, truth = _mission()
    world = SearchWorld(brief, truth, np.random.default_rng(0))
    decoy = int(np.flatnonzero(~truth.is_person)[0])
    world.seen[decoy, :, :] = True
    x, y = truth.objects[decoy]
    assert not world.receive_report(ReportRecord(decoy, 2, 3, 0.0, float(x), float(y)), 1.0)
    assert world.invalid_reports == 1


@pytest.mark.parametrize(
    "z_k, y_k, z_i, y_i, expected",
    [
        (1, 5.0, 0, 4.0, UPDATE),  # sender claims it with a higher bid
        (1, 3.0, 0, 4.0, LEAVE),  # receiver keeps its higher bid
        (1, 2.0, 1, 5.0, UPDATE),  # sender is the authority on its own bid
        (0, 5.0, 1, 3.0, RESET),  # each believes the other won
        (NONE, 0.0, 1, 3.0, UPDATE),  # sender released the task
        (NONE, 0.0, NONE, 0.0, LEAVE),
    ],
)
def test_cbba_decision_table(z_k, y_k, z_i, y_i, expected):
    assert resolve(0, 1, z_k, y_k, z_i, y_i, {}, {}) == expected


def test_cbba_uses_timestamps_for_third_party_bids():
    assert resolve(0, 1, 2, 5.0, NONE, 0.0, {2: 10.0}, {2: 5.0}) == UPDATE
    assert resolve(0, 1, 2, 5.0, NONE, 0.0, {2: 1.0}, {2: 5.0}) == LEAVE


@pytest.mark.parametrize("policy", ["fixed_forward", "joint", "cbba"])
def test_search_runs_are_reproducible(policy):
    brief, truth = _mission("dead_zone", seed=1)
    first = run_search(brief, truth, 1, SEARCH_POLICIES[policy])
    second = run_search(*_mission("dead_zone", seed=1), 1, SEARCH_POLICIES[policy])
    assert first.trace_sha256 == second.trace_sha256
    assert first.invalid_reports == 0


def test_joint_policy_reports_everyone_on_a_clear_network():
    brief, truth = _mission("clear", seed=0)
    result = run_search(brief, truth, 0, SEARCH_POLICIES["joint"])
    assert result.success and result.persons_reported == brief.persons


def test_command_center_range_matches_the_reference():
    assert CC_RANGE_M == UGV_RANGE_M == 4 * UAV_RANGE_M
