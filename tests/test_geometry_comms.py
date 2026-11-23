import numpy as np

from orbis_dca.comms import CommsConfig, Network, Outage
from orbis_dca.geometry import Box, path_clear, plan_path, segment_hits_box

WALL = Box((-1.0, -0.2, -1.0), (1.0, 0.2, 1.0))


def config(**overrides):
    values = dict(
        range_m=100.0,
        base_loss=0.0,
        occluded_loss=0.0,
        latency_s=0.0,
        jitter_s=0.0,
        bandwidth_Bps=1000.0,
    )
    return CommsConfig(**{**values, **overrides})


def positions(distance=1.0):
    return {"a": np.zeros(3), "b": np.array([distance, 0.0, 0.0])}


def deliver(cfg, steps=30, distance=1.0, packets=1, size=10):
    net = Network(cfg, ["a", "b"], (), np.random.default_rng(0))
    for _ in range(packets):
        net.submit("a", "hello", size)
    received = []
    for k in range(steps):
        received += net.step(k * 0.1, 0.1, positions(distance))["b"]
    return received, net.stats


def test_segment_box_intersection():
    assert segment_hits_box(np.array([0.0, -2, 0]), np.array([0.0, 2, 0]), WALL)
    assert not segment_hits_box(np.array([3.0, -2, 0]), np.array([3.0, 2, 0]), WALL)


def test_planned_path_keeps_clearance():
    start, goal = np.array([0.0, -2, 0]), np.array([0.0, 2, 0])
    path = plan_path(start, goal, (WALL,), 0.3)
    assert len(path) > 1
    assert np.allclose(path[-1], goal)
    for a, b in zip([start, *path], path):
        assert path_clear(a, b, (WALL,), 0.3)


def test_message_delivered_on_clean_link():
    received, stats = deliver(config())
    assert received == ["hello"]
    assert stats.delivery_ratio == 1.0


def test_range_blocks_delivery():
    received, stats = deliver(config(range_m=5.0), distance=10.0)
    assert received == []
    assert stats.lost_range == 1


def test_outage_blocks_delivery():
    received, stats = deliver(config(outages=(Outage(0.0, 100.0, ("b",)),)))
    assert received == []
    assert stats.lost_outage == 1


def test_occlusion_adds_loss():
    net = Network(
        config(occluded_loss=1.0), ["a", "b"], (WALL,), np.random.default_rng(0)
    )
    net.submit("a", "hello", 10)
    around_wall = {"a": np.array([0.0, -2, 0]), "b": np.array([0.0, 2, 0])}
    received = []
    for k in range(20):
        received += net.step(k * 0.1, 0.1, around_wall)["b"]
    assert received == []
    assert net.stats.lost_channel == 1


def test_bandwidth_limits_throughput():
    _, stats = deliver(config(bandwidth_Bps=100.0), steps=10, packets=8, size=50)
    assert stats.bytes_tx <= 100


def test_full_queue_drops_oldest():
    cfg = config(queue_limit=2)
    net = Network(cfg, ["a", "b"], (), np.random.default_rng(0))
    for payload in ("old", "mid", "new"):
        net.submit("a", payload, 1)
    received = []
    for k in range(5):
        received += net.step(k * 0.1, 0.1, positions())["b"]
    assert received == ["mid", "new"]
    assert net.stats.queue_drops == 1
