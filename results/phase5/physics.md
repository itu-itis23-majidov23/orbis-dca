# Phase 5 physics check

Commit `98101c4`. The same policies and seeds run on the point-mass world and on MuJoCo
rigid bodies with force-limited thrust and real contact. Collisions use the same distance
test in both. Physical contacts count new MuJoCo contacts involving a robot.

| Mission | Policy | Backend | Runs | Completed | Mean time (s) | Collisions | Physical contacts | Unsafe contact (s/run) |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| phase1-degraded | dca | point | 20 | 20 | 53.7 | 0 | 0 | 0.70 |
| phase1-degraded | dca | mujoco | 20 | 20 | 54.2 | 1 | 2 | 0.75 |
| phase1-disturbed | dca | point | 20 | 20 | 51.9 | 0 | 0 | 0.31 |
| phase1-disturbed | dca | mujoco | 20 | 20 | 52.5 | 0 | 0 | 0.50 |
| phase1-nominal | dca | point | 20 | 20 | 48.6 | 0 | 0 | 0.00 |
| phase1-nominal | dca | mujoco | 20 | 20 | 48.9 | 0 | 0 | 0.00 |
| scaled-12 | dca | point | 5 | 5 | 107.5 | 0 | 0 | 1.72 |
| scaled-12 | dca | mujoco | 5 | 5 | 116.0 | 0 | 0 | 1.68 |
| scaled-12 | event_gossip_1s | point | 5 | 5 | 109.5 | 0 | 0 | 1.60 |
| scaled-12 | event_gossip_1s | mujoco | 5 | 5 | 118.6 | 0 | 0 | 1.60 |
| scaled-18 | dca | point | 5 | 5 | 105.4 | 0 | 0 | 1.64 |
| scaled-18 | dca | mujoco | 5 | 5 | 112.1 | 0 | 0 | 1.80 |
| scaled-18 | event_gossip_1s | point | 5 | 5 | 114.0 | 0 | 0 | 1.76 |
| scaled-18 | event_gossip_1s | mujoco | 5 | 5 | 112.7 | 0 | 0 | 1.72 |
