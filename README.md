# ORBİS-DCA

Research simulator for distributed collaborative autonomy, demonstrated on orbital
infrastructure assembly. Heterogeneous robots choose their next action, coordination
partners, and outgoing messages while the network degrades.

**Status:** simulation-based research prototype. Phases 1 and 2 are complete. There is no
MuJoCo physics or hardware yet, and no funding or program participation is implied.

## Run it

```bash
uv sync --extra dev
uv run orbis-dca run degraded --seed 0
uv run orbis-dca batch --seeds 20 --out results/phase1_baseline.json
uv run orbis-dca compare --teams 12 30 --profiles constrained sparse --seeds 4 --out /tmp/compare.json
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 uv run --extra dev pytest -q
```

The pytest variable stops a system-wide ROS 2 install from injecting its plugins.

To reproduce the current Phase 2 evaluation, which took about 80 minutes with 12 workers:

```bash
WORKERS=12 ./scripts/run_phase2.sh
uv run python scripts/analyze_phase2.py results/phase2_safety/heldout_small.json \
  results/phase2_safety/heldout_large.json --out results/phase2_safety/comparison.md
```

## The missions

**Phase 1** is a three-robot mission. A free-flyer, a manipulator, and an inspector complete
five dependent tasks: inspect, transport, align, secure, and verify.

**Phase 2** scales this to `n // 3` bays built outward from the center, with five tasks per
bay. Teams have 12, 30, 51, or 99 robots.

| Network | Range | Loss | Latency | Bandwidth | Other |
| --- | --- | --- | --- | --- | --- |
| `nominal` | 40 m | 1% | 50 ms | 8 kB/s | |
| `constrained` | 18 m | 15% | 200 ms | 1.5 kB/s | |
| `contested` | 12 m | 30% | 400 ms | 0.6 kB/s | 25% of robots lose radio for 10 s every 30 s |
| `sparse` | 7 m | 20% | 300 ms | 0.8 kB/s | Range is shorter than bay spacing, so the team can partition |

Robots act only on their own state, onboard proximity sensing, and received messages.
Ground truth stays in `World`.

## Phase 2 results

The current results evaluate commit `0f0dc33`, which includes the collision fix, on seeds
200-209. Those seeds were not used in development or in the earlier evaluation. There are
1,120 runs: 10 seeds per condition for 12, 30, and 51 robots, and 5 seeds per condition for
99 robots. The full tables are in
[results/phase2_safety/comparison.md](results/phase2_safety/comparison.md).

| Policy | Missions completed | Collisions |
| --- | ---: | ---: |
| ORBİS-DCA | 140/140 | 0 |
| Message-value only (DCA without action-communication coupling) | 140/140 | 0 |
| Event-triggered gossip, three rates | 140/140 each | 0 |
| Fixed-rate auction | 119/140 | 0 |
| Centralized coordinator, two rates | 83-84/140 | 0 |

What the evaluation supports:

- **No collisions occurred in any of the 1,120 runs.** All policies share the fixed planner
  and safety filter. Before the fix, 90% of 99-robot DCA runs had a collision.
- **DCA helps most on sparse networks and in the largest contested team.** On sparse networks
  with 30, 51, and 99 robots it was 6-22% faster than the fastest gossip variant with 4-43%
  less data. In the 99-robot contested condition it was 16% faster with 44% less data.
- **Against the fastest gossip variant across 16 conditions,** DCA was faster in 5, never
  clearly slower, and unclear in 11. It used less data in 10, more in 4, and was unclear in 2.
- **No baseline was clearly better on both time and data** in any condition.

What the evaluation does not support:

- **Joint action-communication adaptation has not been shown to help.** DCA with coupling
  and repositioning matched the message-value-only version. They differed on time in 2 of
  16 conditions, in opposite directions. The measured benefit comes from deciding what to
  send, not from moving to communicate.
- **DCA is not uniformly better.** The auction was clearly faster with 30 and 99 robots on
  the constrained network, where DCA took 16% and 14% longer, but it sent about 6 and 9
  times more data. On constrained networks with 12 to 51 robots, DCA used 9-29% more data
  than the fastest gossip variant with no clear speed gain.
- **Unsafe contact is not solved.** Robots still spend about 2.8 s per DCA or gossip run
  working on a component that has been knocked out of position, because the news takes time
  to reach them.

The earlier evaluation of commit `900a349`, before the collision fix, is kept in
[results/phase2/comparison.md](results/phase2/comparison.md). It showed a larger speed
advantage. The two evaluations use different seeds, so the change cannot be attributed to
the fix alone.

## Code map

| File | Responsibility |
| --- | --- |
| `src/orbis_dca/scenario.py` | Robots, tasks, structure, and Phase 1 network presets |
| `src/orbis_dca/scaled.py` | Procedural multi-bay missions and Phase 2 network profiles |
| `src/orbis_dca/world.py` | Ground-truth physics, task progress, and safety accounting |
| `src/orbis_dca/comms.py` | Bandwidth, delay, loss, occlusion, range, and outages |
| `src/orbis_dca/policy.py` | Shared coordination, fixed-rate auction, and safety filter |
| `src/orbis_dca/baselines.py` | Event-triggered gossip and centralized coordinator |
| `src/orbis_dca/dca.py` | ORBİS-DCA joint action and communication policy |
| `src/orbis_dca/experiments.py` | Policy registry and experiment matrix |
| `src/orbis_dca/sim.py` | Episode loop and trajectory hash |
| `scripts/` | Held-out evaluation and paired analysis |

## Limitations

- The zero-collision result assumes perfect onboard proximity sensing and self-localization,
  with no noise, dropouts, or delay. Collisions are checked every 0.2 s.
- Robots are point masses. There is no MuJoCo physics, manipulation, or adhesion model yet.
- Network parameters are engineering assumptions, not measurements of a real radio.
- All baselines are our own implementations. They have not been compared with published
  multi-robot coordination algorithms such as CBBA.
- The 99-robot conditions have only 5 seeds, so their intervals are less reliable. Intervals
  are not corrected for testing many conditions, so a few individual differences may be chance.
- Results cover one family of assembly missions and may not transfer to other tasks.
