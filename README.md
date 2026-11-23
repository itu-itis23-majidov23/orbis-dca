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

To reproduce the Phase 2 evaluation, which took about 70 minutes with 12 workers:

```bash
WORKERS=12 ./scripts/run_phase2.sh
uv run python scripts/analyze_phase2.py results/phase2/heldout_small.json \
  results/phase2/heldout_large.json --out results/phase2/comparison.md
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

The policy was frozen at commit `900a349` after tuning on seeds 0-3, then evaluated once on
seeds 100 and up. The evaluation has 1,120 runs: 10 seeds per cell for 12, 30, and 51
robots, and 5 seeds per cell for 99 robots. The full tables are in
[results/phase2/comparison.md](results/phase2/comparison.md).

| Policy | Missions completed |
| --- | ---: |
| ORBİS-DCA | 140/140 |
| Message-value only (DCA without action-communication coupling) | 140/140 |
| Event-triggered gossip, three rates | 138-139/140 |
| Fixed-rate auction | 119/140 |
| Centralized coordinator, two rates | 83-88/140 |

What the evaluation supports:

- **Sparse and contested networks are where DCA helps most.** On sparse networks it was
  12-15% faster than the fastest gossip variant with 44-48% less data, although the time
  difference at 30 robots is not statistically clear.
- **Against the fastest gossip variant across 16 conditions,** DCA was faster in 9, never
  clearly slower, and unclear in 7. It used less data in 11, more in 2, and was unclear in 3.
- **No baseline was clearly better on both time and data** in any condition.
- **The fixed-rate auction can still be faster.** In three conditions DCA took 12-45% longer
  than the auction, which sent about 6 to 8 times more data.

What the evaluation does not support:

- **Joint action-communication adaptation has not been shown to help.** DCA with coupling
  and repositioning matched the message-value-only version. They differed on time in 2 of
  16 conditions, in opposite directions. The measured benefit comes from deciding what to
  send, not from moving to communicate.
- **The system is not collision-safe at scale.** DCA runs with any collision rose from 20%
  at 12 robots to 90% at 99 robots, averaging 3.8 robot and 12.5 structure collisions per
  99-robot run. Gossip and auction show the same pattern. The centralized policy stayed at
  5% or below but completed only 59-63% of its missions.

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

- The results above predate the collision fix, which corrects wall-crossing paths and makes
  the onboard safety filter respect structure and braking limits. It removed all collisions
  in 192 development runs, but its held-out evaluation on seeds 200 and up is still pending.
- Robots are point masses with idealized self-localization. There is no MuJoCo physics,
  manipulation, or adhesion model yet.
- Network parameters are engineering assumptions, not measurements of a real radio.
- All baselines are our own implementations. They have not been compared with published
  multi-robot coordination algorithms such as CBBA.
- The 99-robot cells have only 5 seeds, so their intervals are less reliable. Intervals are
  not corrected for testing many conditions, so a few individual differences may be chance.
- Results cover one family of assembly missions and may not transfer to other tasks.
