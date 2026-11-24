# ORBİS-DCA

Research simulator for distributed collaborative autonomy. Heterogeneous robots choose their
next action, coordination partners, and outgoing messages while the network degrades. There
are two mission families: orbital infrastructure assembly, and a ground search-and-report
mission with UGVs and UAVs.

**Status:** simulation-based research prototype. Phases 1-5 are complete. Nothing has run on
hardware, and no funding or program participation is implied.

| Phase | Question | Outcome |
| --- | --- | --- |
| 1 | Can three robots finish a dependent assembly sequence over a degraded network? | Yes, 20 of 20 seeds on three networks; none finish under a full blackout |
| 2 | Does deciding what to send help at 12-99 robots? | Yes on sparse networks; no collisions in 1,120 runs |
| 3 | Does moving to communicate and choosing what to send, together, beat either alone? | No. Pre-registered criterion met in 1 of 9 conditions |
| 4 | Do safety margins keep robots apart under noisy sensing? | Up to medium noise. Criterion not met: 2 collisions at high noise |
| 5 | Do results hold on rigid-body physics? Can we show it? | Times within 1-8%; five demo videos |

## Run it

```bash
uv sync --extra dev
uv run orbis-dca run degraded --seed 0
uv run orbis-dca compare --teams 12 30 --profiles constrained sparse --seeds 4 --out /tmp/compare.json
uv run orbis-dca compare --teams 12 --profiles constrained --noise medium \
  --policies dca dca_robust --seeds 2 --out /tmp/noise.json
uv run orbis-dca search --teams 10 --profiles dead_zone \
  --policies joint motion comm_forward --seeds 2 --out /tmp/search.json
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 uv run --extra dev pytest -q
```

The pytest variable stops a system-wide ROS 2 install from injecting its plugins.

Physics and videos need the `viz` extra and ffmpeg. The Blender render also needs Blender on
the path.

```bash
uv sync --extra dev --extra viz
MUJOCO_GL=egl uv run python scripts/run_phase5_physics.py --out results/phase5
MUJOCO_GL=egl uv run python scripts/make_media.py
```

### Reproducing the held-out evaluations

Each script runs from a clean checkout and writes the commit and the count of uncommitted
source changes to `MANIFEST.txt` in its output folder. The analysis scripts take the JSON
files and write `comparison.md`.

| Phase | Command | Runs | Wall time |
| --- | --- | ---: | --- |
| 2 | `WORKERS=12 ./scripts/run_phase2.sh` | 1,120 | about 80 min |
| 3 | `WORKERS=5 ./scripts/run_phase3.sh` | 1,000 | about 2 h 20 min |
| 4 | `WORKERS=5 ./scripts/run_phase4.sh` | 420 | about 30 min |

```bash
uv run python scripts/analyze_phase3.py results/phase3/heldout_small.json \
  results/phase3/heldout_large.json --out results/phase3/comparison.md
```

On a laptop, more than about 5 workers can be slower overall because the CPU throttles.

## The missions

### Assembly (Phases 1, 2, 4, 5)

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

### Search and report (Phase 3)

This mission follows the public reference scenario in the DARPA Unison solicitation
(DARPA-PS-27-06, Appendix 1), with the simplifications listed under Limitations.

- Each sector has 2 UGVs and 8 UAVs. Half the UAVs carry an EO camera and half an IR camera;
  UGVs carry both. Teams of 10, 20, or 50 robots search 1, 2, or 5 sectors that fan out from
  a command center.
- Each sector hides 10 persons and 5 decoys. A decoy shows up on only one sensor type.
- A report counts only if EO and IR detections from two different robots agree within 50 m
  and the report reaches the command center. The mission lasts up to 6 hours.
- UAV radios reach 0.8 km and UGV and command-center radios reach 3.2 km, sharing 1 kbps.
- UAVs fly for 30 minutes and recharge for 45 minutes on UGV docks, 4 per UGV. UGVs drive
  marked trails at 3 km/h with a 16 km travel budget.
- Robots do not know in advance about dead zones, radio-blocking ridges, a blocked trail,
  three wind shifts, one IR camera failure, or one UAV battery failure per sector.

| Profile | Loss | Rate | Dead zones per sector | Other |
| --- | --- | --- | --- | --- |
| `clear` | 5% | 1 kbps | 0 | |
| `dead_zone` | 10% | 1 kbps | 1, radius 0.9-1.2 km | |
| `multi_zone` | 10% | 1 kbps | 3, radius 0.5-0.8 km | |
| `harsh` | 25% | 0.5 kbps | 3, radius 0.6-0.9 km | True radio range is 80% of the range robots are told |

The policies form a two-by-two design:

| Policy | Motion adapts to communication | Communication adapts to value |
| --- | --- | --- |
| `fixed_forward`, `fixed_forward_slow`, `fixed_linked` | No | No |
| `comm_forward`, `comm_linked` | No | Yes |
| `motion`, `motion_slow` | Yes | No |
| `joint` | Yes | Yes, plus coupling between the two |
| `scripted_relay` | No (one UGV forward, one holds the link) | No |
| `cbba` | No (scripted relay staging) | No; tasks allocated with the Consensus-Based Bundle Algorithm |

Motion adaptation lets UAVs choose to deliver evidence or act as a relay, and lets UGVs
decide whether to carry reports back into radio range. Communication adaptation sends each
item by its estimated value per byte instead of on a timer.

## Results

### Phase 2: scaling the assembly mission

The evaluation covers commit `0f0dc33`, which includes the collision fix, on held-out seeds
200-209. There are 1,120 runs: 10 seeds per condition for 12, 30, and 51 robots, and 5 seeds
per condition for 99 robots. Full tables are in
[results/phase2_safety/comparison.md](results/phase2_safety/comparison.md).

| Policy | Missions completed | Collisions |
| --- | ---: | ---: |
| ORBİS-DCA | 140/140 | 0 |
| Message-value only (DCA without action-communication coupling) | 140/140 | 0 |
| Event-triggered gossip, three rates | 140/140 each | 0 |
| Fixed-rate auction | 119/140 | 0 |
| Centralized coordinator, two rates | 83-84/140 | 0 |

- **No collisions occurred in any of the 1,120 runs.** All policies share the fixed planner
  and safety filter. Before the fix, 90% of 99-robot DCA runs had a collision.
- **DCA helps most on sparse networks and in the largest contested team.** On sparse networks
  with 30, 51, and 99 robots it was 6-22% faster than the fastest gossip variant with 4-43%
  less data. In the 99-robot contested condition it was 16% faster with 44% less data.
- **DCA is not uniformly better.** The auction was clearly faster with 30 and 99 robots on the
  constrained network, but sent about 6 and 9 times more data. On constrained networks with
  12 to 51 robots, DCA used 9-29% more data than the fastest gossip variant with no clear
  speed gain.
- **Coupling motion and communication did not help here.** DCA with coupling matched the
  message-value-only version. This is why Phase 3 tests the coupling on its own mission.

The earlier evaluation of commit `900a349`, before the collision fix, is kept in
[results/phase2/comparison.md](results/phase2/comparison.md).

### Phase 3: joint motion and communication adaptation

The protocol in [docs/phase3_protocol.md](docs/phase3_protocol.md) was committed before the
runs. The evaluation covers frozen commit `99c7cdd` on held-out seeds 300-309, or 300-304 for
50 robots: 1,000 runs. Full tables are in
[results/phase3/comparison.md](results/phase3/comparison.md).

The primary measure is mean report time, with unreported persons counted at 6 hours. The
criterion required the joint policy to be clearly faster than both the best motion-only and
the best communication-only variant in at least 5 of the 9 dead-zone conditions.
**It was met in 1 of 9 (50 robots, `harsh`), so the criterion was not met.** The
development seeds had predicted this.

What the evaluation supports:

- **No collisions occurred in any of the 1,000 runs.**
- **Joint adaptation matches motion adaptation with far less data.** Its report times were
  within about 10% of the fastest motion-only variant in every condition. It sent 0.11-0.20
  times that variant's data in 11 of 12 conditions and 0.43 times in the other.
- **Reports reach the command center sooner after confirmation than with `comm_forward`.**
  The mean delay was 28-51% lower in all 9 dead-zone conditions. This average covers only
  persons who were reported, and it is not a paired test.
- **Joint adaptation was clearly faster than our CBBA in 9 of 12 conditions** with a tenth to
  a fifth of the data. That CBBA is our own simplified implementation.

What the evaluation does not support:

- **Joint adaptation is not faster than the better single adaptation.** Against the fastest
  motion-only and communication-only variants, time ratios ranged from 0.88 to 1.08, and most
  intervals included 1. It was clearly slower than `motion` once (10 robots, `harsh`).
- **It sometimes reports fewer persons.** With 10 and 20 robots on `harsh`, it reported
  84% and 82% of persons; `comm_forward` reported 96% and 95%.
- **UAV energy management degrades at 50 robots.** Every policy lost 1.8-8.2 UAVs per run
  to empty batteries, out of 40, on top of the 5 injected failures. The joint policy lost
  4.0-7.0 in the dead-zone conditions.

Staging a UGV to hold the radio link (`fixed_linked`, `comm_linked`) cost far more than it
gained: those policies reported 37-84% of persons, compared with 88-100% for the same
policies with forward staging.

### Phase 4: noisy sensing on the assembly mission

Phase 2 assumed perfect self-localization and proximity sensing. Phase 4 adds a drifting
self-position bias, per-step jitter, noise on sensed neighbor offsets, missed detections,
and at medium and high noise a one-step sensing delay. The `_robust` policies widen their
safety margins by three standard deviations plus the distance a neighbor can close during
the delay, and they keep tracking a neighbor through one missed scan. Robots know the noise
specification but not the errors.

| Level | Position bias (m) | Jitter (m) | Neighbor noise (m) | Missed scans | Delay |
| --- | ---: | ---: | ---: | ---: | ---: |
| `low` | 0.03 | 0.02 | 0.05 | 5% | none |
| `medium` | 0.08 | 0.04 | 0.10 | 15% | 1 step |
| `high` | 0.15 | 0.08 | 0.20 | 30% | 1 step |

The evaluation covers frozen commit `a09fad2` on seeds 400-404, with 12 and 30 robots on the
`constrained` and `contested` networks: 420 runs. The criterion required zero collisions for
the robust policies at every noise level. **Two robust runs at high noise collided, so the
criterion was not met.** See [docs/phase4_protocol.md](docs/phase4_protocol.md) and
[results/phase4/comparison.md](results/phase4/comparison.md).

| Noise | Collisions per run without margins | Collisions per run with margins | Time cost of margins |
| --- | ---: | ---: | --- |
| `low` | 0.05-0.20 | 0 | 0-3% |
| `medium` | 1.6-2.75 | 0 | 5-12% |
| `high` | 6.8-10.6 | 0-0.05 | 34-49% |

- Without margins, the 180 noisy runs had 664 collisions. With margins, 180 runs had 2.
- At high noise, robots spent 37-54 s per run working on a component that had been knocked
  out of place, with or without margins. Margins do not address this.

### Phase 5: rigid-body physics and demonstrations

[scripts/run_phase5_physics.py](scripts/run_phase5_physics.py) runs the same policies and
seeds on the point-mass world and on MuJoCo rigid bodies with force-limited thrust and real
contact. The check covers commit `98101c4` on seeds 500-519, with 160 runs. Results are in
[results/phase5/physics.md](results/phase5/physics.md).

- Every run completed on both backends.
- Completion times differed by about 1% on the 3-robot missions and by 1-8% with 12 and 18
  robots, mostly slower on MuJoCo.
- MuJoCo produced one collision in 20 runs of the 3-robot `degraded` mission. The point-mass
  world had none.

The videos in [media/](media) are renders of simulations, not hardware:

| File | Shows |
| --- | --- |
| `assembly_3_robots_mujoco.mp4` | Phase 1 mission on the degraded network, MuJoCo |
| `assembly_18_robots_mujoco.mp4` | 18 robots on the constrained network, MuJoCo |
| `assembly_18_robots_blender.mp4` | The same mission and seed, exported from MuJoCo and rendered in Blender Eevee |
| `search_10_robots_dead_zone.mp4` | Joint policy, 10 robots, one dead zone; 10 of 10 persons reported |
| `search_50_robots_multi_zone.mp4` | Joint policy, 50 robots, three dead zones per sector; 49 of 50 reported |

## Code map

| Path | Responsibility |
| --- | --- |
| `src/orbis_dca/scenario.py` | Robots, tasks, structure, Phase 1 networks, and sensing-noise levels |
| `src/orbis_dca/scaled.py` | Procedural multi-bay missions and Phase 2 network profiles |
| `src/orbis_dca/world.py` | Ground truth, noisy sensing, task progress, and safety accounting |
| `src/orbis_dca/comms.py` | Bandwidth, delay, loss, occlusion, range, and outages |
| `src/orbis_dca/policy.py` | Shared coordination, fixed-rate auction, safety filter, robust margins |
| `src/orbis_dca/baselines.py` | Event-triggered gossip and centralized coordinator |
| `src/orbis_dca/dca.py` | ORBİS-DCA joint action and communication policy |
| `src/orbis_dca/experiments.py` | Assembly policy registry and experiment matrix |
| `src/orbis_dca/sim.py` | Episode loop and trajectory hash |
| `src/orbis_dca/search/mission.py` | Search mission generator, terrain, radio profiles |
| `src/orbis_dca/search/radio.py` | Packets, sizes, range, dead zones, and ridge occlusion |
| `src/orbis_dca/search/world.py` | Search ground truth: motion, wind, docking, sensing, faults |
| `src/orbis_dca/search/policy.py` | Search policies, including the joint adaptation |
| `src/orbis_dca/search/cbba.py` | CBBA baseline |
| `src/orbis_dca/search/run.py` | Command center, episode loop, policy registry, and matrix |
| `src/orbis_dca/physics/mujoco_world.py` | MuJoCo backend for the assembly world |
| `src/orbis_dca/viz/` | MuJoCo and matplotlib video rendering |
| `scripts/` | Held-out evaluations, analyses, Blender replay, and media |
| `docs/` | Pre-registered evaluation protocols |

## Limitations

General:

- Everything runs in simulation. Network, sensor, and vehicle parameters are engineering
  assumptions, not measurements of real hardware.
- All baselines are our own implementations. CBBA uses a bundle of 3 tasks and a reduced
  candidate list, so it is not a tuned reference implementation.
- Intervals are not corrected for testing many conditions, so a few individual differences
  may be chance. Conditions with 5 seeds have less reliable intervals.

Assembly:

- Phase 2's zero-collision result holds only with perfect sensing. Under noise, margins keep
  robots apart up to medium noise but not reliably at high noise.
- Robots still work on knocked-out components for about 2-3 s per run, and for 37-54 s at
  high sensing noise, because the news takes time to reach them.
- MuJoCo robots are spheres. There is no manipulation, grasping, or adhesion model.

Search:

- Terrain, trails, ridges, and dead zones are synthetic. The area is compressed relative to
  the reference scenario so that UAVs can complete sorties against the reference wind.
- Detections carry the true object identity, so there is no data-association problem.
- The mission and policies were tuned on seeds 0-3. The sector layout was changed before the
  held-out runs because 50-robot missions were infeasible in development.
- UAVs run out of battery more often at 50 robots, in every policy.
