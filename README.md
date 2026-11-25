# ORBİS-DCA

Research simulator for distributed collaborative autonomy. Heterogeneous robots choose their
next action, coordination partners, and outgoing messages while the network degrades. There
are three mission families: orbital infrastructure assembly, a ground search-and-report
mission with UGVs and UAVs, and outfitting a space station corridor with walking robotic arms.

**Status:** simulation-based research prototype. Phases 1-6 and 6b are complete. Nothing has run on
hardware, and no funding or program participation is implied.

| Phase | Question | Outcome |
| --- | --- | --- |
| 1 | Can three robots finish a dependent assembly sequence over a degraded network? | Yes, 20 of 20 seeds on three networks; none finish under a full blackout |
| 2 | Does deciding what to send help at 12-99 robots? | Yes on sparse networks; no collisions in 1,120 runs |
| 3 | Does moving to communicate and choosing what to send, together, beat either alone? | No. Pre-registered criterion met in 1 of 9 conditions |
| 4 | Do safety margins keep robots apart under noisy sensing? | Up to medium noise. Criterion not met: 2 collisions at high noise |
| 5 | Do results hold on rigid-body physics? Can we show it? | Times within 1-8%; five demo videos |
| 6 | Can walking magnetic arms outfit a station corridor together over a degraded network? | No. Criterion not met: 2 contacts between arms in 60 ORBİS runs. It completed 59 of 60 and beat the coordinator on degraded networks |
| 6b | With the cause of those contacts fixed, on new seeds? | Yes. No contacts in 300 runs; ORBİS completed 60 of 60, as fast as 1 s gossip with 5-9 times less data |

## Run it

```bash
uv sync --extra dev
uv run orbis-dca run degraded --seed 0
uv run orbis-dca compare --teams 12 30 --profiles constrained sparse --seeds 4 --out /tmp/compare.json
uv run orbis-dca compare --teams 12 --profiles constrained --noise medium \
  --policies dca dca_robust --seeds 2 --out /tmp/noise.json
uv run orbis-dca search --teams 10 --profiles dead_zone \
  --policies joint motion comm_forward --seeds 2 --out /tmp/search.json
uv run orbis-dca station --teams 4 --profiles constrained --policies orbis central --seeds 2 \
  --out /tmp/station.json
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 uv run --extra dev pytest -q
```

The pytest variable stops a system-wide ROS 2 install from injecting its plugins.

Physics and videos need the `viz` extra and ffmpeg. The Blender render also needs Blender on
the path.

```bash
uv sync --extra dev --extra viz
MUJOCO_GL=egl uv run python scripts/run_phase5_physics.py --out results/phase5
MUJOCO_GL=egl uv run python scripts/make_media.py
blender -b -P scripts/station_assets.py -- assets/station   # rebuild the station part models
uv run python scripts/make_robot_model.py                    # assembled arm: STL, .blend, previews
uv run python scripts/make_station_video.py --team 8 --profile constrained --seed 0 \
  --speed 10 --out media/station_8_robots.mp4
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
| 6 | `WORKERS=10 ./scripts/run_phase6.sh` | 300 | about 3 h 50 min |
| 6b | `SEED_START=650 OUT=results/phase6b WORKERS=16 ./scripts/run_phase6.sh` | 300 | about 50 min |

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

### Station corridor (Phase 6)

Robots on a space station are not drones. ORBİS station robots are 1.5 m six-axis arms
(foot, wrist, two 0.59 m links, wrist, foot) with a switchable electromagnetic foot at each
end, in the spirit of a MagSafe puck. They walk end over end on ferromagnetic discs set into
the deck, walls and overhead on a 0.5 m grid: one foot stays latched, the other swings to the
next disc and latches, and an arm never releases its last latched foot. Each foot is a ring
electromagnet around an open centre: outer and inner steel pole rings with the coil between
them, so the holding flux closes through the disc under the ring and the centre stays free.
A tool carriage on a lead-screw actuator runs in that bore and pushes the tool head 60 mm out
through the face. The heads are a two-finger parallel gripper, whose 40 mm fingers fold flat
inside the bore and swing open once they are out of the face, a fastener and a camera,
swapped at racks.

![ORBİS foot: ring electromagnet with the gripper stowed in the open centre](assets/station/robot/end_module_face.jpg)

The mission outfits a 2 m x 2 m x 12 m corridor: 4 robots install 2 units, 8 robots install
4. For each site a camera inspects the receptacle, a fastener prepares it if needed, grippers
carry the unit from stowage by repeated pick and place on discs, one gripper puts it in the
receptacle and holds it while a fastener fastens a side flange, and a camera verifies it.
Every mission injects bad discs, prep needs, one tool failure and one robot failure, unannounced.

The simulator plans every swing with exact inverse kinematics and checks the whole swept
volume (arm and carried unit) against units within 3 m and every arm with any part within 3 m
of its own body before moving (since Phase 6b; Phase 6 used the distance between arm centres). Safety
does not depend on the radio. A robot blocked for a few seconds shows a short-range make-way signal.

| Network | Range | Loss | Rate | Other |
| --- | --- | --- | --- | --- |
| `nominal` | 30 m | 1% | 4 kB/s | |
| `constrained` | 5 m | 15% | 600 B/s | |
| `contested` | 3.5 m | 30% | 300 B/s | 25% of robots lose radio for 10 s every 30 s |

| Policy | How work is shared |
| --- | --- |
| `orbis` | Each robot claims the task it can do at the lowest weighted cost; a stalled robot's claim gets dearer, so teammates take over. Facts are sent when they change, most important first, and forwarded once |
| `orbis_relay` | `orbis` plus relay hand-offs (an idle gripper waits ahead of a carried unit); an ablation |
| `gossip_1s`, `gossip_3s` | Same allocation; every robot broadcasts every fact every 1 or 3 s |
| `central` | A station coordinator, with its radio at the hatch, assigns tasks; robots relay reports and assignments |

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
| `station_8_robots.mp4` | ORBİS, 8 walking arms on the constrained network, development seed 0; 4 units installed in 724 s with no contact. Recorded on the Phase 6 code, before the 6b fixes. Blender Eevee, 10 times real speed |

### Phase 6: station corridor

The protocol in [docs/phase6_protocol.md](docs/phase6_protocol.md) was committed before the
runs. The evaluation covers frozen commit `69fcb27` on held-out seeds 600-609: teams of 4 and
8, three networks, five policies, 300 runs. Full tables are in
[results/phase6/comparison.md](results/phase6/comparison.md).

The criterion had three parts: no contact in any ORBİS run; at least 80% of the possible runs
completed in every condition; and, in at least 3 of the 4 `constrained` and `contested`
conditions, clearly faster than the central coordinator, not clearly slower than 1 s gossip,
and clearly less data than 1 s gossip. **Two ORBİS runs had a contact between the feet of two
arms, so the criterion was not met.** The other two parts were met: ORBİS completed 59 of 60
runs, and the degraded-network part held in all 4 conditions. Development had pointed the
other way, with no ORBİS contacts and the degraded-network part met in only 1 of 4.

Completed runs, out of 10 per condition:

| Team | Network | `orbis` | `orbis_relay` | `gossip_1s` | `gossip_3s` | `central` |
| ---: | --- | ---: | ---: | ---: | ---: | ---: |
| 4 | `nominal` | 10 | 10 | 9 | 9 | 10 |
| 4 | `constrained` | 10 | 10 | 10 | 9 | 9 |
| 4 | `contested` | 9 | 10 | 9 | 8 | 5 |
| 8 | `nominal` | 10 | 9 | 9 | 10 | 8 |
| 8 | `constrained` | 10 | 9 | 9 | 10 | 8 |
| 8 | `contested` | 10 | 9 | 6 | 7 | 7 |
| | **All** | **59** | 57 | 52 | 53 | 47 |

ORBİS against the coordinator and 1 s gossip. Ratios are ORBİS divided by the other policy,
geometric means over paired seeds; runs that did not finish count as 3600 s. "Clear" means
the 95% interval excludes 1.

| Team | Network | ORBİS kB per robot | Time vs `central` | Time vs `gossip_1s` | Data vs `gossip_1s` |
| ---: | --- | ---: | --- | --- | --- |
| 4 | `nominal` | 23 | 1.07, unclear | 0.84, unclear | 0.11 |
| 4 | `constrained` | 21 | 0.67, faster | 1.00, unclear | 0.12 |
| 4 | `contested` | 24 | 0.42, faster | 1.15, unclear | 0.12 |
| 8 | `nominal` | 48 | 0.65, faster | 0.80, faster | 0.08 |
| 8 | `constrained` | 50 | 0.56, faster | 0.84, unclear | 0.13 |
| 8 | `contested` | 38 | 0.42, faster | 0.39, faster | 0.09 |

What the evaluation supports:

- **ORBİS kept the work going as the network degraded.** It completed 59 of 60 runs; the
  coordinator completed 47 and 1 s gossip 52. With 4 robots on `contested`, the coordinator
  finished 5 of 10.
- **It was clearly faster than the coordinator in 5 of 6 conditions** and level with it on
  the 4-robot `nominal` network. Much of the gap comes from coordinator runs that did not
  finish and count as 3600 s.
- **It sent 8-12 times less data than 1 s gossip and 3-7 times less than 3 s gossip**, and
  was not clearly slower than either in any condition. It was clearly faster than 1 s gossip
  with 8 robots on `nominal` and `contested`.
- **The secondary criterion was met in all 6 conditions:** clearly less data per robot per
  minute than both gossip policies, and completions within one of the best policy.
- **Relay hand-offs did not help**, as in development. `orbis` was clearly faster than
  `orbis_relay` in 3 conditions and not clearly slower in any.
- No run was blocked by the failed robot, and no arm touched the structure or a standing unit
  in any of the 300 runs.

What the evaluation does not support:

- **The swing safety check is not contact-free.** 4 of 300 runs had a contact between two
  arms: `orbis` 2, `orbis_relay` 1 and `gossip_3s` 1. Replays show the same failure each
  time. Two arms walking toward each other each start a 10 s swing while the other's centre
  is just beyond the 3 m sensing range (3.00-3.08 m), so neither checks the other, and the
  swings end on the same disc or neighbouring discs. The deepest overlap was 18 cm, two feet
  on one disc. The check uses the arms' separation when the swing starts, but two swings
  toward each other close about 2 m. The seed 600 contact happens at 84 s, before `orbis` and
  `orbis_relay` behave differently, so both runs have it. Development seeds 0-3 never
  produced it. Six runs of other policies came within the 8 cm margin without touching.
- Phase 6b below fixes the cause and re-tests on new seeds.

The protocol quotes 368 kB and 201 kB per robot for 1 s and 3 s gossip in development. Those
came from the 116 of 120 development runs finished when it was written. The full sweep in
[results/phase6/development_comparison.md](results/phase6/development_comparison.md) gives
442 kB and 262 kB. The ORBİS figures are unchanged.

### Phase 6b: swing safety fix

Phase 6b re-tests the station corridor after fixing the cause of the Phase 6 contacts. The
protocol in [docs/phase6b_protocol.md](docs/phase6b_protocol.md) was committed before the
runs. The evaluation covers frozen commit `9849c93` on held-out seeds 650-659, which no
earlier version had run, with the same mission, policies, criteria and analysis as Phase 6:
300 runs. Full tables are in [results/phase6b/comparison.md](results/phase6b/comparison.md).

Five changes were made to the controller and task execution that every policy shares:

1. **The fix for the contacts.** Before a swing, an arm checks every arm with any part within
   3 m of its own body, instead of every arm whose centre is within 3 m. The rest of a swing
   reaches at most 1.28 m beyond the arm's body (measured over 2,822 swings; the bound used is
   1.4 m, and a test checks it). Since 2 x 1.4 m + 0.08 m < 3 m, two arms that cannot see each
   other cannot meet.
2. **Four faults already in the Phase 6 code**, found in development once the first change sent
   robots along different paths:
   - picking up a unit beside another arm's foot;
   - a hanging foot trying only the six nearest discs;
   - a carrying arm retrying a hold it could not reach;
   - a swing passing a unit that another arm was picking up.

   Two of these could bring arms to 2.4 cm apart, as in two Phase 6 held-out runs.

**The criterion was met.** No run of any policy had a contact, and no two arms came closer
than the 8 cm margin. ORBİS completed all 60 of its runs, and the degraded-network part held
in all 4 conditions. The secondary criterion was met in all 6 conditions.

Completed runs, out of 10 per condition:

| Team | Network | `orbis` | `orbis_relay` | `gossip_1s` | `gossip_3s` | `central` |
| ---: | --- | ---: | ---: | ---: | ---: | ---: |
| 4 | `nominal` | 10 | 10 | 10 | 10 | 9 |
| 4 | `constrained` | 10 | 10 | 10 | 10 | 9 |
| 4 | `contested` | 10 | 10 | 10 | 10 | 6 |
| 8 | `nominal` | 10 | 9 | 10 | 10 | 9 |
| 8 | `constrained` | 10 | 10 | 10 | 9 | 9 |
| 8 | `contested` | 10 | 9 | 10 | 10 | 8 |
| | **All** | **60** | 58 | 60 | 59 | 50 |

ORBİS against the coordinator and 1 s gossip, with ratios as in Phase 6:

| Team | Network | ORBİS kB per robot | Time vs `central` | Time vs `gossip_1s` | Data vs `gossip_1s` |
| ---: | --- | ---: | --- | --- | --- |
| 4 | `nominal` | 22 | 0.77, unclear | 1.07, unclear | 0.14 |
| 4 | `constrained` | 19 | 0.60, faster | 1.05, unclear | 0.12 |
| 4 | `contested` | 15 | 0.31, faster | 1.01, unclear | 0.11 |
| 8 | `nominal` | 50 | 0.80, unclear | 1.00, unclear | 0.11 |
| 8 | `constrained` | 49 | 0.63, faster | 1.01, unclear | 0.14 |
| 8 | `contested` | 41 | 0.51, faster | 0.86, unclear | 0.19 |

What the evaluation supports:

- **The corrected check kept every arm out of every other arm's margin** in 300 runs, against
  4 contacts in 300 runs in Phase 6.
- **ORBİS matched 1 s gossip's speed with 5-9 times less data.** No time ratio against 1 s
  gossip was clearly different from 1 (0.86-1.07). It also sent 2.6-4.5 times less data than
  3 s gossip.
- **It was clearly faster than the central coordinator on every degraded network**, and level
  with it on `nominal`. The coordinator completed 50 of 60 runs, and 6 of 10 with 4 robots on
  `contested`.
- **Relay hand-offs again did not help.** `orbis` was clearly faster than `orbis_relay` in 4
  conditions and not clearly slower in any.

What it does not support:

- **ORBİS completing more runs than gossip.** With the shared faults fixed, 1 s and 3 s
  gossip completed 60 and 59 of 60, against 52 and 53 in Phase 6. The seeds differ, but on
  the same development seeds 1 s gossip went from 21 to 24 of 24 and 3 s gossip from 20 to 23
  between the Phase 6 and 6b code, so part of the Phase 6 gap most likely came from faults
  every policy shared. On this mission ORBİS's advantage over gossip is the data it sends,
  not speed or completion.
- **A guarantee.** The swing reach bound is measured over many swings, not proved for every
  possible swing.

Phase 6b exists because Phase 6 failed, and Phase 6's result stands as it was reported. The
fixes were developed on seeds 0-3 and checked against the four Phase 6 contact runs; seeds
650-659 were their first independent test.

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
| `src/orbis_dca/station/kinematics.py` | Arm kinematics, exact inverse kinematics, swing planning, capsule geometry |
| `src/orbis_dca/station/layout.py` | Corridor, disc grid, sites, tool racks, stowage |
| `src/orbis_dca/station/world.py` | Station ground truth: primitives, latching, units, faults, contact accounting |
| `src/orbis_dca/station/controller.py` | Onboard walking, reaching, swept-volume safety, make-way signal |
| `src/orbis_dca/station/policy.py` | Station orchestration: facts, claims, messaging modes, central coordinator |
| `src/orbis_dca/station/run.py` | Station missions, episode loop, policy registry, matrix |
| `src/orbis_dca/station/export.py` | Trajectory export for the Blender replay |
| `assets/station/` | Station part models (STL and Blender library), made by `scripts/station_assets.py` |
| `assets/station/robot/` | The assembled arm and its foot module as STL (mm), a Blender file and previews, made by `scripts/make_robot_model.py` |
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

Station corridor:

- The arms, discs, tools and units are concept designs; nothing has been built. Motion is
  kinematic: there are no joint torques, magnet forces, dynamics or tool physics, and
  operations take fixed times.
- Units are assumed to have a ferromagnetic base so they can be parked on discs. Whether discs
  also carry power or data is open; here they are mechanical only and all messages go by radio.
- A failing robot is assumed to finish its current step and stop latched (setting down a unit
  it carries). Runs where the stopped robot physically blocks the remaining work are counted as
  failures and flagged.
- Robots see arms, units and receptacle status lights within 3 m with no sensing error.
- Swing safety rests on a measured bound (the rest of a swing reaches at most 1.28 m beyond
  the arm, bound 1.4 m), not a proof. Before the Phase 6b fix, the check missed arms just
  beyond 3 m and had 4 contacts in 300 held-out runs.
- Only the inside of a corridor is modelled; work outside the station is not.
- The mission, controller and policies were developed on seeds 0-3, and the baselines were
  fixed and strengthened during development. All baselines are our own implementations.
