# Phase 6 evaluation protocol

Written and committed before the held-out runs.

## Question

Robots on a space station are not drones. ORBİS station robots are 1.5 m six-axis arms with a
switchable electromagnetic foot at each end. They walk end over end on ferromagnetic discs set
into the deck, walls and overhead, and carry swappable tool heads (gripper, fastener, camera).

In a corridor outfitting mission done by a mixed team of these arms, does ORBİS orchestration
keep the work going when the station network degrades, without any contact between arms or
with the structure? We compare it against a central station coordinator, against broadcasting
all state on a timer, and against itself with relay hand-offs.

This is a simulation. The arms, discs, tools and units are concept designs. Nothing here has
been built or tested in hardware.

## Mission

Defined in `src/orbis_dca/station/`. A 2 m x 2 m corridor, 12 m long, with discs on a 0.5 m
grid on all four surfaces. A team of 4 robots outfits 2 sites, and a team of 8 outfits 4. For
each site:

1. inspect the receptacle (camera); if the inspection finds it is needed, prepare it (fastener);
2. carry the unit from stowage at the hatch end to the site, one pick and place at a time;
3. one robot puts the unit into the receptacle and holds it (gripper) while another fastens a
   side flange (fastener) at the same time;
4. verify the installed unit (camera).

Robots start with two of the three tools and swap at tool racks at either end. Every mission
injects, unannounced: 3% of discs that fail to latch, prep needed at each site with
probability 0.4, one tool failure, and one robot that stops responding between 250 and 700 s.

A failing robot's low-level safety layer finishes the step it is on, setting down any unit it
carries, and stops with both feet latched; a robot holding a unit in a receptacle stops there
and keeps clamping it. This is a modelling assumption about the arm's fail-safe behaviour.

## Network profiles

| Profile | Range | Loss | Rate per robot | Other |
| --- | ---: | ---: | ---: | --- |
| `nominal` | 30 m | 1% | 4 kB/s | |
| `constrained` | 5 m | 15% | 600 B/s | |
| `contested` | 3.5 m | 30% | 300 B/s | A quarter of the team loses its radio for 10 s in every 30 s window |

The station coordinator's radio sits at the hatch end of the corridor.

## Policies

All policies use the same onboard controller: disc-graph path planning, swept-volume safety
checks against sensed arms and units (within 3 m, no radio needed), a local make-way signal,
and the same tool-swap and transport skills. They differ only in how work is shared and
allocated.

| Name | Allocation | Messaging |
| --- | --- | --- |
| `orbis` | Each robot claims the task it can do at the lowest weighted cost; a claim's cost grows while its holder makes no progress, so teammates take over; claims expire | Facts sent when they change, most important first, news forwarded once, mission state re-sent to a teammate heard again after 20 s |
| `orbis_relay` | As `orbis`, plus relay hand-offs: idle grippers wait ahead of a carried unit to take it over | As `orbis` |
| `gossip_1s`, `gossip_3s` | As `orbis` | Every robot broadcasts every fact every 1 s or 3 s |
| `central` | A station coordinator assigns tasks greedily by weighted cost | Robots report every 1 s and forward news once, so reports and assignments travel over the same multi-hop network; mission state is re-sent on reconnection; a robot out of touch for 20 s heads back toward the station radio |

Development (seeds 0-3) showed relay hand-offs slowing the team in every condition, so `orbis`
runs without them and `orbis_relay` is reported as an ablation. During development the central
baseline was also given the same reconnection and multi-hop behaviour as `orbis`, so that the
comparison is between who decides, not who can be heard.

## What development showed

Recorded here so the held-out results can be read against it. In the last full development
sweep (seeds 0-3, 120 runs, on the code one fix before the frozen commit), ORBİS completed 22
of 24 runs, and both failures were blocked runs. Mean data per robot was 54 kB for ORBİS,
368 kB for 1 s gossip, 201 kB for 3 s gossip and 60 kB for the central coordinator. One central
run had a 1.1 cm arm contact: a foot resting beside a stowed unit ended up inside the volume of
the teammate that picked the unit up. The frozen code keeps feet off such discs; that run and
the six baseline runs that had failed for other reasons all completed on the frozen code.
Run through `scripts/analyze_phase6.py`, the development data met the safety and reliability
parts of the primary criterion below but only 1 of 4 degraded-network conditions in part 3:
ORBİS was clearly slower than 1 s gossip in both 4-robot degraded conditions, and not clearly
faster than the central coordinator in three of them. The primary criterion is kept as it was
drafted, so it is expected to fail. The secondary criterion was added after this development
result and before any held-out run; it states the claim the development data supports, and the
development data met it in all 6 conditions.

## Seeds

- Development and tuning used seeds 0-3 only.
- Held-out evaluation uses seeds 600-609 for every team size, profile and policy.
- The code is frozen at the commit recorded in the results manifest. Nothing is tuned after
  the held-out runs.

## Measures

- **Completion:** all sites verified within 3600 s.
- **Time:** completion time, or 3600 s for runs that did not finish.
- **Data:** kilobytes sent per robot.
- **Safety:** robot-robot contacts (arms and the units they carry) and contacts between an
  arm's wrists or links and the corridor structure or a unit standing on a disc or in a site,
  counted as events; minimum arm-to-arm clearance. Feet touching a unit they pick up or set
  down are intended and not counted.
- **Blocked runs:** a failed run is classed as blocked when the failed robot physically
  overlaps every posture for the next operation on an unfinished site, so that no policy could
  finish it. Blocked runs count as failures; they are also reported separately.

Comparisons are paired by seed. Each reports the geometric mean of the per-seed ratio
(ORBİS divided by the other policy) with a 95% bootstrap interval. A difference counts as clear
only when the interval excludes 1. There is no correction for testing many conditions.

## Success criterion

ORBİS succeeds if all three hold:

1. **Safety:** no robot-robot or robot-structure contact in any held-out ORBİS run.
2. **Reliability:** in each of the 6 conditions (2 team sizes x 3 profiles), ORBİS completes at
   least 80% of the runs that were possible (not blocked).
3. **Degraded networks:** in at least 3 of the 4 `constrained` and `contested` conditions,
   ORBİS is clearly faster than the central coordinator, not clearly slower than 1 s gossip,
   and sends clearly less data than 1 s gossip.

If the criterion is not met, the claim is not supported by this experiment, and the results
are reported as they are.

## Secondary criterion

Written after the development results above and before the held-out runs. ORBİS meets it if,
in every one of the 6 conditions:

1. it sends clearly less data per robot per minute of run than both 1 s and 3 s gossip (a rate,
   so that failed runs talking until the horizon do not count twice), and
2. it completes no fewer of the possible runs than the best policy in that condition, less one.

## Analysis

`scripts/analyze_phase6.py` produces `results/phase6/comparison.md` from the held-out results.
