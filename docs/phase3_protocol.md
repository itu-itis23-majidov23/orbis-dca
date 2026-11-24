# Phase 3 evaluation protocol

This protocol was written and committed before the held-out runs. It fixes what will be
measured, what counts as success, and which seeds are used, so the result cannot be
shaped after the fact.

## Question

Does adapting motion and communication together get reports to the command center
sooner than adapting either one alone, in a search-and-report mission with hidden
communication dead zones?

## Mission

The mission is defined in `src/orbis_dca/search/mission.py`. Each sector has 2 UGVs, 8 UAVs,
10 persons, and 5 decoys. Teams have 10, 20, or 50 robots, which is 1, 2, or 5 sectors.

| Profile | Loss | Rate | Dead zones per sector | Other |
| --- | --- | --- | --- | --- |
| `clear` | 5% | 1 kbps | 0 | |
| `dead_zone` | 10% | 1 kbps | 1, radius 0.9-1.2 km | |
| `multi_zone` | 10% | 1 kbps | 3, radius 0.5-0.8 km | |
| `harsh` | 25% | 0.5 kbps | 3, radius 0.6-0.9 km | True radio range is 80% of the range robots are told |

Every mission also has one blocked trail per sector, three wind shifts, one IR sensor
failure, and one UAV battery failure, as in the reference scenario. Robots know none of these
in advance.

## Policies

| Name | Motion adapts to communication | Communication adapts to value | Notes |
| --- | --- | --- | --- |
| `fixed_forward`, `fixed_forward_slow`, `fixed_linked` | No | No | Two UGV staging plans; 6 s or 24 s broadcast period |
| `comm_forward`, `comm_linked` | No | Yes | |
| `motion`, `motion_slow` | Yes | No | 6 s or 24 s broadcast period |
| `joint` | Yes | Yes | Adds the coupling terms between the two |
| `scripted_relay` | No | No | One UGV forward, one holding the link |
| `cbba` | No | No | Consensus-Based Bundle Algorithm task allocation, scripted relay staging |

Each single-adaptation class is run at more than one setting. For each condition, the joint
policy is compared with the variant in that class that had the lowest mean report time on the
held-out runs themselves. This picks the baseline's best setting after seeing the results, so
it favors the baselines.

## Seeds

- Development and tuning used seeds 0-3 only.
- Held-out evaluation uses seeds 300-309 for 10 and 20 robots, and 300-304 for 50 robots.
- The code is frozen at the commit recorded in the results manifest. Nothing is tuned after
  the held-out runs.

## Measures

- **Primary: mean report time.** For each person, the time from mission start until a valid
  report reaches the command center. A person never reported counts as the 6-hour horizon.
  This combines speed and completeness in one number.
- **Secondary:** persons reported, radio data per robot, report latency after confirmation,
  collisions between UAVs, and UAVs lost beyond the one injected battery failure.

Comparisons are paired by seed. Each comparison reports the geometric mean of the per-seed
ratio with a 95% bootstrap interval. A difference counts as clear only when the interval
excludes 1. There is no correction for testing many conditions.

## Success criterion

The joint policy succeeds if, in at least 5 of the 9 dead-zone conditions (three dead-zone
profiles at three team sizes):

1. its mean report time is clearly lower than both the best motion-only variant and the best
   communication-only variant, and
2. its data per robot is not clearly higher than the best motion-only variant.

It must also cause no collisions in any held-out run. If the criterion is not met, the joint
adaptation claim is not supported by this experiment, and the results are reported as they are.
