# Phase 4 evaluation protocol

Written and committed before the held-out runs.

## Question

The Phase 2 collision fix was evaluated with perfect self-localization and perfect proximity
sensing. Does the safety filter still prevent collisions when sensing is noisy, delayed, and
drops neighbors? If not, do safety margins sized from the sensor specification restore it,
and what do they cost?

## Sensing model

Defined in `src/orbis_dca/scenario.py` as `NOISE_LEVELS`. Robots know these values, as they
would know a sensor datasheet.

| Level | Self-position drift (std) | Self-position jitter (std) | Neighbor offset error (std) | Missed neighbors | Scan age |
| --- | ---: | ---: | ---: | ---: | ---: |
| `none` | 0 | 0 | 0 | 0% | 0 |
| `low` | 0.03 m | 0.02 m | 0.05 m | 5% | 0 |
| `medium` | 0.08 m | 0.04 m | 0.10 m | 15% | 0.2 s |
| `high` | 0.15 m | 0.08 m | 0.20 m | 30% | 0.2 s |

Self-position drift varies slowly, with a 10 s correlation time. Proximity sensing measures
offsets from the robot, so the robot's own position error cancels in neighbor offsets but not
in its distance to the structure. Robots have a 0.35 m radius.

## Policies

- `dca`, `event_gossip_1s`, and `auction`, unchanged from Phase 2.
- `dca_robust`, `event_gossip_1s_robust`, and `auction_robust`: the same, with neighbor
  keep-out distance increased by three standard deviations of neighbor error plus the distance
  two robots can close during one stale scan, structure margins increased by three standard
  deviations of self-position error, and neighbors kept for one step after they drop out of a
  scan. With no noise these are identical to the originals, so they are run only with noise.

## Conditions and seeds

- Teams of 12 and 30 robots, `constrained` and `contested` network profiles.
- Held-out seeds 400-404. Phase 4 development used seeds 0-1 only.
- Noise-free runs of the original policies reproduce the committed Phase 2 trajectory hashes.

## Measures

- **Primary:** collisions per run, counting robot-robot and robot-structure contacts.
- **Secondary:** mission completion, completion time, and unsafe contact time.

## Success criterion

The robust variants succeed if they have zero collisions in every held-out run at every noise
level. Their time cost is reported as the paired ratio against the same policy without
margins at the same noise level. If any robust run collides, the claim is not supported.
