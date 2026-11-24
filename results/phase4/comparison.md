# Phase 4 sensing-noise comparison

Pooled over teams of 12 and 30 robots, `constrained` and `contested` profiles, and
seeds 400-404 (20 runs per row). Collisions count robot-robot plus robot-structure.

| Noise | Policy | Runs | Completed | Runs with a collision | Collisions per run | Mean time (s) | Unsafe contact (s/run) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| none | dca | 20 | 20 | 0 | 0.00 | 146 | 2.1 |
| none | event_gossip_1s | 20 | 20 | 0 | 0.00 | 156 | 2.1 |
| none | auction | 20 | 20 | 0 | 0.00 | 168 | 1.6 |
| low | dca | 20 | 20 | 1 | 0.05 | 144 | 2.1 |
| low | dca_robust | 20 | 20 | 0 | 0.00 | 149 | 2.1 |
| low | event_gossip_1s | 20 | 20 | 2 | 0.10 | 154 | 2.2 |
| low | event_gossip_1s_robust | 20 | 20 | 0 | 0.00 | 155 | 2.1 |
| low | auction | 20 | 20 | 3 | 0.20 | 175 | 1.7 |
| low | auction_robust | 20 | 20 | 0 | 0.00 | 173 | 1.7 |
| medium | dca | 20 | 20 | 16 | 2.75 | 146 | 2.6 |
| medium | dca_robust | 20 | 20 | 0 | 0.00 | 166 | 3.0 |
| medium | event_gossip_1s | 20 | 20 | 12 | 2.40 | 159 | 2.6 |
| medium | event_gossip_1s_robust | 20 | 20 | 0 | 0.00 | 178 | 3.0 |
| medium | auction | 20 | 20 | 13 | 1.60 | 176 | 2.6 |
| medium | auction_robust | 20 | 20 | 0 | 0.00 | 182 | 2.8 |
| high | dca | 20 | 20 | 17 | 10.60 | 220 | 47.2 |
| high | dca_robust | 20 | 20 | 1 | 0.05 | 328 | 50.9 |
| high | event_gossip_1s | 20 | 20 | 17 | 8.70 | 231 | 47.1 |
| high | event_gossip_1s_robust | 20 | 20 | 1 | 0.05 | 322 | 54.1 |
| high | auction | 20 | 20 | 13 | 6.80 | 307 | 37.4 |
| high | auction_robust | 20 | 20 | 0 | 0.00 | 402 | 53.2 |

## Cost of the margins

Completion time of each robust policy divided by the same policy without margins at the
same noise level, paired by team, profile, and seed (geometric mean, 95% bootstrap interval).

| Noise | Policy | Time ratio |
| --- | --- | --- |
| low | dca | 1.03 [0.98, 1.08] |
| low | event_gossip_1s | 1.00 [0.97, 1.03] |
| low | auction | 1.01 [0.97, 1.04] |
| medium | dca | 1.12 [1.08, 1.17] |
| medium | event_gossip_1s | 1.11 [1.07, 1.17] |
| medium | auction | 1.05 [1.01, 1.09] |
| high | dca | 1.49 [1.38, 1.60] |
| high | event_gossip_1s | 1.37 [1.28, 1.47] |
| high | auction | 1.34 [1.26, 1.42] |

## Criterion

Robust runs: 180, collisions: 2. Runs without margins under noise: 180, collisions: 664. Criterion not met.
