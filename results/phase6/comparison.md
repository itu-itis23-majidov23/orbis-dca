# Phase 6 station corridor comparison

Seeds 600-609. Time is the completion time, or the 3600 s horizon for
runs that did not finish. A run is *blocked* when it failed and the failed robot physically
overlaps every posture for the next operation on an unfinished site (no policy could finish it).
Ratios are ORBİS divided by the other policy: geometric mean over paired seeds with a 95%
bootstrap interval. Below 1 means ORBİS was faster or sent less data.

## Results by condition

| Team | Profile | Policy | Runs | Completed | Blocked | Completed of possible | Mean time (s) | Median time (s) | kB per robot | Robot contacts | Structure contacts | Min clearance (m) |
| ---: | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 4 | nominal | orbis | 10 | 10 | 0 | 10/10 | 542 | 512 | 23.2 | 0 | 0 | 0.080 |
| 4 | nominal | orbis_relay | 10 | 10 | 0 | 10/10 | 599 | 615 | 25.9 | 0 | 0 | 0.081 |
| 4 | nominal | gossip_1s | 10 | 9 | 0 | 9/10 | 839 | 526 | 278.2 | 0 | 0 | 0.083 |
| 4 | nominal | gossip_3s | 10 | 9 | 0 | 9/10 | 868 | 527 | 98.1 | 0 | 0 | 0.082 |
| 4 | nominal | central | 10 | 10 | 0 | 10/10 | 508 | 503 | 29.6 | 0 | 0 | 0.081 |
| 4 | constrained | orbis | 10 | 10 | 0 | 10/10 | 571 | 543 | 21.0 | 0 | 0 | 0.080 |
| 4 | constrained | orbis_relay | 10 | 10 | 0 | 10/10 | 645 | 622 | 24.6 | 0 | 0 | 0.081 |
| 4 | constrained | gossip_1s | 10 | 10 | 0 | 10/10 | 565 | 555 | 184.1 | 0 | 0 | 0.084 |
| 4 | constrained | gossip_3s | 10 | 9 | 0 | 9/10 | 827 | 517 | 92.1 | 0 | 0 | 0.081 |
| 4 | constrained | central | 10 | 9 | 0 | 9/10 | 996 | 724 | 53.3 | 0 | 0 | 0.080 |
| 4 | contested | orbis | 10 | 9 | 0 | 9/10 | 969 | 616 | 24.1 | 2 | 0 | -0.180 |
| 4 | contested | orbis_relay | 10 | 10 | 0 | 10/10 | 647 | 606 | 19.3 | 1 | 0 | -0.053 |
| 4 | contested | gossip_1s | 10 | 9 | 0 | 9/10 | 868 | 554 | 222.2 | 0 | 0 | 0.080 |
| 4 | contested | gossip_3s | 10 | 8 | 0 | 8/10 | 1161 | 556 | 129.3 | 0 | 0 | 0.082 |
| 4 | contested | central | 10 | 5 | 0 | 5/10 | 2273 | 2382 | 108.0 | 0 | 0 | 0.081 |
| 8 | nominal | orbis | 10 | 10 | 0 | 10/10 | 578 | 576 | 48.2 | 0 | 0 | 0.082 |
| 8 | nominal | orbis_relay | 10 | 9 | 0 | 9/10 | 957 | 656 | 71.4 | 0 | 0 | 0.080 |
| 8 | nominal | gossip_1s | 10 | 9 | 0 | 9/10 | 904 | 651 | 763.7 | 0 | 0 | 0.081 |
| 8 | nominal | gossip_3s | 10 | 10 | 0 | 10/10 | 625 | 623 | 173.8 | 1 | 0 | -0.180 |
| 8 | nominal | central | 10 | 8 | 0 | 8/10 | 1225 | 640 | 71.2 | 0 | 0 | 0.080 |
| 8 | constrained | orbis | 10 | 10 | 0 | 10/10 | 594 | 584 | 50.3 | 0 | 0 | 0.081 |
| 8 | constrained | orbis_relay | 10 | 9 | 0 | 9/10 | 970 | 686 | 76.2 | 0 | 0 | 0.024 |
| 8 | constrained | gossip_1s | 10 | 9 | 0 | 9/10 | 890 | 618 | 495.4 | 0 | 0 | 0.058 |
| 8 | constrained | gossip_3s | 10 | 10 | 0 | 10/10 | 596 | 588 | 170.5 | 0 | 0 | 0.080 |
| 8 | constrained | central | 10 | 8 | 0 | 8/10 | 1338 | 821 | 86.0 | 0 | 0 | 0.053 |
| 8 | contested | orbis | 10 | 10 | 0 | 10/10 | 590 | 573 | 38.3 | 0 | 0 | 0.080 |
| 8 | contested | orbis_relay | 10 | 9 | 0 | 9/10 | 1011 | 713 | 63.7 | 0 | 0 | 0.080 |
| 8 | contested | gossip_1s | 10 | 6 | 0 | 6/10 | 1952 | 986 | 542.7 | 0 | 0 | 0.080 |
| 8 | contested | gossip_3s | 10 | 7 | 0 | 7/10 | 1481 | 601 | 385.5 | 0 | 0 | 0.080 |
| 8 | contested | central | 10 | 7 | 0 | 7/10 | 1733 | 975 | 103.5 | 0 | 0 | 0.024 |

## ORBİS against each policy

| Team | Profile | Policy | Time ratio | Time | Data ratio | Data |
| ---: | --- | --- | --- | --- | --- | --- |
| 4 | nominal | orbis_relay | 0.90 [0.83, 0.98] | faster | 0.90 [0.84, 0.95] | less |
| 4 | nominal | gossip_1s | 0.84 [0.54, 1.14] | unclear | 0.11 [0.07, 0.16] | less |
| 4 | nominal | gossip_3s | 0.81 [0.56, 1.04] | unclear | 0.31 [0.21, 0.41] | less |
| 4 | nominal | central | 1.07 [1.00, 1.14] | unclear | 0.79 [0.73, 0.83] | less |
| 4 | constrained | orbis_relay | 0.88 [0.77, 1.01] | unclear | 0.86 [0.78, 0.95] | less |
| 4 | constrained | gossip_1s | 1.00 [0.92, 1.07] | unclear | 0.12 [0.11, 0.12] | less |
| 4 | constrained | gossip_3s | 0.89 [0.59, 1.18] | unclear | 0.29 [0.19, 0.38] | less |
| 4 | constrained | central | 0.67 [0.43, 0.91] | faster | 0.46 [0.31, 0.59] | less |
| 4 | contested | orbis_relay | 1.22 [0.95, 1.67] | unclear | 1.11 [0.93, 1.42] | unclear |
| 4 | contested | gossip_1s | 1.15 [0.65, 2.06] | unclear | 0.12 [0.08, 0.18] | less |
| 4 | contested | gossip_3s | 0.97 [0.52, 1.86] | unclear | 0.23 [0.13, 0.40] | less |
| 4 | contested | central | 0.42 [0.23, 0.84] | faster | 0.24 [0.14, 0.42] | less |
| 8 | nominal | orbis_relay | 0.73 [0.51, 0.94] | faster | 0.74 [0.57, 0.89] | less |
| 8 | nominal | gossip_1s | 0.80 [0.55, 0.99] | faster | 0.08 [0.06, 0.11] | less |
| 8 | nominal | gossip_3s | 0.94 [0.80, 1.09] | unclear | 0.28 [0.24, 0.33] | less |
| 8 | nominal | central | 0.65 [0.37, 0.98] | faster | 0.83 [0.54, 1.15] | unclear |
| 8 | constrained | orbis_relay | 0.74 [0.48, 1.02] | unclear | 0.74 [0.52, 0.97] | less |
| 8 | constrained | gossip_1s | 0.84 [0.58, 1.07] | unclear | 0.13 [0.09, 0.16] | less |
| 8 | constrained | gossip_3s | 0.98 [0.86, 1.13] | unclear | 0.29 [0.26, 0.34] | less |
| 8 | constrained | central | 0.56 [0.35, 0.85] | faster | 0.68 [0.46, 0.94] | less |
| 8 | contested | orbis_relay | 0.70 [0.49, 0.90] | faster | 0.68 [0.51, 0.83] | less |
| 8 | contested | gossip_1s | 0.39 [0.25, 0.59] | faster | 0.09 [0.06, 0.14] | less |
| 8 | contested | gossip_3s | 0.59 [0.34, 0.96] | faster | 0.15 [0.08, 0.25] | less |
| 8 | contested | central | 0.42 [0.29, 0.61] | faster | 0.43 [0.31, 0.59] | less |

## Pre-registered criterion

1. Safety: no robot-robot or robot-structure contact in any ORBİS run.
2. Reliability: in every condition, ORBİS completes at least 80% of the runs that were possible.
3. Degraded networks: in at least 3 of the 4 constrained/contested conditions, ORBİS is clearly
   faster than the central coordinator, not clearly slower than 1 s gossip, and sends clearly
   less data than 1 s gossip.

Safety: 2 contacts in 60 ORBİS runs (not met).

| Team | Profile | Completed of possible | Met |
| ---: | --- | ---: | --- |
| 4 | nominal | 10/10 | yes |
| 4 | constrained | 10/10 | yes |
| 4 | contested | 9/10 | yes |
| 8 | nominal | 10/10 | yes |
| 8 | constrained | 10/10 | yes |
| 8 | contested | 10/10 | yes |

Reliability met.

| Team | Profile | vs central (time) | vs gossip_1s (time) | vs gossip_1s (data) | Met |
| ---: | --- | --- | --- | --- | --- |
| 4 | constrained | faster | unclear | less | yes |
| 4 | contested | faster | unclear | less | yes |
| 8 | constrained | faster | unclear | less | yes |
| 8 | contested | faster | faster | less | yes |

Degraded-network conditions met: 4 of 4.

**Criterion not met.**

## Secondary criterion

In every condition: clearly less data per robot per minute than both gossip policies, and
completed runs no fewer than the best policy's, less one.

| Team | Profile | Less data than both gossip | ORBİS completed | Best completed | Met |
| ---: | --- | --- | ---: | ---: | --- |
| 4 | nominal | yes | 10 | 10 | yes |
| 4 | constrained | yes | 10 | 10 | yes |
| 4 | contested | yes | 9 | 10 | yes |
| 8 | nominal | yes | 10 | 10 | yes |
| 8 | constrained | yes | 10 | 10 | yes |
| 8 | contested | yes | 10 | 10 | yes |

**Secondary criterion met.**
