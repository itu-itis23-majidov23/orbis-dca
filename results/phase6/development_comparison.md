# Phase 6 station corridor comparison

Seeds 0-3. Time is the completion time, or the 3600 s horizon for
runs that did not finish. A run is *blocked* when it failed and the failed robot physically
overlaps every posture for the next operation on an unfinished site (no policy could finish it).
Ratios are ORBİS divided by the other policy: geometric mean over paired seeds with a 95%
bootstrap interval. Below 1 means ORBİS was faster or sent less data.

## Results by condition

| Team | Profile | Policy | Runs | Completed | Blocked | Completed of possible | Mean time (s) | Median time (s) | kB per robot | Robot contacts | Structure contacts | Min clearance (m) |
| ---: | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 4 | nominal | orbis | 4 | 4 | 0 | 4/4 | 530 | 518 | 22.9 | 0 | 0 | 0.082 |
| 4 | nominal | orbis_relay | 4 | 4 | 0 | 4/4 | 522 | 526 | 23.9 | 0 | 0 | 0.082 |
| 4 | nominal | gossip_1s | 4 | 4 | 0 | 4/4 | 548 | 549 | 175.5 | 0 | 0 | 0.082 |
| 4 | nominal | gossip_3s | 4 | 4 | 0 | 4/4 | 531 | 541 | 58.5 | 0 | 0 | 0.082 |
| 4 | nominal | central | 4 | 4 | 0 | 4/4 | 553 | 572 | 31.2 | 0 | 0 | 0.080 |
| 4 | constrained | orbis | 4 | 3 | 1 | 3/3 | 1332 | 623 | 60.1 | 0 | 0 | 0.081 |
| 4 | constrained | orbis_relay | 4 | 4 | 0 | 4/4 | 520 | 511 | 21.1 | 0 | 0 | 0.081 |
| 4 | constrained | gossip_1s | 4 | 3 | 1 | 3/3 | 1269 | 509 | 416.2 | 0 | 0 | 0.080 |
| 4 | constrained | gossip_3s | 4 | 4 | 0 | 4/4 | 567 | 570 | 66.9 | 0 | 0 | 0.081 |
| 4 | constrained | central | 4 | 4 | 0 | 4/4 | 677 | 657 | 38.4 | 0 | 0 | 0.087 |
| 4 | contested | orbis | 4 | 4 | 0 | 4/4 | 864 | 607 | 22.0 | 0 | 0 | 0.069 |
| 4 | contested | orbis_relay | 4 | 3 | 0 | 3/4 | 1403 | 702 | 25.5 | 0 | 0 | 0.084 |
| 4 | contested | gossip_1s | 4 | 4 | 0 | 4/4 | 530 | 525 | 147.4 | 0 | 0 | 0.085 |
| 4 | contested | gossip_3s | 4 | 4 | 0 | 4/4 | 635 | 563 | 76.3 | 0 | 0 | 0.081 |
| 4 | contested | central | 4 | 3 | 0 | 3/4 | 1759 | 1319 | 86.5 | 1 | 0 | -0.011 |
| 8 | nominal | orbis | 4 | 4 | 0 | 4/4 | 608 | 610 | 50.8 | 0 | 0 | 0.081 |
| 8 | nominal | orbis_relay | 4 | 4 | 0 | 4/4 | 726 | 712 | 63.6 | 0 | 0 | 0.081 |
| 8 | nominal | gossip_1s | 4 | 4 | 0 | 4/4 | 595 | 616 | 443.4 | 0 | 0 | 0.082 |
| 8 | nominal | gossip_3s | 4 | 2 | 1 | 2/3 | 2140 | 2185 | 646.0 | 0 | 0 | 0.081 |
| 8 | nominal | central | 4 | 3 | 0 | 3/4 | 1395 | 685 | 80.3 | 0 | 0 | 0.038 |
| 8 | constrained | orbis | 4 | 3 | 1 | 3/3 | 1447 | 788 | 128.4 | 0 | 0 | 0.080 |
| 8 | constrained | orbis_relay | 4 | 2 | 1 | 2/3 | 2211 | 2239 | 179.6 | 0 | 0 | 0.024 |
| 8 | constrained | gossip_1s | 4 | 2 | 0 | 2/4 | 2208 | 2236 | 1250.0 | 0 | 0 | 0.053 |
| 8 | constrained | gossip_3s | 4 | 4 | 0 | 4/4 | 661 | 630 | 190.4 | 0 | 0 | 0.080 |
| 8 | constrained | central | 4 | 4 | 0 | 4/4 | 800 | 743 | 59.0 | 0 | 0 | 0.081 |
| 8 | contested | orbis | 4 | 4 | 0 | 4/4 | 639 | 649 | 41.3 | 0 | 0 | 0.081 |
| 8 | contested | orbis_relay | 4 | 4 | 0 | 4/4 | 761 | 741 | 53.9 | 0 | 0 | 0.082 |
| 8 | contested | gossip_1s | 4 | 4 | 0 | 4/4 | 778 | 718 | 221.9 | 0 | 0 | 0.081 |
| 8 | contested | gossip_3s | 4 | 2 | 0 | 2/4 | 2072 | 2097 | 535.0 | 0 | 0 | 0.080 |
| 8 | contested | central | 4 | 4 | 0 | 4/4 | 874 | 872 | 62.0 | 0 | 0 | 0.082 |

## ORBİS against each policy

| Team | Profile | Policy | Time ratio | Time | Data ratio | Data |
| ---: | --- | --- | --- | --- | --- | --- |
| 4 | nominal | orbis_relay | 1.01 [0.88, 1.16] | unclear | 0.94 [0.81, 1.09] | unclear |
| 4 | nominal | gossip_1s | 0.96 [0.79, 1.21] | unclear | 0.13 [0.10, 0.17] | less |
| 4 | nominal | gossip_3s | 0.99 [0.88, 1.11] | unclear | 0.38 [0.33, 0.45] | less |
| 4 | nominal | central | 0.96 [0.76, 1.28] | unclear | 0.72 [0.57, 0.96] | less |
| 4 | constrained | orbis_relay | 1.75 [1.06, 4.42] | slower | 1.72 [0.95, 4.93] | unclear |
| 4 | constrained | gossip_1s | 1.12 [1.01, 1.32] | slower | 0.14 [0.12, 0.15] | less |
| 4 | constrained | gossip_3s | 1.60 [0.89, 4.25] | unclear | 0.54 [0.27, 1.78] | unclear |
| 4 | constrained | central | 1.34 [0.71, 3.42] | unclear | 0.95 [0.49, 2.81] | unclear |
| 4 | contested | orbis_relay | 0.76 [0.26, 2.00] | unclear | 0.88 [0.57, 1.45] | unclear |
| 4 | contested | gossip_1s | 1.48 [1.05, 2.40] | slower | 0.14 [0.12, 0.19] | less |
| 4 | contested | gossip_3s | 1.26 [0.76, 2.26] | unclear | 0.28 [0.18, 0.40] | less |
| 4 | contested | central | 0.52 [0.22, 1.38] | unclear | 0.28 [0.13, 0.58] | less |
| 8 | nominal | orbis_relay | 0.84 [0.76, 0.92] | faster | 0.80 [0.75, 0.86] | less |
| 8 | nominal | gossip_1s | 1.03 [0.94, 1.13] | unclear | 0.12 [0.10, 0.13] | less |
| 8 | nominal | gossip_3s | 0.39 [0.16, 0.94] | faster | 0.11 [0.05, 0.27] | less |
| 8 | nominal | central | 0.60 [0.27, 0.96] | faster | 0.79 [0.40, 1.15] | unclear |
| 8 | constrained | orbis_relay | 0.63 [0.33, 0.94] | faster | 0.66 [0.29, 1.29] | unclear |
| 8 | constrained | gossip_1s | 0.63 [0.18, 2.20] | unclear | 0.10 [0.03, 0.35] | less |
| 8 | constrained | gossip_3s | 1.65 [1.09, 3.18] | slower | 0.49 [0.32, 0.97] | less |
| 8 | constrained | central | 1.36 [0.71, 3.32] | unclear | 1.58 [0.83, 4.03] | unclear |
| 8 | contested | orbis_relay | 0.84 [0.72, 0.93] | faster | 0.77 [0.67, 0.85] | less |
| 8 | contested | gossip_1s | 0.85 [0.64, 1.14] | unclear | 0.19 [0.15, 0.25] | less |
| 8 | contested | gossip_3s | 0.46 [0.18, 1.16] | unclear | 0.12 [0.04, 0.30] | less |
| 8 | contested | central | 0.73 [0.62, 0.82] | faster | 0.67 [0.58, 0.74] | less |

## Pre-registered criterion

1. Safety: no robot-robot or robot-structure contact in any ORBİS run.
2. Reliability: in every condition, ORBİS completes at least 80% of the runs that were possible.
3. Degraded networks: in at least 3 of the 4 constrained/contested conditions, ORBİS is clearly
   faster than the central coordinator, not clearly slower than 1 s gossip, and sends clearly
   less data than 1 s gossip.

Safety: 0 contacts in 24 ORBİS runs (met).

| Team | Profile | Completed of possible | Met |
| ---: | --- | ---: | --- |
| 4 | nominal | 4/4 | yes |
| 4 | constrained | 3/3 | yes |
| 4 | contested | 4/4 | yes |
| 8 | nominal | 4/4 | yes |
| 8 | constrained | 3/3 | yes |
| 8 | contested | 4/4 | yes |

Reliability met.

| Team | Profile | vs central (time) | vs gossip_1s (time) | vs gossip_1s (data) | Met |
| ---: | --- | --- | --- | --- | --- |
| 4 | constrained | unclear | slower | less | no |
| 4 | contested | unclear | slower | less | no |
| 8 | constrained | unclear | unclear | less | no |
| 8 | contested | faster | unclear | less | yes |

Degraded-network conditions met: 1 of 4.

**Criterion not met.**

## Secondary criterion

In every condition: clearly less data per robot per minute than both gossip policies, and
completed runs no fewer than the best policy's, less one.

| Team | Profile | Less data than both gossip | ORBİS completed | Best completed | Met |
| ---: | --- | --- | ---: | ---: | --- |
| 4 | nominal | yes | 4 | 4 | yes |
| 4 | constrained | yes | 3 | 4 | yes |
| 4 | contested | yes | 4 | 4 | yes |
| 8 | nominal | yes | 4 | 4 | yes |
| 8 | constrained | yes | 3 | 4 | yes |
| 8 | contested | yes | 4 | 4 | yes |

**Secondary criterion met.**
