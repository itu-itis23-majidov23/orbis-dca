# Phase 6 station corridor comparison

Seeds 650-659. Time is the completion time, or the 3600 s horizon for
runs that did not finish. A run is *blocked* when it failed and the failed robot physically
overlaps every posture for the next operation on an unfinished site (no policy could finish it).
Ratios are ORBİS divided by the other policy: geometric mean over paired seeds with a 95%
bootstrap interval. Below 1 means ORBİS was faster or sent less data.

## Results by condition

| Team | Profile | Policy | Runs | Completed | Blocked | Completed of possible | Mean time (s) | Median time (s) | kB per robot | Robot contacts | Structure contacts | Min clearance (m) |
| ---: | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 4 | nominal | orbis | 10 | 10 | 0 | 10/10 | 535 | 549 | 22.0 | 0 | 0 | 0.084 |
| 4 | nominal | orbis_relay | 10 | 10 | 0 | 10/10 | 589 | 598 | 25.4 | 0 | 0 | 0.084 |
| 4 | nominal | gossip_1s | 10 | 10 | 0 | 10/10 | 499 | 506 | 153.5 | 0 | 0 | 0.084 |
| 4 | nominal | gossip_3s | 10 | 10 | 0 | 10/10 | 527 | 532 | 58.2 | 0 | 0 | 0.082 |
| 4 | nominal | central | 10 | 9 | 0 | 9/10 | 901 | 526 | 46.7 | 0 | 0 | 0.083 |
| 4 | constrained | orbis | 10 | 10 | 0 | 10/10 | 514 | 533 | 18.5 | 0 | 0 | 0.084 |
| 4 | constrained | orbis_relay | 10 | 10 | 0 | 10/10 | 565 | 567 | 21.7 | 0 | 0 | 0.082 |
| 4 | constrained | gossip_1s | 10 | 10 | 0 | 10/10 | 485 | 488 | 151.1 | 0 | 0 | 0.081 |
| 4 | constrained | gossip_3s | 10 | 10 | 0 | 10/10 | 520 | 530 | 59.0 | 0 | 0 | 0.081 |
| 4 | constrained | central | 10 | 9 | 0 | 9/10 | 1023 | 737 | 51.0 | 0 | 0 | 0.080 |
| 4 | contested | orbis | 10 | 10 | 0 | 10/10 | 539 | 537 | 15.4 | 0 | 0 | 0.082 |
| 4 | contested | orbis_relay | 10 | 10 | 0 | 10/10 | 649 | 603 | 18.5 | 0 | 0 | 0.082 |
| 4 | contested | gossip_1s | 10 | 10 | 0 | 10/10 | 537 | 521 | 139.8 | 0 | 0 | 0.082 |
| 4 | contested | gossip_3s | 10 | 10 | 0 | 10/10 | 593 | 589 | 64.8 | 0 | 0 | 0.082 |
| 4 | contested | central | 10 | 6 | 0 | 6/10 | 2102 | 1224 | 96.9 | 0 | 0 | 0.084 |
| 8 | nominal | orbis | 10 | 10 | 0 | 10/10 | 604 | 623 | 50.1 | 0 | 0 | 0.081 |
| 8 | nominal | orbis_relay | 10 | 9 | 0 | 9/10 | 1007 | 727 | 78.0 | 0 | 0 | 0.080 |
| 8 | nominal | gossip_1s | 10 | 10 | 0 | 10/10 | 605 | 570 | 468.6 | 0 | 0 | 0.081 |
| 8 | nominal | gossip_3s | 10 | 10 | 0 | 10/10 | 601 | 610 | 165.8 | 0 | 0 | 0.080 |
| 8 | nominal | central | 10 | 9 | 0 | 9/10 | 935 | 602 | 61.4 | 0 | 0 | 0.081 |
| 8 | constrained | orbis | 10 | 10 | 0 | 10/10 | 600 | 592 | 49.1 | 0 | 0 | 0.080 |
| 8 | constrained | orbis_relay | 10 | 10 | 0 | 10/10 | 810 | 706 | 68.0 | 0 | 0 | 0.081 |
| 8 | constrained | gossip_1s | 10 | 10 | 0 | 10/10 | 592 | 593 | 338.2 | 0 | 0 | 0.080 |
| 8 | constrained | gossip_3s | 10 | 9 | 0 | 9/10 | 894 | 603 | 272.1 | 0 | 0 | 0.080 |
| 8 | constrained | central | 10 | 9 | 0 | 9/10 | 1105 | 812 | 75.3 | 0 | 0 | 0.080 |
| 8 | contested | orbis | 10 | 10 | 0 | 10/10 | 654 | 613 | 40.5 | 0 | 0 | 0.080 |
| 8 | contested | orbis_relay | 10 | 9 | 0 | 9/10 | 1069 | 704 | 66.9 | 0 | 0 | 0.080 |
| 8 | contested | gossip_1s | 10 | 10 | 0 | 10/10 | 738 | 755 | 210.9 | 0 | 0 | 0.080 |
| 8 | contested | gossip_3s | 10 | 10 | 0 | 10/10 | 750 | 659 | 193.3 | 0 | 0 | 0.080 |
| 8 | contested | central | 10 | 8 | 0 | 8/10 | 1505 | 969 | 93.3 | 0 | 0 | 0.082 |

## ORBİS against each policy

| Team | Profile | Policy | Time ratio | Time | Data ratio | Data |
| ---: | --- | --- | --- | --- | --- | --- |
| 4 | nominal | orbis_relay | 0.92 [0.74, 1.12] | unclear | 0.87 [0.75, 1.00] | unclear |
| 4 | nominal | gossip_1s | 1.07 [0.93, 1.22] | unclear | 0.14 [0.12, 0.17] | less |
| 4 | nominal | gossip_3s | 1.01 [0.92, 1.10] | unclear | 0.38 [0.34, 0.41] | less |
| 4 | nominal | central | 0.77 [0.48, 1.13] | unclear | 0.58 [0.37, 0.81] | less |
| 4 | constrained | orbis_relay | 0.90 [0.78, 1.02] | unclear | 0.85 [0.75, 0.95] | less |
| 4 | constrained | gossip_1s | 1.05 [0.97, 1.16] | unclear | 0.12 [0.11, 0.14] | less |
| 4 | constrained | gossip_3s | 0.99 [0.89, 1.11] | unclear | 0.32 [0.28, 0.37] | less |
| 4 | constrained | central | 0.60 [0.39, 0.81] | faster | 0.41 [0.29, 0.54] | less |
| 4 | contested | orbis_relay | 0.83 [0.75, 0.93] | faster | 0.83 [0.77, 0.91] | less |
| 4 | contested | gossip_1s | 1.01 [0.91, 1.12] | unclear | 0.11 [0.10, 0.12] | less |
| 4 | contested | gossip_3s | 0.92 [0.80, 1.05] | unclear | 0.24 [0.21, 0.27] | less |
| 4 | contested | central | 0.31 [0.20, 0.46] | faster | 0.18 [0.13, 0.26] | less |
| 8 | nominal | orbis_relay | 0.72 [0.51, 0.92] | faster | 0.71 [0.53, 0.88] | less |
| 8 | nominal | gossip_1s | 1.00 [0.90, 1.11] | unclear | 0.11 [0.10, 0.12] | less |
| 8 | nominal | gossip_3s | 1.01 [0.88, 1.17] | unclear | 0.31 [0.26, 0.37] | less |
| 8 | nominal | central | 0.80 [0.55, 1.01] | unclear | 0.96 [0.68, 1.20] | unclear |
| 8 | constrained | orbis_relay | 0.80 [0.65, 0.92] | faster | 0.77 [0.63, 0.89] | less |
| 8 | constrained | gossip_1s | 1.01 [0.90, 1.13] | unclear | 0.14 [0.13, 0.16] | less |
| 8 | constrained | gossip_3s | 0.85 [0.55, 1.16] | unclear | 0.24 [0.15, 0.34] | less |
| 8 | constrained | central | 0.63 [0.45, 0.83] | faster | 0.72 [0.53, 0.92] | less |
| 8 | contested | orbis_relay | 0.72 [0.49, 1.00] | faster | 0.68 [0.48, 0.90] | less |
| 8 | contested | gossip_1s | 0.86 [0.75, 1.03] | unclear | 0.19 [0.17, 0.22] | less |
| 8 | contested | gossip_3s | 0.91 [0.70, 1.19] | unclear | 0.22 [0.17, 0.29] | less |
| 8 | contested | central | 0.51 [0.34, 0.71] | faster | 0.48 [0.35, 0.63] | less |

## Pre-registered criterion

1. Safety: no robot-robot or robot-structure contact in any ORBİS run.
2. Reliability: in every condition, ORBİS completes at least 80% of the runs that were possible.
3. Degraded networks: in at least 3 of the 4 constrained/contested conditions, ORBİS is clearly
   faster than the central coordinator, not clearly slower than 1 s gossip, and sends clearly
   less data than 1 s gossip.

Safety: 0 contacts in 60 ORBİS runs (met).

| Team | Profile | Completed of possible | Met |
| ---: | --- | ---: | --- |
| 4 | nominal | 10/10 | yes |
| 4 | constrained | 10/10 | yes |
| 4 | contested | 10/10 | yes |
| 8 | nominal | 10/10 | yes |
| 8 | constrained | 10/10 | yes |
| 8 | contested | 10/10 | yes |

Reliability met.

| Team | Profile | vs central (time) | vs gossip_1s (time) | vs gossip_1s (data) | Met |
| ---: | --- | --- | --- | --- | --- |
| 4 | constrained | faster | unclear | less | yes |
| 4 | contested | faster | unclear | less | yes |
| 8 | constrained | faster | unclear | less | yes |
| 8 | contested | faster | unclear | less | yes |

Degraded-network conditions met: 4 of 4.

**Criterion met.**

## Secondary criterion

In every condition: clearly less data per robot per minute than both gossip policies, and
completed runs no fewer than the best policy's, less one.

| Team | Profile | Less data than both gossip | ORBİS completed | Best completed | Met |
| ---: | --- | --- | ---: | ---: | --- |
| 4 | nominal | yes | 10 | 10 | yes |
| 4 | constrained | yes | 10 | 10 | yes |
| 4 | contested | yes | 10 | 10 | yes |
| 8 | nominal | yes | 10 | 10 | yes |
| 8 | constrained | yes | 10 | 10 | yes |
| 8 | contested | yes | 10 | 10 | yes |

**Secondary criterion met.**
