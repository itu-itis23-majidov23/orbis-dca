# Phase 6 station corridor comparison

Seeds 0-3. Time is the completion time, or the 3600 s horizon for
runs that did not finish. A run is *blocked* when it failed and the failed robot physically
overlaps every posture for the next operation on an unfinished site (no policy could finish it).
Ratios are ORBİS divided by the other policy: geometric mean over paired seeds with a 95%
bootstrap interval. Below 1 means ORBİS was faster or sent less data.

## Results by condition

| Team | Profile | Policy | Runs | Completed | Blocked | Completed of possible | Mean time (s) | Median time (s) | kB per robot | Robot contacts | Structure contacts | Min clearance (m) |
| ---: | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 4 | nominal | orbis | 4 | 4 | 0 | 4/4 | 453 | 474 | 20.3 | 0 | 0 | 0.085 |
| 4 | nominal | orbis_relay | 4 | 4 | 0 | 4/4 | 596 | 621 | 26.7 | 0 | 0 | 0.087 |
| 4 | nominal | gossip_1s | 4 | 4 | 0 | 4/4 | 559 | 570 | 181.0 | 0 | 0 | 0.087 |
| 4 | nominal | gossip_3s | 4 | 4 | 0 | 4/4 | 484 | 485 | 53.5 | 0 | 0 | 0.087 |
| 4 | nominal | central | 4 | 4 | 0 | 4/4 | 695 | 610 | 39.0 | 0 | 0 | 0.081 |
| 4 | constrained | orbis | 4 | 4 | 0 | 4/4 | 584 | 526 | 21.2 | 0 | 0 | 0.080 |
| 4 | constrained | orbis_relay | 4 | 4 | 0 | 4/4 | 628 | 611 | 24.0 | 0 | 0 | 0.084 |
| 4 | constrained | gossip_1s | 4 | 4 | 0 | 4/4 | 480 | 460 | 156.7 | 0 | 0 | 0.084 |
| 4 | constrained | gossip_3s | 4 | 4 | 0 | 4/4 | 474 | 468 | 55.5 | 0 | 0 | 0.082 |
| 4 | constrained | central | 4 | 4 | 0 | 4/4 | 726 | 720 | 40.8 | 0 | 0 | 0.087 |
| 4 | contested | orbis | 4 | 4 | 0 | 4/4 | 639 | 560 | 17.9 | 0 | 0 | 0.087 |
| 4 | contested | orbis_relay | 4 | 4 | 0 | 4/4 | 672 | 680 | 20.3 | 0 | 0 | 0.081 |
| 4 | contested | gossip_1s | 4 | 4 | 0 | 4/4 | 503 | 461 | 139.8 | 0 | 0 | 0.087 |
| 4 | contested | gossip_3s | 4 | 4 | 0 | 4/4 | 509 | 516 | 61.2 | 0 | 0 | 0.080 |
| 4 | contested | central | 4 | 2 | 0 | 2/4 | 2200 | 2212 | 104.4 | 0 | 0 | 0.081 |
| 8 | nominal | orbis | 4 | 4 | 0 | 4/4 | 546 | 534 | 46.2 | 0 | 0 | 0.082 |
| 8 | nominal | orbis_relay | 4 | 4 | 0 | 4/4 | 684 | 677 | 61.0 | 0 | 0 | 0.081 |
| 8 | nominal | gossip_1s | 4 | 4 | 0 | 4/4 | 605 | 577 | 443.3 | 0 | 0 | 0.081 |
| 8 | nominal | gossip_3s | 4 | 4 | 0 | 4/4 | 570 | 555 | 152.9 | 0 | 0 | 0.082 |
| 8 | nominal | central | 4 | 3 | 0 | 3/4 | 1780 | 1443 | 104.7 | 0 | 0 | 0.081 |
| 8 | constrained | orbis | 4 | 4 | 0 | 4/4 | 595 | 605 | 50.0 | 0 | 0 | 0.081 |
| 8 | constrained | orbis_relay | 4 | 4 | 0 | 4/4 | 628 | 614 | 55.0 | 0 | 0 | 0.080 |
| 8 | constrained | gossip_1s | 4 | 4 | 0 | 4/4 | 606 | 558 | 345.9 | 0 | 0 | 0.082 |
| 8 | constrained | gossip_3s | 4 | 4 | 0 | 4/4 | 590 | 586 | 166.7 | 0 | 0 | 0.080 |
| 8 | constrained | central | 4 | 4 | 0 | 4/4 | 814 | 768 | 59.8 | 0 | 0 | 0.080 |
| 8 | contested | orbis | 4 | 4 | 0 | 4/4 | 586 | 595 | 38.7 | 0 | 0 | 0.080 |
| 8 | contested | orbis_relay | 4 | 3 | 0 | 3/4 | 1733 | 1295 | 121.8 | 0 | 0 | 0.080 |
| 8 | contested | gossip_1s | 4 | 4 | 0 | 4/4 | 823 | 854 | 233.9 | 0 | 0 | 0.081 |
| 8 | contested | gossip_3s | 4 | 3 | 0 | 3/4 | 1316 | 578 | 338.6 | 0 | 0 | 0.081 |
| 8 | contested | central | 4 | 4 | 0 | 4/4 | 921 | 816 | 62.8 | 0 | 0 | 0.080 |

## ORBİS against each policy

| Team | Profile | Policy | Time ratio | Time | Data ratio | Data |
| ---: | --- | --- | --- | --- | --- | --- |
| 4 | nominal | orbis_relay | 0.76 [0.61, 0.95] | faster | 0.76 [0.60, 0.88] | less |
| 4 | nominal | gossip_1s | 0.81 [0.68, 0.93] | faster | 0.11 [0.09, 0.13] | less |
| 4 | nominal | gossip_3s | 0.93 [0.79, 1.03] | unclear | 0.38 [0.31, 0.44] | less |
| 4 | nominal | central | 0.67 [0.44, 0.89] | faster | 0.53 [0.36, 0.70] | less |
| 4 | constrained | orbis_relay | 0.91 [0.62, 1.41] | unclear | 0.88 [0.70, 1.15] | unclear |
| 4 | constrained | gossip_1s | 1.18 [0.90, 1.57] | unclear | 0.13 [0.11, 0.16] | less |
| 4 | constrained | gossip_3s | 1.19 [0.92, 1.61] | unclear | 0.38 [0.33, 0.45] | less |
| 4 | constrained | central | 0.79 [0.64, 0.97] | faster | 0.52 [0.45, 0.58] | less |
| 4 | contested | orbis_relay | 0.93 [0.77, 1.11] | unclear | 0.88 [0.72, 1.05] | unclear |
| 4 | contested | gossip_1s | 1.25 [0.82, 1.90] | unclear | 0.13 [0.09, 0.18] | less |
| 4 | contested | gossip_3s | 1.21 [1.00, 1.50] | unclear | 0.29 [0.25, 0.34] | less |
| 4 | contested | central | 0.36 [0.20, 0.64] | faster | 0.21 [0.12, 0.37] | less |
| 8 | nominal | orbis_relay | 0.80 [0.66, 0.96] | faster | 0.76 [0.65, 0.88] | less |
| 8 | nominal | gossip_1s | 0.90 [0.78, 1.05] | unclear | 0.10 [0.09, 0.12] | less |
| 8 | nominal | gossip_3s | 0.96 [0.84, 1.06] | unclear | 0.30 [0.27, 0.33] | less |
| 8 | nominal | central | 0.40 [0.20, 0.80] | faster | 0.54 [0.30, 0.99] | less |
| 8 | constrained | orbis_relay | 0.93 [0.79, 1.11] | unclear | 0.90 [0.80, 1.01] | unclear |
| 8 | constrained | gossip_1s | 0.98 [0.67, 1.30] | unclear | 0.14 [0.10, 0.19] | less |
| 8 | constrained | gossip_3s | 1.00 [0.86, 1.16] | unclear | 0.30 [0.26, 0.33] | less |
| 8 | constrained | central | 0.73 [0.53, 0.90] | faster | 0.83 [0.66, 0.99] | less |
| 8 | contested | orbis_relay | 0.41 [0.24, 0.65] | faster | 0.40 [0.22, 0.67] | less |
| 8 | contested | gossip_1s | 0.72 [0.59, 0.86] | faster | 0.17 [0.14, 0.19] | less |
| 8 | contested | gossip_3s | 0.66 [0.23, 1.15] | unclear | 0.17 [0.06, 0.30] | less |
| 8 | contested | central | 0.65 [0.52, 0.80] | faster | 0.62 [0.51, 0.77] | less |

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
| 4 | constrained | 4/4 | yes |
| 4 | contested | 4/4 | yes |
| 8 | nominal | 4/4 | yes |
| 8 | constrained | 4/4 | yes |
| 8 | contested | 4/4 | yes |

Reliability met.

| Team | Profile | vs central (time) | vs gossip_1s (time) | vs gossip_1s (data) | Met |
| ---: | --- | --- | --- | --- | --- |
| 4 | constrained | faster | unclear | less | yes |
| 4 | contested | faster | unclear | less | yes |
| 8 | constrained | faster | unclear | less | yes |
| 8 | contested | faster | faster | less | yes |

Degraded-network conditions met: 4 of 4.

**Criterion met.**

## Secondary criterion

In every condition: clearly less data per robot per minute than both gossip policies, and
completed runs no fewer than the best policy's, less one.

| Team | Profile | Less data than both gossip | ORBİS completed | Best completed | Met |
| ---: | --- | --- | ---: | ---: | --- |
| 4 | nominal | yes | 4 | 4 | yes |
| 4 | constrained | yes | 4 | 4 | yes |
| 4 | contested | yes | 4 | 4 | yes |
| 8 | nominal | yes | 4 | 4 | yes |
| 8 | constrained | yes | 4 | 4 | yes |
| 8 | contested | yes | 4 | 4 | yes |

**Secondary criterion met.**
