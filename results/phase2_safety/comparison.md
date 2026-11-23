# Phase 2 held-out comparison

Ratios are policy divided by baseline, so values below 1 favor the policy.
Brackets are 95% bootstrap intervals over matched seeds.
Failed missions count at the 900 s time limit.

## Joint policy vs the fastest baseline in each cell

| Network | Robots | Seeds | Success | Fastest baseline | Baseline time (s) | Policy time (s) | Time ratio | Data ratio | Result |
| --- | ---: | ---: | ---: | --- | ---: | ---: | --- | --- | --- |
| constrained | 12 | 10 | 100% | event_gossip | 99.4 | 101.8 | 1.01 [0.96, 1.09] | 1.09 [1.02, 1.18] | unclear, more data |
| constrained | 30 | 10 | 100% | auction | 132.6 | 155.0 | 1.16 [1.06, 1.26] | 0.18 [0.17, 0.20] | slower, less data |
| constrained | 51 | 10 | 100% | auction | 152.3 | 163.0 | 1.08 [0.96, 1.20] | 0.14 [0.12, 0.15] | unclear, less data |
| constrained | 99 | 5 | 100% | auction | 240.0 | 270.8 | 1.14 [1.04, 1.21] | 0.11 [0.10, 0.12] | slower, less data |
| contested | 12 | 10 | 100% | event_gossip_1s | 148.0 | 146.1 | 0.98 [0.89, 1.09] | 0.65 [0.59, 0.70] | unclear, less data |
| contested | 30 | 10 | 100% | event_gossip | 209.9 | 199.6 | 0.95 [0.90, 1.01] | 0.87 [0.82, 0.92] | unclear, less data |
| contested | 51 | 10 | 100% | event_gossip_1s | 215.0 | 219.7 | 1.02 [0.99, 1.06] | 0.68 [0.66, 0.70] | unclear, less data |
| contested | 99 | 5 | 100% | event_gossip_1s | 410.5 | 344.7 | 0.84 [0.74, 0.96] | 0.56 [0.50, 0.62] | faster, less data |
| nominal | 12 | 10 | 100% | auction | 97.7 | 91.5 | 0.95 [0.82, 1.06] | 0.23 [0.20, 0.26] | unclear, less data |
| nominal | 30 | 10 | 100% | event_gossip_1s | 118.7 | 122.3 | 1.03 [0.98, 1.08] | 0.85 [0.82, 0.89] | unclear, less data |
| nominal | 51 | 10 | 100% | auction | 129.5 | 138.6 | 1.06 [0.95, 1.20] | 0.14 [0.12, 0.15] | unclear, less data |
| nominal | 99 | 5 | 100% | auction | 264.4 | 298.8 | 1.12 [0.92, 1.48] | 0.11 [0.09, 0.14] | unclear, less data |
| sparse | 12 | 10 | 100% | auction | 118.4 | 117.9 | 1.00 [0.89, 1.10] | 0.20 [0.18, 0.21] | unclear, less data |
| sparse | 30 | 10 | 100% | event_gossip_1s | 198.8 | 181.2 | 0.92 [0.85, 1.00] | 0.57 [0.53, 0.61] | faster, less data |
| sparse | 51 | 10 | 100% | event_gossip_4s | 184.0 | 172.9 | 0.94 [0.90, 0.98] | 0.96 [0.93, 0.99] | faster, less data |
| sparse | 99 | 5 | 100% | event_gossip_4s | 430.0 | 338.5 | 0.78 [0.65, 0.92] | 0.82 [0.70, 0.97] | faster, less data |

## Message-value only vs the fastest baseline in each cell

| Network | Robots | Seeds | Success | Fastest baseline | Baseline time (s) | Policy time (s) | Time ratio | Data ratio | Result |
| --- | ---: | ---: | ---: | --- | ---: | ---: | --- | --- | --- |
| constrained | 12 | 10 | 100% | event_gossip | 99.4 | 102.4 | 1.02 [0.96, 1.09] | 1.10 [1.03, 1.19] | unclear, more data |
| constrained | 30 | 10 | 100% | auction | 132.6 | 154.7 | 1.16 [1.06, 1.26] | 0.18 [0.17, 0.20] | slower, less data |
| constrained | 51 | 10 | 100% | auction | 152.3 | 173.7 | 1.15 [1.02, 1.28] | 0.14 [0.13, 0.16] | slower, less data |
| constrained | 99 | 5 | 100% | auction | 240.0 | 296.5 | 1.23 [1.06, 1.51] | 0.12 [0.10, 0.14] | slower, less data |
| contested | 12 | 10 | 100% | event_gossip_1s | 148.0 | 145.5 | 0.98 [0.88, 1.09] | 0.64 [0.59, 0.69] | unclear, less data |
| contested | 30 | 10 | 100% | event_gossip | 209.9 | 198.6 | 0.95 [0.89, 1.01] | 0.87 [0.81, 0.93] | unclear, less data |
| contested | 51 | 10 | 100% | event_gossip_1s | 215.0 | 215.3 | 1.00 [0.94, 1.06] | 0.66 [0.64, 0.69] | unclear, less data |
| contested | 99 | 5 | 100% | event_gossip_1s | 410.5 | 331.3 | 0.81 [0.78, 0.85] | 0.54 [0.52, 0.57] | faster, less data |
| nominal | 12 | 10 | 100% | auction | 97.7 | 91.5 | 0.95 [0.82, 1.07] | 0.23 [0.20, 0.26] | unclear, less data |
| nominal | 30 | 10 | 100% | event_gossip_1s | 118.7 | 122.5 | 1.03 [0.99, 1.09] | 0.85 [0.82, 0.89] | unclear, less data |
| nominal | 51 | 10 | 100% | auction | 129.5 | 139.5 | 1.07 [0.96, 1.21] | 0.14 [0.12, 0.15] | unclear, less data |
| nominal | 99 | 5 | 100% | auction | 264.4 | 318.2 | 1.23 [0.97, 1.57] | 0.12 [0.09, 0.15] | unclear, less data |
| sparse | 12 | 10 | 100% | auction | 118.4 | 119.8 | 1.03 [0.91, 1.15] | 0.19 [0.17, 0.22] | unclear, less data |
| sparse | 30 | 10 | 100% | event_gossip_1s | 198.8 | 189.7 | 0.96 [0.89, 1.02] | 0.57 [0.54, 0.60] | unclear, less data |
| sparse | 51 | 10 | 100% | event_gossip_4s | 184.0 | 172.7 | 0.94 [0.88, 1.01] | 0.95 [0.90, 1.01] | unclear, unclear |
| sparse | 99 | 5 | 100% | event_gossip_4s | 430.0 | 315.2 | 0.73 [0.62, 0.83] | 0.77 [0.67, 0.87] | faster, less data |

## Effect of repositioning (joint policy vs message-value only)

| Network | Robots | Time ratio | Data ratio | Result |
| --- | ---: | --- | --- | --- |
| constrained | 12 | 0.99 [0.98, 1.00] | 0.99 [0.98, 1.00] | unclear, unclear |
| constrained | 30 | 1.00 [0.98, 1.03] | 1.00 [0.98, 1.02] | unclear, unclear |
| constrained | 51 | 0.94 [0.87, 1.00] | 0.95 [0.90, 1.00] | faster, less data |
| constrained | 99 | 0.93 [0.79, 1.03] | 0.95 [0.84, 1.03] | unclear, unclear |
| contested | 12 | 1.00 [0.91, 1.08] | 1.01 [0.94, 1.07] | unclear, unclear |
| contested | 30 | 1.00 [0.94, 1.06] | 1.00 [0.95, 1.05] | unclear, unclear |
| contested | 51 | 1.02 [0.98, 1.07] | 1.02 [0.98, 1.06] | unclear, unclear |
| contested | 99 | 1.04 [0.94, 1.14] | 1.03 [0.96, 1.11] | unclear, unclear |
| nominal | 12 | 1.00 [1.00, 1.00] | 1.00 [1.00, 1.00] | unclear, unclear |
| nominal | 30 | 1.00 [0.99, 1.00] | 1.00 [0.99, 1.00] | unclear, unclear |
| nominal | 51 | 0.99 [0.98, 1.00] | 1.00 [0.99, 1.00] | unclear, unclear |
| nominal | 99 | 0.91 [0.80, 1.02] | 0.93 [0.84, 1.01] | unclear, unclear |
| sparse | 12 | 0.97 [0.89, 1.07] | 1.01 [0.92, 1.10] | unclear, unclear |
| sparse | 30 | 0.96 [0.90, 1.03] | 0.99 [0.94, 1.04] | unclear, unclear |
| sparse | 51 | 1.00 [0.94, 1.06] | 1.01 [0.95, 1.07] | unclear, unclear |
| sparse | 99 | 1.07 [1.00, 1.15] | 1.07 [0.99, 1.19] | slower, unclear |

## Joint policy vs the fastest event-triggered gossip variant

Auction is often fastest but sends several times more data, so gossip is the closer
comparison for communication efficiency.

| Network | Robots | Gossip variant | Time ratio | Data ratio | Result |
| --- | ---: | --- | --- | --- | --- |
| constrained | 12 | event_gossip | 1.01 [0.96, 1.09] | 1.09 [1.02, 1.18] | unclear, more data |
| constrained | 30 | event_gossip_4s | 1.02 [0.91, 1.13] | 1.29 [1.19, 1.40] | unclear, more data |
| constrained | 51 | event_gossip_4s | 0.97 [0.90, 1.05] | 1.14 [1.08, 1.21] | unclear, more data |
| constrained | 99 | event_gossip_4s | 0.91 [0.83, 0.97] | 1.01 [0.97, 1.05] | faster, unclear |
| contested | 12 | event_gossip_1s | 0.98 [0.88, 1.09] | 0.65 [0.59, 0.71] | unclear, less data |
| contested | 30 | event_gossip | 0.95 [0.90, 1.01] | 0.87 [0.83, 0.93] | unclear, less data |
| contested | 51 | event_gossip_1s | 1.02 [0.99, 1.06] | 0.68 [0.66, 0.70] | unclear, less data |
| contested | 99 | event_gossip_1s | 0.84 [0.74, 0.95] | 0.56 [0.50, 0.62] | faster, less data |
| nominal | 12 | event_gossip_1s | 0.94 [0.82, 1.06] | 0.76 [0.66, 0.86] | unclear, less data |
| nominal | 30 | event_gossip_1s | 1.03 [0.98, 1.08] | 0.85 [0.82, 0.89] | unclear, less data |
| nominal | 51 | event_gossip | 1.03 [0.92, 1.16] | 1.09 [1.01, 1.19] | unclear, more data |
| nominal | 99 | event_gossip_4s | 0.99 [0.73, 1.27] | 1.15 [0.95, 1.35] | unclear, unclear |
| sparse | 12 | event_gossip_1s | 0.92 [0.81, 1.03] | 0.56 [0.50, 0.62] | unclear, less data |
| sparse | 30 | event_gossip_1s | 0.92 [0.85, 1.00] | 0.57 [0.53, 0.61] | faster, less data |
| sparse | 51 | event_gossip_4s | 0.94 [0.89, 0.98] | 0.96 [0.93, 0.99] | faster, less data |
| sparse | 99 | event_gossip_4s | 0.78 [0.66, 0.91] | 0.82 [0.70, 0.97] | faster, less data |

## Collisions by team size

Each cell is the share of runs with any collision, then mean robot and structure
collisions per run.

| Policy | 12 robots | 30 robots | 51 robots | 99 robots |
| --- | --- | --- | --- | --- |
| auction | 0%, 0.00 / 0.00 | 0%, 0.00 / 0.00 | 0%, 0.00 / 0.00 | 0%, 0.00 / 0.00 |
| centralized | 0%, 0.00 / 0.00 | 0%, 0.00 / 0.00 | 0%, 0.00 / 0.00 | 0%, 0.00 / 0.00 |
| centralized_fast | 0%, 0.00 / 0.00 | 0%, 0.00 / 0.00 | 0%, 0.00 / 0.00 | 0%, 0.00 / 0.00 |
| dca | 0%, 0.00 / 0.00 | 0%, 0.00 / 0.00 | 0%, 0.00 / 0.00 | 0%, 0.00 / 0.00 |
| dca_no_reposition | 0%, 0.00 / 0.00 | 0%, 0.00 / 0.00 | 0%, 0.00 / 0.00 | 0%, 0.00 / 0.00 |
| event_gossip | 0%, 0.00 / 0.00 | 0%, 0.00 / 0.00 | 0%, 0.00 / 0.00 | 0%, 0.00 / 0.00 |
| event_gossip_1s | 0%, 0.00 / 0.00 | 0%, 0.00 / 0.00 | 0%, 0.00 / 0.00 | 0%, 0.00 / 0.00 |
| event_gossip_4s | 0%, 0.00 / 0.00 | 0%, 0.00 / 0.00 | 0%, 0.00 / 0.00 | 0%, 0.00 / 0.00 |

## Safety by policy, all cells

| Policy | Runs | Success | Unsafe contact (s per run) | Robot collisions per run | Structure collisions per run |
| --- | ---: | ---: | ---: | ---: | ---: |
| auction | 140 | 85.0% | 1.98 | 0.00 | 0.00 |
| centralized | 140 | 59.3% | 1.93 | 0.00 | 0.00 |
| centralized_fast | 140 | 60.0% | 2.01 | 0.00 | 0.00 |
| dca | 140 | 100.0% | 2.84 | 0.00 | 0.00 |
| dca_no_reposition | 140 | 100.0% | 2.93 | 0.00 | 0.00 |
| event_gossip | 140 | 100.0% | 2.81 | 0.00 | 0.00 |
| event_gossip_1s | 140 | 100.0% | 2.80 | 0.00 | 0.00 |
| event_gossip_4s | 140 | 100.0% | 2.78 | 0.00 | 0.00 |

## Mean policy compute per robot per step (microseconds)

Measured while experiments shared the CPU, so treat these as rough.

| Policy | 12 | 30 | 51 | 99 |
| --- | ---: | ---: | ---: | ---: |
| auction | 371 | 476 | 641 | 920 |
| centralized | 299 | 314 | 327 | 338 |
| centralized_fast | 315 | 332 | 344 | 396 |
| dca | 593 | 790 | 836 | 1130 |
| dca_no_reposition | 474 | 620 | 682 | 960 |
| event_gossip | 364 | 426 | 531 | 706 |
| event_gossip_1s | 373 | 431 | 532 | 638 |
| event_gossip_4s | 355 | 452 | 509 | 751 |

## Tally against the fastest baseline

- **Joint policy** across 16 cells: time 4 faster, 2 slower, 10 unclear; data 15 less, 1 more, 0 unclear.
- **Message-value only** across 16 cells: time 2 faster, 3 slower, 11 unclear; data 14 less, 1 more, 1 unclear.
- **Joint policy vs fastest gossip variant**: time 5 faster, 0 slower, 11 unclear; data 10 less, 4 more, 2 unclear.
- **Baseline-cell pairs where a baseline was clearly better on both time and data**: 0.
