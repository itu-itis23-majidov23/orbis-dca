# Phase 2 held-out comparison

Ratios are policy divided by baseline, so values below 1 favor the policy.
Brackets are 95% bootstrap intervals over matched seeds.
Failed missions count at the 900 s time limit.

## Joint policy vs the fastest baseline in each cell

| Network | Robots | Seeds | Success | Fastest baseline | Baseline time (s) | Policy time (s) | Time ratio | Data ratio | Result |
| --- | ---: | ---: | ---: | --- | ---: | ---: | --- | --- | --- |
| constrained | 12 | 10 | 100% | auction | 97.6 | 97.5 | 0.99 [0.93, 1.06] | 0.23 [0.21, 0.24] | unclear, less data |
| constrained | 30 | 10 | 100% | auction | 135.5 | 152.0 | 1.12 [1.03, 1.22] | 0.18 [0.16, 0.19] | slower, less data |
| constrained | 51 | 10 | 100% | auction | 140.4 | 160.0 | 1.15 [1.04, 1.25] | 0.15 [0.13, 0.16] | slower, less data |
| constrained | 99 | 5 | 100% | auction | 228.2 | 241.5 | 1.06 [1.00, 1.14] | 0.10 [0.09, 0.11] | unclear, less data |
| contested | 12 | 10 | 100% | event_gossip_1s | 148.3 | 122.9 | 0.83 [0.74, 0.93] | 0.55 [0.50, 0.61] | faster, less data |
| contested | 30 | 10 | 100% | event_gossip | 207.8 | 201.1 | 0.97 [0.89, 1.04] | 0.89 [0.83, 0.94] | unclear, less data |
| contested | 51 | 10 | 100% | event_gossip | 217.4 | 208.4 | 0.96 [0.92, 1.00] | 0.85 [0.83, 0.88] | unclear, less data |
| contested | 99 | 5 | 100% | event_gossip_1s | 332.2 | 313.5 | 0.94 [0.94, 0.95] | 0.62 [0.61, 0.63] | faster, less data |
| nominal | 12 | 10 | 100% | auction | 89.6 | 82.5 | 0.92 [0.87, 0.98] | 0.22 [0.20, 0.24] | faster, less data |
| nominal | 30 | 10 | 100% | event_gossip | 127.6 | 120.0 | 0.94 [0.89, 0.99] | 1.06 [1.00, 1.12] | faster, more data |
| nominal | 51 | 10 | 100% | event_gossip | 126.4 | 131.8 | 1.05 [0.96, 1.15] | 1.07 [1.00, 1.14] | unclear, unclear |
| nominal | 99 | 5 | 100% | auction | 196.0 | 283.9 | 1.45 [1.22, 1.71] | 0.13 [0.11, 0.15] | slower, less data |
| sparse | 12 | 10 | 100% | event_gossip_1s | 127.2 | 107.4 | 0.85 [0.75, 0.94] | 0.52 [0.46, 0.58] | faster, less data |
| sparse | 30 | 10 | 100% | auction | 201.7 | 186.9 | 0.93 [0.87, 0.99] | 0.12 [0.12, 0.13] | faster, less data |
| sparse | 51 | 10 | 100% | event_gossip_1s | 195.4 | 171.0 | 0.88 [0.82, 0.94] | 0.55 [0.51, 0.58] | faster, less data |
| sparse | 99 | 5 | 100% | event_gossip_1s | 302.5 | 259.4 | 0.86 [0.82, 0.90] | 0.56 [0.53, 0.58] | faster, less data |

## Message-value only vs the fastest baseline in each cell

| Network | Robots | Seeds | Success | Fastest baseline | Baseline time (s) | Policy time (s) | Time ratio | Data ratio | Result |
| --- | ---: | ---: | ---: | --- | ---: | ---: | --- | --- | --- |
| constrained | 12 | 10 | 100% | auction | 97.6 | 97.7 | 1.00 [0.94, 1.06] | 0.23 [0.21, 0.24] | unclear, less data |
| constrained | 30 | 10 | 100% | auction | 135.5 | 163.1 | 1.21 [1.12, 1.29] | 0.19 [0.17, 0.20] | slower, less data |
| constrained | 51 | 10 | 100% | auction | 140.4 | 170.4 | 1.23 [1.07, 1.37] | 0.15 [0.14, 0.17] | slower, less data |
| constrained | 99 | 5 | 100% | auction | 228.2 | 236.0 | 1.04 [0.97, 1.13] | 0.10 [0.09, 0.11] | unclear, less data |
| contested | 12 | 10 | 100% | event_gossip_1s | 148.3 | 125.7 | 0.85 [0.76, 0.94] | 0.57 [0.51, 0.62] | faster, less data |
| contested | 30 | 10 | 100% | event_gossip | 207.8 | 191.6 | 0.92 [0.87, 0.98] | 0.85 [0.81, 0.89] | faster, less data |
| contested | 51 | 10 | 100% | event_gossip | 217.4 | 212.5 | 0.98 [0.93, 1.03] | 0.86 [0.82, 0.90] | unclear, less data |
| contested | 99 | 5 | 100% | event_gossip_1s | 332.2 | 303.5 | 0.91 [0.87, 0.95] | 0.60 [0.58, 0.62] | faster, less data |
| nominal | 12 | 10 | 100% | auction | 89.6 | 82.5 | 0.92 [0.87, 0.98] | 0.22 [0.21, 0.24] | faster, less data |
| nominal | 30 | 10 | 100% | event_gossip | 127.6 | 119.6 | 0.94 [0.88, 0.99] | 1.06 [0.99, 1.12] | faster, unclear |
| nominal | 51 | 10 | 100% | event_gossip | 126.4 | 128.3 | 1.03 [0.93, 1.13] | 1.05 [0.97, 1.12] | unclear, unclear |
| nominal | 99 | 5 | 100% | auction | 196.0 | 270.4 | 1.37 [1.14, 1.70] | 0.13 [0.11, 0.15] | slower, less data |
| sparse | 12 | 10 | 100% | event_gossip_1s | 127.2 | 107.9 | 0.85 [0.77, 0.93] | 0.52 [0.47, 0.58] | faster, less data |
| sparse | 30 | 10 | 100% | auction | 201.7 | 177.8 | 0.88 [0.82, 0.94] | 0.12 [0.11, 0.12] | faster, less data |
| sparse | 51 | 10 | 100% | event_gossip_1s | 195.4 | 174.8 | 0.90 [0.83, 0.96] | 0.56 [0.52, 0.59] | faster, less data |
| sparse | 99 | 5 | 100% | event_gossip_1s | 302.5 | 254.0 | 0.84 [0.79, 0.91] | 0.54 [0.51, 0.58] | faster, less data |

## Effect of repositioning (joint policy vs message-value only)

| Network | Robots | Time ratio | Data ratio | Result |
| --- | ---: | --- | --- | --- |
| constrained | 12 | 1.00 [0.99, 1.00] | 1.00 [0.99, 1.00] | unclear, unclear |
| constrained | 30 | 0.93 [0.85, 0.99] | 0.94 [0.87, 0.99] | faster, less data |
| constrained | 51 | 0.94 [0.88, 1.00] | 0.96 [0.91, 1.01] | unclear, unclear |
| constrained | 99 | 1.02 [0.99, 1.05] | 1.02 [1.00, 1.05] | unclear, more data |
| contested | 12 | 0.98 [0.93, 1.01] | 0.97 [0.94, 1.00] | unclear, unclear |
| contested | 30 | 1.05 [0.99, 1.09] | 1.04 [1.00, 1.08] | unclear, unclear |
| contested | 51 | 0.98 [0.95, 1.01] | 0.99 [0.97, 1.02] | unclear, unclear |
| contested | 99 | 1.04 [0.99, 1.09] | 1.03 [1.00, 1.07] | unclear, unclear |
| nominal | 12 | 1.00 [1.00, 1.00] | 1.00 [1.00, 1.00] | unclear, unclear |
| nominal | 30 | 1.00 [0.99, 1.03] | 1.01 [1.00, 1.03] | unclear, unclear |
| nominal | 51 | 1.03 [1.00, 1.06] | 1.02 [1.00, 1.04] | unclear, unclear |
| nominal | 99 | 1.06 [0.96, 1.17] | 1.03 [0.96, 1.11] | unclear, unclear |
| sparse | 12 | 1.00 [0.96, 1.03] | 1.00 [0.95, 1.03] | unclear, unclear |
| sparse | 30 | 1.05 [1.01, 1.09] | 1.05 [1.01, 1.09] | slower, more data |
| sparse | 51 | 0.98 [0.93, 1.02] | 0.98 [0.94, 1.01] | unclear, unclear |
| sparse | 99 | 1.02 [0.94, 1.08] | 1.02 [0.96, 1.06] | unclear, unclear |

## Joint policy vs the fastest event-triggered gossip variant

Auction is often fastest but sends several times more data, so gossip is the closer
comparison for communication efficiency.

| Network | Robots | Gossip variant | Time ratio | Data ratio | Result |
| --- | ---: | --- | --- | --- | --- |
| constrained | 12 | event_gossip_1s | 0.99 [0.93, 1.06] | 0.74 [0.70, 0.80] | unclear, less data |
| constrained | 30 | event_gossip_1s | 0.97 [0.89, 1.05] | 0.75 [0.70, 0.80] | unclear, less data |
| constrained | 51 | event_gossip_1s | 0.95 [0.90, 0.99] | 0.74 [0.71, 0.78] | faster, less data |
| constrained | 99 | event_gossip_4s | 0.94 [0.89, 0.99] | 1.01 [0.98, 1.04] | faster, unclear |
| contested | 12 | event_gossip_1s | 0.83 [0.74, 0.93] | 0.55 [0.50, 0.61] | faster, less data |
| contested | 30 | event_gossip | 0.97 [0.89, 1.04] | 0.89 [0.83, 0.94] | unclear, less data |
| contested | 51 | event_gossip | 0.96 [0.92, 1.00] | 0.85 [0.83, 0.88] | unclear, less data |
| contested | 99 | event_gossip_1s | 0.94 [0.94, 0.95] | 0.62 [0.61, 0.63] | faster, less data |
| nominal | 12 | event_gossip | 0.92 [0.86, 0.98] | 1.03 [0.97, 1.10] | faster, unclear |
| nominal | 30 | event_gossip | 0.94 [0.89, 0.99] | 1.06 [1.00, 1.12] | faster, more data |
| nominal | 51 | event_gossip | 1.05 [0.96, 1.15] | 1.07 [1.00, 1.14] | unclear, unclear |
| nominal | 99 | event_gossip | 1.05 [0.90, 1.31] | 1.11 [1.02, 1.21] | unclear, more data |
| sparse | 12 | event_gossip_1s | 0.85 [0.75, 0.94] | 0.52 [0.46, 0.58] | faster, less data |
| sparse | 30 | event_gossip_1s | 0.86 [0.63, 1.04] | 0.52 [0.40, 0.62] | unclear, less data |
| sparse | 51 | event_gossip_1s | 0.88 [0.82, 0.94] | 0.55 [0.52, 0.58] | faster, less data |
| sparse | 99 | event_gossip_1s | 0.86 [0.82, 0.90] | 0.56 [0.53, 0.58] | faster, less data |

## Collisions by team size

Each cell is the share of runs with any collision, then mean robot and structure
collisions per run.

| Policy | 12 robots | 30 robots | 51 robots | 99 robots |
| --- | --- | --- | --- | --- |
| auction | 5%, 0.00 / 0.05 | 40%, 0.03 / 0.65 | 50%, 0.68 / 2.75 | 75%, 6.15 / 19.35 |
| centralized | 0%, 0.00 / 0.00 | 2%, 0.00 / 0.03 | 2%, 0.00 / 0.03 | 5%, 0.05 / 0.00 |
| centralized_fast | 0%, 0.00 / 0.00 | 5%, 0.00 / 0.05 | 2%, 0.00 / 0.03 | 5%, 0.00 / 0.05 |
| dca | 20%, 0.05 / 0.25 | 55%, 0.38 / 1.73 | 78%, 0.88 / 2.77 | 90%, 3.80 / 12.45 |
| dca_no_reposition | 20%, 0.03 / 0.20 | 52%, 0.30 / 0.80 | 68%, 0.95 / 1.77 | 100%, 3.60 / 11.60 |
| event_gossip | 22%, 0.05 / 0.23 | 62%, 0.28 / 0.85 | 62%, 0.57 / 2.25 | 85%, 2.30 / 12.55 |
| event_gossip_1s | 10%, 0.03 / 0.10 | 55%, 0.23 / 0.93 | 72%, 0.47 / 1.62 | 90%, 2.45 / 11.15 |
| event_gossip_4s | 20%, 0.03 / 0.23 | 57%, 0.23 / 1.25 | 68%, 0.85 / 2.35 | 100%, 2.60 / 16.85 |

## Safety by policy, all cells

| Policy | Runs | Success | Unsafe contact (s per run) | Robot collisions per run | Structure collisions per run |
| --- | ---: | ---: | ---: | ---: | ---: |
| auction | 140 | 85.0% | 1.96 | 1.08 | 3.75 |
| centralized | 140 | 62.9% | 1.83 | 0.01 | 0.01 |
| centralized_fast | 140 | 59.3% | 1.87 | 0.00 | 0.03 |
| dca | 140 | 100.0% | 2.83 | 0.91 | 3.14 |
| dca_no_reposition | 140 | 100.0% | 2.86 | 0.88 | 2.45 |
| event_gossip | 140 | 98.6% | 2.79 | 0.59 | 2.74 |
| event_gossip_1s | 140 | 99.3% | 2.86 | 0.56 | 2.35 |
| event_gossip_4s | 140 | 98.6% | 2.82 | 0.69 | 3.50 |

## Mean policy compute per robot per step (microseconds)

Measured while experiments shared the CPU, so treat these as rough.

| Policy | 12 | 30 | 51 | 99 |
| --- | ---: | ---: | ---: | ---: |
| auction | 249 | 378 | 540 | 871 |
| centralized | 166 | 210 | 200 | 247 |
| centralized_fast | 193 | 221 | 234 | 256 |
| dca | 513 | 682 | 800 | 1198 |
| dca_no_reposition | 360 | 487 | 604 | 967 |
| event_gossip | 235 | 329 | 459 | 754 |
| event_gossip_1s | 236 | 328 | 423 | 761 |
| event_gossip_4s | 246 | 320 | 410 | 695 |

## Tally against the fastest baseline

- **Joint policy** across 16 cells: time 8 faster, 3 slower, 5 unclear; data 14 less, 1 more, 1 unclear.
- **Message-value only** across 16 cells: time 9 faster, 3 slower, 4 unclear; data 14 less, 0 more, 2 unclear.
- **Joint policy vs fastest gossip variant**: time 9 faster, 0 slower, 7 unclear; data 11 less, 2 more, 3 unclear.
- **Baseline-cell pairs where a baseline was clearly better on both time and data**: 0.
