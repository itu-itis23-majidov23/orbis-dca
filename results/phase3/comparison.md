# Phase 3 held-out comparison

Mean report time counts unreported persons at the 6-hour horizon. Ratios are joint
divided by the comparison policy: the geometric mean over paired seeds, with a 95%
bootstrap interval. Below 1 means the joint policy was faster or used less data.
Each class is represented by its fastest variant in that condition.

## Results by condition

| Team | Profile | Policy | Seeds | Reported | Mean report time (min) | Latency after confirmation (min) | kB per robot | Collisions | Extra UAVs lost |
| ---: | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 10 | clear | cbba | 10 | 92% | 127.0 | 7.8 | 261.6 | 0 | 0.00 |
| 10 | clear | comm_forward | 10 | 100% | 113.8 | 23.6 | 24.9 | 0 | 0.20 |
| 10 | clear | comm_linked | 10 | 61% | 186.9 | 10.7 | 46.4 | 0 | 0.20 |
| 10 | clear | fixed_forward | 10 | 100% | 117.1 | 24.1 | 162.0 | 0 | 0.60 |
| 10 | clear | fixed_forward_slow | 10 | 100% | 115.8 | 26.0 | 58.5 | 0 | 0.10 |
| 10 | clear | fixed_linked | 10 | 60% | 188.2 | 11.1 | 371.4 | 0 | 0.10 |
| 10 | clear | joint | 10 | 100% | 104.0 | 12.0 | 24.7 | 0 | 0.30 |
| 10 | clear | motion | 10 | 100% | 97.8 | 8.8 | 150.5 | 0 | 0.10 |
| 10 | clear | motion_slow | 10 | 100% | 108.0 | 11.7 | 57.9 | 0 | 0.10 |
| 10 | clear | scripted_relay | 10 | 91% | 118.0 | 8.3 | 228.8 | 0 | 0.20 |
| 10 | dead_zone | cbba | 10 | 77% | 175.8 | 38.2 | 368.9 | 0 | 0.00 |
| 10 | dead_zone | comm_forward | 10 | 100% | 160.5 | 53.3 | 36.1 | 0 | 0.00 |
| 10 | dead_zone | comm_linked | 10 | 61% | 215.7 | 47.5 | 63.0 | 0 | 0.00 |
| 10 | dead_zone | fixed_forward | 10 | 100% | 136.0 | 39.8 | 238.1 | 0 | 0.00 |
| 10 | dead_zone | fixed_forward_slow | 10 | 97% | 157.7 | 52.9 | 107.0 | 0 | 0.10 |
| 10 | dead_zone | fixed_linked | 10 | 61% | 212.5 | 47.1 | 343.1 | 0 | 0.10 |
| 10 | dead_zone | joint | 10 | 98% | 135.6 | 27.2 | 37.7 | 0 | 0.00 |
| 10 | dead_zone | motion | 10 | 99% | 132.4 | 26.8 | 250.0 | 0 | 0.10 |
| 10 | dead_zone | motion_slow | 10 | 97% | 139.6 | 27.4 | 97.9 | 0 | 0.30 |
| 10 | dead_zone | scripted_relay | 10 | 85% | 143.0 | 23.1 | 272.5 | 0 | 0.00 |
| 10 | multi_zone | cbba | 10 | 78% | 176.6 | 29.8 | 426.3 | 0 | 0.00 |
| 10 | multi_zone | comm_forward | 10 | 100% | 158.8 | 47.4 | 33.2 | 0 | 0.00 |
| 10 | multi_zone | comm_linked | 10 | 57% | 199.5 | 11.6 | 50.6 | 0 | 0.00 |
| 10 | multi_zone | fixed_forward | 10 | 100% | 166.8 | 52.0 | 321.8 | 0 | 0.00 |
| 10 | multi_zone | fixed_forward_slow | 10 | 100% | 163.2 | 50.7 | 102.1 | 0 | 0.00 |
| 10 | multi_zone | fixed_linked | 10 | 55% | 205.4 | 14.7 | 401.8 | 0 | 0.00 |
| 10 | multi_zone | joint | 10 | 92% | 149.9 | 30.3 | 37.9 | 0 | 0.00 |
| 10 | multi_zone | motion | 10 | 99% | 152.0 | 29.1 | 318.6 | 0 | 0.20 |
| 10 | multi_zone | motion_slow | 10 | 97% | 163.3 | 33.8 | 113.7 | 0 | 0.50 |
| 10 | multi_zone | scripted_relay | 10 | 86% | 149.3 | 21.2 | 339.1 | 0 | 0.00 |
| 10 | harsh | cbba | 10 | 65% | 257.6 | 117.5 | 472.9 | 0 | 0.10 |
| 10 | harsh | comm_forward | 10 | 96% | 192.8 | 70.2 | 42.4 | 0 | 0.30 |
| 10 | harsh | comm_linked | 10 | 37% | 310.6 | 149.9 | 75.5 | 0 | 0.00 |
| 10 | harsh | fixed_forward | 10 | 96% | 181.1 | 65.7 | 337.1 | 0 | 0.00 |
| 10 | harsh | fixed_forward_slow | 10 | 100% | 189.0 | 73.5 | 111.3 | 0 | 0.10 |
| 10 | harsh | fixed_linked | 10 | 49% | 275.6 | 121.5 | 427.1 | 0 | 0.00 |
| 10 | harsh | joint | 10 | 84% | 186.2 | 41.7 | 48.9 | 0 | 0.10 |
| 10 | harsh | motion | 10 | 90% | 173.8 | 42.6 | 375.0 | 0 | 0.20 |
| 10 | harsh | motion_slow | 10 | 86% | 190.4 | 49.5 | 133.1 | 0 | 0.20 |
| 10 | harsh | scripted_relay | 10 | 76% | 214.2 | 83.6 | 414.1 | 0 | 0.00 |
| 20 | clear | cbba | 10 | 91% | 149.8 | 9.8 | 392.3 | 0 | 0.50 |
| 20 | clear | comm_forward | 10 | 99% | 104.5 | 11.5 | 37.4 | 0 | 1.20 |
| 20 | clear | comm_linked | 10 | 82% | 137.7 | 6.3 | 51.2 | 0 | 0.60 |
| 20 | clear | fixed_forward | 10 | 99% | 101.1 | 11.9 | 248.6 | 0 | 0.30 |
| 20 | clear | fixed_forward_slow | 10 | 98% | 120.3 | 18.4 | 99.0 | 0 | 0.50 |
| 20 | clear | fixed_linked | 10 | 80% | 144.9 | 6.5 | 434.1 | 0 | 0.60 |
| 20 | clear | joint | 10 | 100% | 105.4 | 9.1 | 35.1 | 0 | 0.90 |
| 20 | clear | motion | 10 | 99% | 113.5 | 9.0 | 289.5 | 0 | 0.80 |
| 20 | clear | motion_slow | 10 | 92% | 131.5 | 8.9 | 120.2 | 0 | 0.80 |
| 20 | clear | scripted_relay | 10 | 100% | 108.3 | 6.5 | 245.5 | 0 | 0.50 |
| 20 | dead_zone | cbba | 10 | 86% | 197.7 | 45.2 | 422.2 | 0 | 0.60 |
| 20 | dead_zone | comm_forward | 10 | 97% | 167.7 | 43.5 | 49.1 | 0 | 0.60 |
| 20 | dead_zone | comm_linked | 10 | 76% | 201.0 | 41.3 | 59.9 | 0 | 0.80 |
| 20 | dead_zone | fixed_forward | 10 | 93% | 171.6 | 41.2 | 382.8 | 0 | 0.70 |
| 20 | dead_zone | fixed_forward_slow | 10 | 97% | 173.1 | 47.3 | 122.4 | 0 | 0.50 |
| 20 | dead_zone | fixed_linked | 10 | 78% | 192.0 | 38.3 | 420.6 | 0 | 0.50 |
| 20 | dead_zone | joint | 10 | 94% | 161.1 | 31.4 | 52.5 | 0 | 0.40 |
| 20 | dead_zone | motion | 10 | 98% | 165.8 | 33.5 | 384.1 | 0 | 0.20 |
| 20 | dead_zone | motion_slow | 10 | 94% | 179.0 | 37.4 | 122.4 | 0 | 0.90 |
| 20 | dead_zone | scripted_relay | 10 | 86% | 180.7 | 33.4 | 398.2 | 0 | 0.70 |
| 20 | multi_zone | cbba | 10 | 80% | 202.3 | 33.7 | 451.7 | 0 | 0.10 |
| 20 | multi_zone | comm_forward | 10 | 96% | 168.2 | 47.7 | 44.3 | 0 | 1.00 |
| 20 | multi_zone | comm_linked | 10 | 77% | 185.1 | 25.5 | 55.9 | 0 | 0.20 |
| 20 | multi_zone | fixed_forward | 10 | 99% | 164.5 | 53.8 | 326.5 | 0 | 1.00 |
| 20 | multi_zone | fixed_forward_slow | 10 | 96% | 186.3 | 61.0 | 125.0 | 0 | 1.20 |
| 20 | multi_zone | fixed_linked | 10 | 79% | 178.4 | 28.2 | 475.9 | 0 | 0.10 |
| 20 | multi_zone | joint | 10 | 99% | 144.1 | 23.6 | 45.1 | 0 | 1.00 |
| 20 | multi_zone | motion | 10 | 98% | 149.6 | 24.8 | 376.0 | 0 | 0.70 |
| 20 | multi_zone | motion_slow | 10 | 96% | 162.4 | 27.2 | 122.8 | 0 | 0.80 |
| 20 | multi_zone | scripted_relay | 10 | 92% | 157.4 | 24.6 | 360.0 | 0 | 0.20 |
| 20 | harsh | cbba | 10 | 72% | 242.8 | 87.3 | 480.5 | 0 | 1.10 |
| 20 | harsh | comm_forward | 10 | 95% | 198.5 | 87.3 | 56.0 | 0 | 0.50 |
| 20 | harsh | comm_linked | 10 | 76% | 215.5 | 75.0 | 72.9 | 0 | 0.30 |
| 20 | harsh | fixed_forward | 10 | 94% | 195.2 | 76.4 | 371.2 | 0 | 1.00 |
| 20 | harsh | fixed_forward_slow | 10 | 95% | 212.7 | 98.0 | 132.1 | 0 | 0.90 |
| 20 | harsh | fixed_linked | 10 | 78% | 209.0 | 60.1 | 470.3 | 0 | 0.50 |
| 20 | harsh | joint | 10 | 82% | 193.7 | 50.4 | 63.7 | 0 | 0.80 |
| 20 | harsh | motion | 10 | 84% | 200.4 | 56.7 | 470.0 | 0 | 0.40 |
| 20 | harsh | motion_slow | 10 | 89% | 181.9 | 51.3 | 148.3 | 0 | 0.80 |
| 20 | harsh | scripted_relay | 10 | 88% | 203.7 | 71.8 | 422.3 | 0 | 0.60 |
| 50 | clear | cbba | 5 | 89% | 154.8 | 9.4 | 442.8 | 0 | 2.60 |
| 50 | clear | comm_forward | 5 | 99% | 113.3 | 10.9 | 61.2 | 0 | 3.40 |
| 50 | clear | comm_linked | 5 | 84% | 143.4 | 6.9 | 82.8 | 0 | 3.20 |
| 50 | clear | fixed_forward | 5 | 98% | 108.4 | 9.8 | 392.8 | 0 | 4.20 |
| 50 | clear | fixed_forward_slow | 5 | 99% | 136.2 | 26.1 | 138.7 | 0 | 5.00 |
| 50 | clear | fixed_linked | 5 | 83% | 144.8 | 7.7 | 482.3 | 0 | 1.80 |
| 50 | clear | joint | 5 | 98% | 113.2 | 5.4 | 81.0 | 0 | 4.40 |
| 50 | clear | motion | 5 | 99% | 122.9 | 6.2 | 450.5 | 0 | 2.20 |
| 50 | clear | motion_slow | 5 | 95% | 139.1 | 9.3 | 158.3 | 0 | 4.20 |
| 50 | clear | scripted_relay | 5 | 98% | 114.8 | 7.6 | 340.7 | 0 | 2.00 |
| 50 | dead_zone | cbba | 5 | 80% | 207.9 | 26.2 | 466.2 | 0 | 3.80 |
| 50 | dead_zone | comm_forward | 5 | 95% | 178.5 | 45.0 | 77.6 | 0 | 8.00 |
| 50 | dead_zone | comm_linked | 5 | 74% | 189.3 | 20.3 | 78.6 | 0 | 5.20 |
| 50 | dead_zone | fixed_forward | 5 | 92% | 177.0 | 42.0 | 440.0 | 0 | 7.40 |
| 50 | dead_zone | fixed_forward_slow | 5 | 96% | 180.2 | 48.1 | 151.5 | 0 | 6.20 |
| 50 | dead_zone | fixed_linked | 5 | 74% | 182.4 | 19.4 | 460.8 | 0 | 4.00 |
| 50 | dead_zone | joint | 5 | 88% | 174.5 | 25.0 | 82.0 | 0 | 6.80 |
| 50 | dead_zone | motion | 5 | 89% | 182.5 | 29.7 | 452.6 | 0 | 5.20 |
| 50 | dead_zone | motion_slow | 5 | 91% | 183.8 | 27.8 | 151.0 | 0 | 7.60 |
| 50 | dead_zone | scripted_relay | 5 | 90% | 163.6 | 20.8 | 455.4 | 0 | 4.80 |
| 50 | multi_zone | cbba | 5 | 84% | 210.5 | 40.6 | 446.9 | 0 | 4.60 |
| 50 | multi_zone | comm_forward | 5 | 89% | 168.7 | 34.0 | 79.1 | 0 | 8.20 |
| 50 | multi_zone | comm_linked | 5 | 73% | 182.4 | 21.6 | 77.3 | 0 | 6.20 |
| 50 | multi_zone | fixed_forward | 5 | 90% | 166.7 | 37.5 | 452.5 | 0 | 7.60 |
| 50 | multi_zone | fixed_forward_slow | 5 | 84% | 184.5 | 38.7 | 150.3 | 0 | 8.00 |
| 50 | multi_zone | fixed_linked | 5 | 74% | 178.5 | 20.1 | 458.1 | 0 | 5.00 |
| 50 | multi_zone | joint | 5 | 90% | 162.9 | 23.1 | 82.6 | 0 | 7.00 |
| 50 | multi_zone | motion | 5 | 92% | 166.9 | 25.8 | 440.1 | 0 | 7.80 |
| 50 | multi_zone | motion_slow | 5 | 83% | 188.7 | 26.9 | 155.5 | 0 | 5.60 |
| 50 | multi_zone | scripted_relay | 5 | 82% | 169.5 | 19.8 | 452.5 | 0 | 5.60 |
| 50 | harsh | cbba | 5 | 72% | 256.7 | 81.9 | 469.7 | 0 | 2.60 |
| 50 | harsh | comm_forward | 5 | 97% | 208.6 | 75.7 | 92.8 | 0 | 3.80 |
| 50 | harsh | comm_linked | 5 | 68% | 223.7 | 61.0 | 91.4 | 0 | 3.60 |
| 50 | harsh | fixed_forward | 5 | 88% | 218.7 | 79.1 | 450.9 | 0 | 6.20 |
| 50 | harsh | fixed_forward_slow | 5 | 91% | 223.6 | 81.3 | 155.2 | 0 | 3.60 |
| 50 | harsh | fixed_linked | 5 | 74% | 218.4 | 66.8 | 453.1 | 0 | 3.60 |
| 50 | harsh | joint | 5 | 87% | 190.6 | 46.7 | 89.7 | 0 | 4.00 |
| 50 | harsh | motion | 5 | 84% | 202.2 | 53.0 | 452.6 | 0 | 6.60 |
| 50 | harsh | motion_slow | 5 | 86% | 204.4 | 54.8 | 156.0 | 0 | 3.60 |
| 50 | harsh | scripted_relay | 5 | 75% | 220.0 | 65.0 | 449.8 | 0 | 5.40 |

## Joint policy against each class

| Team | Profile | Class | Fastest variant | Time ratio | Time | Data ratio | Data |
| ---: | --- | --- | --- | --- | --- | --- | --- |
| 10 | clear | neither | fixed_forward_slow | 0.90 [0.83, 0.97] | faster | 0.46 [0.39, 0.55] | less |
| 10 | clear | comm-only | comm_forward | 0.92 [0.83, 1.01] | unclear | 0.99 [0.83, 1.14] | unclear |
| 10 | clear | motion-only | motion | 1.05 [0.96, 1.14] | unclear | 0.17 [0.15, 0.19] | less |
| 10 | clear | scripted relay | scripted_relay | 0.90 [0.73, 1.08] | unclear | 0.13 [0.08, 0.21] | less |
| 10 | clear | CBBA | cbba | 0.85 [0.66, 1.07] | unclear | 0.11 [0.07, 0.17] | less |
| 10 | dead_zone | neither | fixed_forward | 1.01 [0.90, 1.10] | unclear | 0.17 [0.14, 0.20] | less |
| 10 | dead_zone | comm-only | comm_forward | 0.88 [0.73, 1.00] | unclear | 1.02 [0.95, 1.11] | unclear |
| 10 | dead_zone | motion-only | motion | 1.02 [0.88, 1.13] | unclear | 0.16 [0.13, 0.19] | less |
| 10 | dead_zone | scripted relay | scripted_relay | 0.98 [0.86, 1.11] | unclear | 0.17 [0.12, 0.24] | less |
| 10 | dead_zone | CBBA | cbba | 0.83 [0.64, 1.06] | unclear | 0.11 [0.08, 0.15] | less |
| 10 | multi_zone | neither | fixed_forward_slow | 0.90 [0.79, 1.07] | unclear | 0.36 [0.28, 0.44] | less |
| 10 | multi_zone | comm-only | comm_forward | 0.96 [0.88, 1.04] | unclear | 1.14 [0.97, 1.33] | unclear |
| 10 | multi_zone | motion-only | motion | 0.95 [0.82, 1.11] | unclear | 0.11 [0.09, 0.14] | less |
| 10 | multi_zone | scripted relay | scripted_relay | 1.01 [0.83, 1.25] | unclear | 0.12 [0.09, 0.17] | less |
| 10 | multi_zone | CBBA | cbba | 0.85 [0.69, 1.06] | unclear | 0.09 [0.07, 0.11] | less |
| 10 | harsh | neither | fixed_forward | 1.04 [0.91, 1.15] | unclear | 0.15 [0.12, 0.18] | less |
| 10 | harsh | comm-only | comm_forward | 0.97 [0.85, 1.12] | unclear | 1.16 [1.01, 1.38] | more |
| 10 | harsh | motion-only | motion | 1.08 [1.01, 1.16] | slower | 0.13 [0.12, 0.16] | less |
| 10 | harsh | scripted relay | scripted_relay | 0.87 [0.77, 0.96] | faster | 0.12 [0.10, 0.15] | less |
| 10 | harsh | CBBA | cbba | 0.72 [0.65, 0.79] | faster | 0.10 [0.09, 0.12] | less |
| 20 | clear | neither | fixed_forward | 1.04 [0.94, 1.14] | unclear | 0.15 [0.11, 0.22] | less |
| 20 | clear | comm-only | comm_forward | 1.01 [0.95, 1.07] | unclear | 0.94 [0.81, 1.09] | unclear |
| 20 | clear | motion-only | motion | 0.93 [0.88, 0.99] | faster | 0.13 [0.11, 0.15] | less |
| 20 | clear | scripted relay | scripted_relay | 0.98 [0.86, 1.11] | unclear | 0.15 [0.11, 0.20] | less |
| 20 | clear | CBBA | cbba | 0.73 [0.61, 0.86] | faster | 0.09 [0.07, 0.12] | less |
| 20 | dead_zone | neither | fixed_forward | 0.93 [0.85, 1.02] | unclear | 0.14 [0.12, 0.16] | less |
| 20 | dead_zone | comm-only | comm_forward | 0.96 [0.89, 1.03] | unclear | 1.06 [0.98, 1.16] | unclear |
| 20 | dead_zone | motion-only | motion | 0.95 [0.86, 1.05] | unclear | 0.14 [0.12, 0.15] | less |
| 20 | dead_zone | scripted relay | scripted_relay | 0.89 [0.84, 0.96] | faster | 0.13 [0.11, 0.16] | less |
| 20 | dead_zone | CBBA | cbba | 0.80 [0.68, 0.95] | faster | 0.13 [0.10, 0.16] | less |
| 20 | multi_zone | neither | fixed_forward | 0.89 [0.81, 0.98] | faster | 0.14 [0.12, 0.18] | less |
| 20 | multi_zone | comm-only | comm_forward | 0.88 [0.80, 0.95] | faster | 1.02 [0.93, 1.13] | unclear |
| 20 | multi_zone | motion-only | motion | 0.96 [0.89, 1.06] | unclear | 0.12 [0.11, 0.14] | less |
| 20 | multi_zone | scripted relay | scripted_relay | 0.94 [0.82, 1.07] | unclear | 0.13 [0.10, 0.15] | less |
| 20 | multi_zone | CBBA | cbba | 0.72 [0.63, 0.81] | faster | 0.10 [0.09, 0.11] | less |
| 20 | harsh | neither | fixed_forward | 1.00 [0.92, 1.08] | unclear | 0.17 [0.15, 0.20] | less |
| 20 | harsh | comm-only | comm_forward | 0.99 [0.87, 1.12] | unclear | 1.20 [0.97, 1.54] | unclear |
| 20 | harsh | motion-only | motion_slow | 1.06 [0.97, 1.19] | unclear | 0.43 [0.40, 0.46] | less |
| 20 | harsh | scripted relay | scripted_relay | 0.95 [0.90, 1.01] | unclear | 0.15 [0.13, 0.18] | less |
| 20 | harsh | CBBA | cbba | 0.78 [0.70, 0.87] | faster | 0.13 [0.12, 0.14] | less |
| 50 | clear | neither | fixed_forward | 1.04 [0.94, 1.17] | unclear | 0.21 [0.16, 0.28] | less |
| 50 | clear | comm-only | comm_forward | 1.00 [0.93, 1.10] | unclear | 1.33 [1.19, 1.49] | more |
| 50 | clear | motion-only | motion | 0.92 [0.81, 1.04] | unclear | 0.18 [0.15, 0.21] | less |
| 50 | clear | scripted relay | scripted_relay | 0.99 [0.85, 1.16] | unclear | 0.25 [0.18, 0.38] | less |
| 50 | clear | CBBA | cbba | 0.74 [0.59, 0.92] | faster | 0.18 [0.15, 0.23] | less |
| 50 | dead_zone | neither | fixed_forward | 0.99 [0.87, 1.09] | unclear | 0.19 [0.18, 0.19] | less |
| 50 | dead_zone | comm-only | comm_forward | 0.98 [0.93, 1.02] | unclear | 1.06 [0.98, 1.22] | unclear |
| 50 | dead_zone | motion-only | motion | 0.95 [0.87, 1.03] | unclear | 0.18 [0.17, 0.19] | less |
| 50 | dead_zone | scripted relay | scripted_relay | 1.06 [0.97, 1.16] | unclear | 0.18 [0.17, 0.19] | less |
| 50 | dead_zone | CBBA | cbba | 0.84 [0.77, 0.94] | faster | 0.18 [0.17, 0.19] | less |
| 50 | multi_zone | neither | fixed_forward | 0.98 [0.91, 1.06] | unclear | 0.18 [0.18, 0.19] | less |
| 50 | multi_zone | comm-only | comm_forward | 0.97 [0.86, 1.08] | unclear | 1.04 [1.01, 1.10] | more |
| 50 | multi_zone | motion-only | motion | 0.98 [0.92, 1.04] | unclear | 0.19 [0.17, 0.20] | less |
| 50 | multi_zone | scripted relay | scripted_relay | 0.97 [0.87, 1.06] | unclear | 0.18 [0.18, 0.19] | less |
| 50 | multi_zone | CBBA | cbba | 0.78 [0.74, 0.81] | faster | 0.18 [0.18, 0.19] | less |
| 50 | harsh | neither | fixed_linked | 0.87 [0.83, 0.92] | faster | 0.20 [0.19, 0.21] | less |
| 50 | harsh | comm-only | comm_forward | 0.91 [0.89, 0.94] | faster | 0.97 [0.91, 1.02] | unclear |
| 50 | harsh | motion-only | motion | 0.94 [0.88, 0.99] | faster | 0.20 [0.19, 0.21] | less |
| 50 | harsh | scripted relay | scripted_relay | 0.87 [0.80, 0.93] | faster | 0.20 [0.19, 0.21] | less |
| 50 | harsh | CBBA | cbba | 0.74 [0.70, 0.80] | faster | 0.19 [0.18, 0.21] | less |

## Tally across conditions

- Joint vs neither: time 3 faster, 0 slower, 9 unclear; data 12 less, 0 more, 0 unclear.
- Joint vs comm-only: time 2 faster, 0 slower, 10 unclear; data 0 less, 3 more, 9 unclear.
- Joint vs motion-only: time 2 faster, 1 slower, 9 unclear; data 12 less, 0 more, 0 unclear.
- Joint vs scripted relay: time 3 faster, 0 slower, 9 unclear; data 12 less, 0 more, 0 unclear.
- Joint vs CBBA: time 9 faster, 0 slower, 3 unclear; data 12 less, 0 more, 0 unclear.

## Pre-registered criterion

Joint must be clearly faster than the best motion-only and the best communication-only
variant, without clearly more data than the best motion-only variant, in at least 5 of
the 9 dead-zone conditions, with no collisions.

| Team | Profile | Met |
| ---: | --- | --- |
| 10 | dead_zone | no |
| 10 | multi_zone | no |
| 10 | harsh | no |
| 20 | dead_zone | no |
| 20 | multi_zone | no |
| 20 | harsh | no |
| 50 | dead_zone | no |
| 50 | multi_zone | no |
| 50 | harsh | yes |

Conditions met: 1 of 9. Collisions in all held-out runs: 0. Criterion not met.
