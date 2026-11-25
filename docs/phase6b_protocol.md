# Phase 6b evaluation protocol: swing safety fix

Written and committed before the held-out runs.

## Why

The Phase 6 held-out evaluation ([phase6_protocol.md](phase6_protocol.md), frozen commit
`69fcb27`, seeds 600-609) did not meet its criterion. Two ORBİS runs had a contact between two
arms, and two baseline runs had one too: 4 of 300 runs. Replays showed the same failure each
time. Two arms walking toward each other each started a swing while the other's centre was
just beyond the 3 m sensing range (3.00-3.08 m), so neither checked the other, and the swings
ended on the same disc or neighbouring discs. The other two parts of the criterion were met,
and so was the secondary criterion.

Phase 6b asks whether the corrected safety check removes these contacts without losing what
Phase 6 showed.

## The changes

All five changes are in the onboard controller and task execution shared by every policy.
No parameter was tuned, and the sensing range is unchanged.

1. **The fix for the contacts.** Before a swing, an arm now checks every arm with any part
   within 3 m of any part of its own body, instead of every arm whose centre is within 3 m of
   its centre. The rest of a swing, including a carried unit, never reaches more than
   `SWING_REACH_M` = 1.4 m beyond the arm's body at that moment. The largest value measured
   over 2,822 swings in six development and held-out missions was 1.28 m, and a test checks
   every swing of a short mission against the bound. Since 2 x 1.4 m + 0.08 m < 3 m, two arms
   that cannot see each other when either one starts a swing cannot come within the 8 cm
   clearance during it. An arm that does see the other checks its current pose and the rest of
   any swing it has started, as before.

The first change sent robots along different paths in development, and four latent faults in
the frozen code then showed up in runs that had been fine before. Each was traced in a replay:

2. **Picking up a unit beside another arm.** A foot may rest next to a standing unit. If
   another arm then picked the unit up, the unit became part of the picker's volume inside
   the other arm's margin (2.4 cm in one development run, and in two Phase 6 held-out runs).
   Every swing of either arm then started inside the margin, so neither could move. An arm
   now picks up a unit only if the unit already keeps the 8 cm clearance from every sensed
   arm, and otherwise waits and signals as for any blocked swing.
3. **Putting a hanging foot down.** An arm with a free foot tried only the 6 discs nearest
   its goal. After a tool swap at a rack, all 6 can be out of reach while other discs are not,
   and the arm stood on one foot for the rest of the run. It now goes on to the other discs
   when every failure was out of reach rather than an arm in the way.
4. **Holding from a posture that cannot reach the site.** A carrying arm on a disc from which
   the site is in principle reachable was given the hold task, failed to reach, and could not
   walk while carrying, and this repeated every step. It now sets the unit down and picks it
   up again from another posture, and does not try holding from that disc for 60 s.
5. **Swinging past a unit that is being picked up.** Near the ends of a swing, an arm may
   pass closer than 8 cm to a unit standing on a disc. If another arm was already picking that
   unit up, the unit became part of that arm during the swing, and the two arms ended up 2.4 cm
   apart. A unit whose pick has started now counts as part of the picking arm.

Nothing else changed: mission, faults, networks, policies, criteria and analysis are as in
Phase 6.

## Development check

Development used seeds 0-3, as in Phase 6. The four Phase 6 held-out runs that had contacts
were also replayed with the fix, to confirm the diagnosis. They are not part of this
evaluation.

With change 1 alone, the development sweep (seeds 0-3, 120 runs) had no contacts, but 5 runs
that had finished in the Phase 6 development sweep did not finish (1 ORBİS, 4 central), and
one central run came within 2.4 cm of another arm. Changes 2-5 came from replaying those runs.

With all five changes (`results/phase6b/development.json`):

| Policy | Completed of 24 | Mean kB per robot |
| --- | ---: | ---: |
| `orbis` | 24 | 32 |
| `orbis_relay` | 23 | 52 |
| `gossip_1s` | 24 | 250 |
| `gossip_3s` | 23 | 138 |
| `central` | 21 | 69 |

No run had a contact, and no two arms came closer than 8.0 cm. None of the failed runs was
blocked. Two central failures (4 robots, `contested`) had arms idle without assignments. The
`gossip_3s` and `orbis_relay` failures had most of the team trying to pick up the last unit,
which stood on an overhead disc in a corner 0.49 m from the failed robot, and getting in each
other's way. These were not changed. On the development data ORBİS met both the primary and
the secondary criterion.

With all five changes, the four Phase 6 held-out runs that had contacts completed without
contact, with at least 8.1 cm between arms.

## Seeds

Held-out evaluation uses seeds 650-659, which no version of the code has run. The code is
frozen at the commit recorded in the results manifest, and nothing is tuned after the
held-out runs.

## Criteria

The primary and secondary criteria are those of Phase 6, word for word, applied to seeds
650-659:

1. **Safety:** no robot-robot or robot-structure contact in any held-out ORBİS run.
2. **Reliability:** in each of the 6 conditions, ORBİS completes at least 80% of the runs
   that were possible (not blocked).
3. **Degraded networks:** in at least 3 of the 4 `constrained` and `contested` conditions,
   ORBİS is clearly faster than the central coordinator, not clearly slower than 1 s gossip,
   and sends clearly less data than 1 s gossip.

Secondary: in every condition, clearly less data per robot per minute than both gossip
policies, and completed runs no fewer than the best policy's, less one.

Contacts in baseline runs are reported as well, since the fix applies to every policy.

## Analysis

`SEED_START=650 OUT=results/phase6b ./scripts/run_phase6.sh` runs the evaluation, and
`scripts/analyze_phase6.py` writes `results/phase6b/comparison.md`.
