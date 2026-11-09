# 0-I - the sim-v3-candidate code review, worked through

Every item the review raised, with a reproducing test first, the fix, and the
result. Two items are recorded as **not applied** with the measurement that
decided it. Reviewed commit: `f2d3082` (`sim-v3-candidate`).

- date: 2026-11-09
- branch: `main`
- tests: `real/race/tests/test_safety.py` (new, 122 checks) and the existing
  `test_obstacles.py`; both pass
- out of scope by instruction: K2, K4

## 1. item by item

| # | severity | verdict | reproducing test | what changed |
|---|---|---|---|---|
| 1 | critical | **fixed** | stale plan, dynamic stop, creep-contact and estop each commanded 0.1 m/s; a zero-cap plan commanded 0.8 m/s | `decide_speed()` returns speed and stop reasons; the `v_min` floor applies only with no stop reason; the plan cap applies unconditionally |
| 2 | high | **fixed** | SIGINT/SIGTERM run, last command inspected | one gated `publish_cmd()`; shutdown sets finished, cancels the timer, then halts; both signals routed through `request_stop()` |
| 3 | high | **fixed** | publisher forced zero while estopped; release gated on `started` | estop engage publishes zero immediately; release clears `started` so a fresh `go` is needed |
| 4 | high | **fixed** | `plan_age_of()` from the input scan; `None` before the first plan | age measured from the scan the plan was built on; `no_plan` is a stop reason; scan watchdog added |
| 5 | high | **fixed** | two snapshots built; the first proven unchanged | `PlanSnapshot` holds offsets, caps, dynamic verdict and input times; one atomic swap; control reads one snapshot |
| 6 | high | **fixed**, 3 revisions | a box on the approach to a clear target | the arc pure pursuit will actually drive is footprint-checked against walls, static and predicted dynamic obstacles |
| 7 | high | **fixed** | index 400 on an 800-point circle resolved to 39, 15.81 m away | `rollout()` takes the tracked index, global search as fallback |
| 8 | high | **fixed**, 2 revisions | quaternion yaw and beam placement | full `map -> base_link` at the scan stamp plus the mounting yaw; a scan with no transform is skipped and counted |
| 9 | high | **fixed** | NaN and +-inf speed and curvature | `finite_cmd()` in the publisher, zero and an error state on failure, counted |
| 10 | high | **fixed** | gate predicate, distance arithmetic, mode permission | off in every mode; `--allow-reverse` for q1-q3 only, refused in `race`; fires only on exhausted forward recovery, no clear forward arc and a 2.5 s standstill; 0.15 m/s, step bounded by rear clearance minus stopping distance, 0.6 m budget; re-checked every cycle |
| 11 | medium | **partly applied** | cell-centre round trip, origin yaw, grey-205 classification | half-cell centring and rotated-origin refusal applied; **the threshold change was reverted**, see section 2 |
| 12 | medium | **fixed** | hashes compared | image **and** YAML hash checked; mismatch refuses to start, `--force` overrides |
| 13 | medium | **fixed** | override, environment, unknown name, key ranges | CLI, then `LIMO_MODEL`, then device tree; unknown name refused; SIM fallback refused for driving tools; safety keys range-checked |
| 14 | medium | **fixed** | verdict matrix over abort, error, refusal, missing input | FAIL on an exception, INCOMPLETE on abort/refusal/missing input/no measurement, exit 2 |
| 15 | medium | **fixed** | shell syntax check | image, `LIMO_MODEL`, `ROS_DOMAIN_ID` and the workspace mount compared; mismatch exits 3 pointing at `--recreate` |
| 16 | suspected | **fixed as a labelling bug** | curvature sign against body yaw | the published command is bit-identical; `reverse_steer()` now reports the commanded curvature and both labels, and the README has a wheels-off-the-ground procedure |
| K5 | medium | **fixed** | path verdict gate | a non-PASS path verdict refuses to start |

Two mistakes of mine that the tests caught, recorded because they matter:

- My first item 16 attempt **flipped the reverse curvature** to make it match the
  label. That would have steered the car into the obstacle it was escaping. The
  motion was already correct; only the words were wrong.
- My first item 13 refusal was broad enough to block `precompute_real.py`, which
  never drives. `Session` now takes `drives=False` and only the three tools that
  command motion set it.

## 2. item 11, third point: not applied

The review asked for the YAML `occupied_thresh` and `free_thresh` to replace the
hardcoded 250 and 10 grey levels in trinary mode. **Applying it broke the stack,
and the numbers are unambiguous.**

The sim map holds exactly three values: 0 occupied (3322 cells), 205 unknown
(36319) and 254 free (35791). Through the YAML thresholds, 205 gives an occupancy
probability of `1 - 205/255 = 0.196`, which is below `free_thresh` 0.25, so every
unknown cell became free - the free count went from 35791 to **72110**, and the
entire unknown region became drivable.

| measured on the obstacle-free Q1 track | old thresholds | YAML thresholds |
|---|---|---|
| phantom static tracks | **0** | **8** |
| laps completed | 3 | **0** |
| avoidance offsets commanded | none | up to 1.3 m around mapped walls |
| rebuilt path max `|kappa|` | 1.40 | 1.84, 13 points over the cap |
| rebuilt path body clearance | 0.269 m | 0.206 m |

Trinary therefore keeps `px >= 250` for known free and `px <= 10` for known
occupied, which is what this stack needs: unknown must not be drivable. A test
pins 205 as neither free nor occupied. The YAML thresholds are used for the
`scale` and `raw` modes, where they are meaningful, and an unsupported mode is
now refused instead of guessed at.

The other two parts of item 11 are applied: pixel centres remove a systematic
2.5 cm bias, and a rotated map origin is refused rather than silently dropped.
**Consequence to carry forward:** a global path built before this change sits
2.5 cm off the wall field and must be rebuilt with `precompute_real.py`. The
sim_track path was rebuilt and re-verified (PASS, 42.99 m, max `|kappa|` 1.40,
body clearance 0.269 m).

## 3. Q1 regression - passes

| | 0-A | sim-v3-candidate | **after the fixes** |
|---|---|---|---|
| lap times s | 44.32 / 43.42 / 43.42 | 44.02 / 43.62 / 43.52 | **44.22 / 43.52 / 43.51** |
| total s | 131.16 | 131.16 | **131.24** |
| vs 0-A | - | 0.00 % | **+0.06 %** |
| departures past 0.6 m | - | 0 | **0** |
| longest standstill | - | 0.11 s | **0.30 s** |
| phantom static tracks | - | 0 | **0** |

Well inside the +3 % limit, on the rebuilt path.

## 4. random static batch, 20 rule-compliant two-obstacle worlds

### after the review fixes, reverse off (the default)

| seed | laps | longest stop | class | reverses | reverse used | aborts | no-escape holds | rejoin rejects |
|---|---|---|---|---|---|---|---|---|
| 001 | 1 | 59.2 s | b | 0 | 0.00 m | 0 | 11 | 38619 |
| 002 | 0 | 60.0 s | e | 0 | 0.00 m | 0 | 0 | 27334 |
| 003 | 3 | 15.3 s | e | 0 | 0.00 m | 0 | 0 | 2 |
| 004 | 3 | 0.2 s | **pass** | 0 | 0.00 m | 0 | 0 | 0 |
| 005 | 3 | 0.2 s | **pass** | 0 | 0.00 m | 0 | 0 | 238 |
| 006 | 3 | 0.4 s | **pass** | 0 | 0.00 m | 0 | 0 | 0 |
| 007 | 3 | 0.4 s | **pass** | 0 | 0.00 m | 0 | 0 | 0 |
| 008 | 1 | 59.9 s | e | 0 | 0.00 m | 0 | 0 | 1713 |
| 009 | 3 | 0.3 s | **pass** | 0 | 0.00 m | 0 | 0 | 1405 |
| 010 | 0 | 59.9 s | d | 0 | 0.00 m | 0 | 0 | 0 |
| 011 | 0 | 59.9 s | e | 0 | 0.00 m | 0 | 1 | 0 |
| 012 | 0 | 59.9 s | b | 0 | 0.00 m | 0 | 0 | 0 |
| 013 | 3 | 7.3 s | e | 0 | 0.00 m | 0 | 0 | 2022 |
| 014 | 1 | 59.9 s | b | 0 | 0.00 m | 0 | 12 | 22857 |
| 015 | 3 | 0.3 s | **pass** | 0 | 0.00 m | 0 | 0 | 0 |
| 016 | 0 | 59.9 s | e | 0 | 0.00 m | 0 | 0 | 0 |
| 017 | 3 | 0.2 s | **pass** | 0 | 0.00 m | 0 | 0 | 0 |
| 018 | 0 | 60.4 s | e | 0 | 0.00 m | 0 | 12 | 1149 |
| 019 | 0 | 60.0 s | e | 0 | 0.00 m | 0 | 2 | 27940 |
| 020 | 0 | 63.2 s | c | 0 | 0.00 m | 0 | 12 | 29347 |

7 of 20 pass; wedges 13
failure classes: {'b': 3, 'e': 8, 'd': 1, 'c': 1}



### before and after

| seed | laps before -> after | longest stop before -> after | passes |
|---|---|---|---|
| 001 | 0 -> 1 | 60.9 -> 59.2 s | no -> no |
| 002 | 0 -> 0 | 59.9 -> 60.0 s | no -> no |
| 003 | 3 -> 3 | 0.1 -> 15.3 s | yes -> no |
| 004 | 3 -> 3 | 0.8 -> 0.2 s | yes -> yes |
| 005 | 3 -> 3 | 0.1 -> 0.2 s | yes -> yes |
| 006 | 3 -> 3 | 0.8 -> 0.4 s | yes -> yes |
| 007 | 0 -> 3 | 59.9 -> 0.4 s | no -> yes |
| 008 | 1 -> 1 | 62.4 -> 59.9 s | no -> no |
| 009 | 3 -> 3 | 0.7 -> 0.3 s | yes -> yes |
| 010 | 0 -> 0 | 60.0 -> 59.9 s | no -> no |
| 011 | 0 -> 0 | 59.9 -> 59.9 s | no -> no |
| 012 | 2 -> 0 | 59.9 -> 59.9 s | no -> no |
| 013 | 0 -> 3 | 59.9 -> 7.3 s | no -> no |
| 014 | 1 -> 1 | 59.9 -> 59.9 s | no -> no |
| 015 | 3 -> 3 | 0.1 -> 0.3 s | yes -> yes |
| 016 | 1 -> 0 | 59.9 -> 59.9 s | no -> no |
| 017 | 3 -> 3 | 1.9 -> 0.2 s | yes -> yes |
| 018 | 0 -> 0 | 59.9 -> 60.4 s | no -> no |
| 019 | 0 -> 0 | 61.1 -> 60.0 s | no -> no |
| 020 | 0 -> 0 | 59.9 -> 63.2 s | no -> no |

| metric | sim-v3-candidate | after the fixes |
|---|---|---|
| worlds passing, 3 laps and standstill under 4.5 s | **7 of 20** | **7 of 20** |
| worlds completing 3 laps | 7 | **9** |
| total laps | 26 | **30** |
| reverse manoeuvres | **100** | **0** |
| reverse distance used | **52.49 m** | **0.00 m** |
| localization error mean, passing worlds | 0.060 m | 0.050 m |

**The pass count is unchanged at 7 of 20, and the stack now achieves it without
reversing at all.** That is the result worth stating plainly: 100 reverse
manoeuvres and 52.49 m of blind reversing in the baseline became zero, which is
exactly what review items 10 and K1 asked for, while laps went up rather than
down - 7 worlds completing three laps became 9, and total laps 26 became 30.

Two worlds gained outright: `rand_seed007` 0 to 3 laps and now passing, and
`rand_seed013` 0 to 3. Two lost: `rand_seed012` 2 to 0 and `rand_seed016` 1 to 0.
One world completes three laps but no longer passes: `rand_seed003` holds once
for 15.3 s against the 4.5 s rule, where before it never stopped. `rand_seed013`
is in the same position with 7.3 s. Those holds are the new `blocked` stop
reason doing its job - the planner reported no feasible plan and the car stopped
instead of pushing in at 0.1 m/s - and they are counted as failures here, which
is the honest reading of the rule.

### failure classes, 0-G taxonomy

| class | count | reading |
|---|---|---|
| (a) off the path before meeting an obstacle | **0** | as in 0-G, this never happens |
| (b) wrong avoidance side | 3 | |
| (c) toward the wall while rejoining | 1 | down from 8 of 14 in 0-G |
| (d) trapped between two obstacles | 1 | |
| (e) other | 8 | mostly stopped with no feasible plan and no forward escape |

13 wedges across 20 worlds. The shift from class (c) to class (e) is the clearest
structural change: cars no longer end up pinned against walls after a rejoin,
because the rejoin approach is now collision-checked, and instead they stop while
still clear, reporting that no plan and no forward escape exist. That is a better
failure to have.

## 5. reverse as insurance, 11 failing worlds with --allow-reverse

| seed | laps off -> on | longest stop | reverses | distance | aborts |
|---|---|---|---|---|---|
| 001 | 1 -> 1 | 60.0 s | 2 | 0.32 m | 1 |
| 002 | 0 -> 0 | 60.1 s | 0 | 0.00 m | 0 |
| 008 | 1 -> 0 | 61.8 s | 0 | 0.00 m | 0 |
| 010 | 0 -> 0 | 59.9 s | 0 | 0.00 m | 0 |
| 011 | 0 -> 1 | 59.9 s | 0 | 0.00 m | 0 |
| 012 | 0 -> 0 | 59.9 s | 0 | 0.00 m | 0 |
| 014 | 1 -> 0 | 59.9 s | 1 | 0.34 m | 0 |
| 016 | 0 -> 0 | 59.9 s | 0 | 0.00 m | 0 |
| **018** | **0 -> 3** | 11.7 s | 2 | 0.53 m | 1 |
| 019 | 0 -> 0 | 60.4 s | 0 | 0.00 m | 0 |
| 020 | 0 -> 0 | 59.9 s | 0 | 0.00 m | 0 |

**Reverse fired 5 times across 11 worlds, using 1.18 m in total**, against the
baseline's 100 manoeuvres and 52.49 m across 20. Two of the five aborted
mid-manoeuvre on the per-cycle re-check, which is the new safety behaviour
working. `rand_seed018` went from 0 laps to 3 on two reverses totalling 0.53 m,
so the insurance does earn its place - but it is insurance, not a strategy: eight
of the eleven worlds never qualified for it, and the gate logged why each time.

## 6. dynamic patterns - regressed

| pattern | sim-v2 | sim-v3-candidate code, gates off | **after the fixes, reverse off** | with --allow-reverse |
|---|---|---|---|---|
| `cross` | 2 laps | 3 laps | **0 laps** | 1 lap |
| `follow` | 3 laps | 3 laps | **2 laps** | not run |
| `shuttle` | 2 laps | 0 laps | **0 laps** | 0 laps |

**This is a real regression and the reverse policy explains only part of it.**
With `--allow-reverse` the `cross` pattern recovers to 1 lap, so roughly a third
of that loss is the deliberate reverse-off default; the rest is not accounted
for. `shuttle` failed its self check on localization covariance in the reverse-off
run, which is a startup condition rather than a driving result, and it was
already 0 before these changes.

The dynamic patterns are the one place where this work is clearly worse than
`sim-v3-candidate`, and no attempt was made to tune it back - the remaining
budget went into the static batch and the safety items, which is where the review
pointed.

## 7. shutdown, estop and signal behaviour

| scenario | result |
|---|---|
| SIGINT during a run | `stop requested: signal 2`, last published command `(0.0, 0.0)` |
| SIGTERM during a run | `stop requested: signal 15`, last published command `(0.0, 0.0)` |
| `/race/estop` true | `estop ENGAGED from /race/estop, zero published` |
| `/race/estop` false | `estop released, type go then Enter to restart` - no automatic restart |
| process exit | `last published command` printed every time, always `(0.0, 0.0)` |

The publisher-level guarantees are also pinned deterministically in
`test_safety.py`: after `request_stop()` no later call can publish a drive
command, and nothing positive follows the stop in the recorded command history.

## 8. what is still wrong

- **7 of 20 on the static batch, against a target of 18.** The safety work did
  not change that number. 0-G and 0-H established why, and 0-H's conclusion
  stands: avoidance expressed as a lateral offset of a fixed global path cannot
  reason about the car's turning radius. Section 4's class (e) count is the same
  finding from a different angle - the planner now correctly reports that no
  feasible plan exists, which is honest but not a lap.
- **Dynamic patterns are worse**, section 6, partly by the reverse policy and
  partly unexplained.
- **`rand_seed003` and `rand_seed013` hold past 4.5 s** while completing three
  laps. The hold is correct behaviour - no feasible plan - but it breaks the
  competition rule, and the rule cannot be met by stopping.
- **`rejoin_rejected_targets` reaches tens of thousands** on wedged worlds. The
  count is per candidate per tick so it is not alarming in itself, but it means
  the rejoin search is doing a great deal of work to conclude nothing is safe.
- **Reverse is untested on the real car.** The sign convention, the stopping
  distance and the rear clearance all come from the simulator, where `/odom` is
  ground truth. The README procedure exists for exactly this.
- K2 and K4 were left alone by instruction.

## 9. tag

**`sim-v4-candidate`, not `sim-v4`.** On the acceptance metric the result is
equal, not better - 7 of 20 both before and after - and the dynamic patterns
regressed. Sixteen review items were fixed, including five that could have made
the car drive through a stop command, and the static batch improved on laps while
eliminating all reversing; but "better than `sim-v3-candidate`" is not what the
measurements say overall, so the tag stays a candidate.
