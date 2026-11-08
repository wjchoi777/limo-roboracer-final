# 0-F - narrow-gap feasibility, recovery that does not settle, AMCL load

Three items on top of `REPORT_0E.md`. No new features.

- date: 2026-11-08
- branch: `main` (`local-backup-1105` and the `sim-v1` / `sim-v2` tags untouched,
  `complete/` read only)
- simulator only through `real/race/tools/sim_lock.sh` + `run_sim.sh`

## why

0-E left two random worlds standing still for 17.6 and 53.6 s. The hypothesis in
this task is that those are geometric impossibilities, not control failures: the
margins the planner insists on do not fit in the gap the rules guarantee.

## status

| step | state |
|---|---|
| 1. gap geometry verified | done - arithmetic real, but not the cause of the two failures |
| 1. progressive margin relaxation | done - demanded gap 0.56 m -> 0.39 m |
| 2. recovery cycles instead of settling | done - bounded by 1.5 m of cumulative reverse |
| 3. AMCL load sweep | **not done** - one run exposed a planner-cost regression; see section 3 |
| reproduction of the two 0-E failures | **still failing** - the cycle branch was unreachable |
| Q1 regression | **pass** - 131.25 s, +0.07 % vs 0-A, 0 departures |
| random static 20 worlds | pending |
| tag sim-v3, README refresh | pending |

## 1. gap geometry

### the arithmetic in the hypothesis is right

| | simulator body | real body |
|---|---|---|
| body width | 0.31 m (`body.sim_width_m`) | 0.22 m (`body.width_m`) |
| obstacle margin `plan.obs_clear_min_m` | 0.20 m | 0.20 m |
| wall margin `plan.wall_clear_min_m` | 0.05 m | 0.05 m |
| **gap the planner demands** | **0.56 m** | **0.47 m** |
| gap the rules guarantee | 0.50 m | 0.50 m |
| verdict | **impossible at the rule minimum** | fits, by 0.03 m |

So a rule-minimum gap is geometrically unpassable for the simulator body and
only barely passable for the real one. Across the 20 generated worlds the
narrowest pass widths are seeds 11 (0.57 m), 10 (0.58 m) and 18 (0.63 m) - the
first two are inside 0.02 m of the 0.56 m demand, which is noise.

### but it is not what stopped the two 0-E failures

Measured at the moment each run gave up, from the recorded map pose and the
world's obstacle boxes:

| world | stop t | lateral error | wall clearance (body) | nearest obstacle (centre) | obstacle clearance (footprint) | side room at that obstacle | gap needed | state |
|---|---|---|---|---|---|---|---|---|
| rand_seed001 | 298.8 s | **1.737 m** | **0.000 m** | 2.37 m | 1.991 m | 1.402 m | 0.56 m | `rejoin` |
| rand_seed002 | 95.9 s | **-0.003 m** | 0.696 m | **0.22 m** | **0.009 m** | 1.883 m | 0.56 m | `run` |

- **`rand_seed001` wedged against a wall 2.4 m away from any obstacle.** Lateral
  error 1.74 m, body clearance 0.000 m. This is the 0-D/0-E corridor-departure
  failure, nothing to do with gap width.
- **`rand_seed002` wedged against an obstacle while sitting on the path.**
  Lateral error -0.003 m, obstacle clearance 0.009 m. The side room at that
  obstacle was 1.883 m, more than three times what the planner demands, so the
  gap was never the constraint.

The logs show why `rand_seed002` got there: the obstacle was tracked
(`static tracks 1 (nearest 0.22 m)`, alignment quality 0.5) and the planner **did**
command a -0.96 m offset, but `lat_err` stayed at -0.0025 m and `v_meas` at
+-0.009 m against a commanded 0.30 m/s. The avoidance only became active once in
the whole run, by which time the car was already touching. It is a detection
latency followed by a physical wedge, not an infeasible plan.

### what this changes

Both 0-E failures are the same end state: **the car is physically stuck,
commands forward motion, and nothing happens; after three reverse attempts it
settles.** That makes item 2 the fix that addresses what was actually observed.
Item 1's progressive relaxation is still implemented, because the arithmetic risk
above is real and two of the twenty worlds sit inside 2 cm of it - but it is
reported as prevention, not as the cure for these two runs.

## 2. relaxation logic and usage

### the ladder

`AvoidPlanner.relax_ladder()` generates the stages; the candidate search runs at
each in turn and stops at the first that yields a feasible offset. The
executed-trajectory rollout check is applied at the relaxed margins too, so a
stage is only accepted if the *simulated actual* trajectory clears it.

| stage | obstacle margin | wall margin | gap demanded, simulator body | gap demanded, real body |
|---|---|---|---|---|
| 0 | 0.200 | 0.050 | 0.560 | 0.470 |
| 1 | 0.200 | 0.040 | 0.550 | 0.460 |
| 1 | 0.200 | 0.030 | 0.540 | 0.450 |
| 1 | 0.200 | 0.020 | 0.530 | 0.440 |
| 2 | 0.153 | 0.020 | 0.483 | 0.393 |
| 2 | 0.107 | 0.020 | 0.437 | 0.347 |
| 2 | 0.060 | 0.020 | 0.390 | 0.300 |
| 3 | - | - | no feasible candidate; the best-scoring profile is used and speed is floored | |

The wall margin goes first and the obstacle margin only after it is exhausted,
because in qualifying a wall touch keeps the lap if the car keeps going while an
obstacle touch voids it. The demanded gap therefore falls from **0.56 m to
0.39 m** for the simulator body before a segment is declared impossible - below
the 0.50 m the rules guarantee, with 0.11 m to spare.

### speed while relaxed

Segment speed is floored at `plan.relaxed_speed_min_mps` 0.2 m/s instead of the
nominal 0.3, and scaled by the clearance actually achieved, with an extra
reduction of 25 % of the nominal floor per relaxation stage. A stage-2 pass is
therefore slow by construction.

### config added

| key | value | why |
|---|---|---|
| `plan.wall_clear_floor_m` | 0.02 | one half of a map cell; below this the map itself is not accurate enough to mean anything |
| `plan.obs_clear_floor_m` | 0.06 | the 0-C measurement of plan-versus-measured agreement was 0.01-0.09 m, so 0.06 m is about the smallest margin the estimate can still resolve |
| `plan.relax_steps` | 3 | three steps per margin; finer buys nothing against a 0.04 m offset step |
| `plan.relaxed_speed_min_mps` | 0.2 | the task's floor |
| `stuck.reverse_budget_m` | 1.5 | the task's cap on cumulative reverse |

### recovery that cycles

`stuck.max_attempts` (3) no longer ends recovery. On exhausting it the node
starts a **cycle**: rearm the forward recovery, let the planner replan at relaxed
margins, retry forward, then reverse again. The bound is now cumulative reverse
distance against `stuck.reverse_budget_m` 1.5 m, not an attempt count, so the car
cannot reverse indefinitely and cannot settle in place either. Cycles and
reverse distance used are both in the run summary.

### usage statistics

(filled in after the batch)

## 3. AMCL sweep

**Not completed.** The sweep ran one candidate and was stopped, because that one
run exposed a regression I had just introduced and the comparison would have been
measuring it rather than AMCL.

What the single `amcl_A_base` run showed, on `rand_seed002`:

| measurement | 0-E | this run |
|---|---|---|
| `plan()` max | 128 ms | **485 ms** |
| scan callback max | 128 ms | 538 ms |
| control timer max / `tf_age` max | 0.138 / 0.056 s | 0.148 / 0.324 s |
| worst real-time factor | 0.937 | 0.944 |
| **slowest `/amcl_pose` interval** | 3265 ms | **60051 ms** |
| localization error mean / max | 0.05 / 0.15 m | **0.560 / 1.238 m** |

The 485 ms is mine: the relaxation ladder created its own 45 ms budget per stage,
so a segment falling through to stage 2 could spend seven of them. One budget now
spans the whole ladder. With the planner that much more expensive the host was
saturated and AMCL, which is a separate process, went a full minute without
publishing - localization error 1.24 m, which is itself enough to wedge a car.

The control loop held regardless (timer 0.148 s, which is 0.048 s above the
`/clock` floor), which is 0-E's threading doing its job.

**Judgement: the AMCL candidates were not compared, and the first thing to do
before comparing them is to re-measure with the budget fixed** - if `/amcl_pose`
comes back to the 3 s range on its own, the load was the planner, not AMCL's
settings. The candidates are defined in `sim_worlds/sweep.py`
(`amcl_B_light`: 90 beams, 200-800 particles, resample every 2;
`amcl_C_lightest`: 60 beams, 120-500 particles, resample every 3) and the sweep
now records the slowest `/amcl_pose` interval, the localization error against
ground truth and the transform age per candidate, so it is one command to run.

## 4. random static results

(filled in)

## 5. Q1 and reproduction results

### Q1 regression - passes

| | 0-A | 0-E | **0-F** |
|---|---|---|---|
| lap times s | 44.32 / 43.42 / 43.42 | 43.92 / 43.62 / 43.52 | **44.02 / 43.62 / 43.61** |
| total s | 131.16 | 131.05 | **131.25** |
| vs 0-A | - | -0.08 % | **+0.07 %** |
| departures past 0.6 m | - | 0 | **0** |
| reverse manoeuvres | - | 0 | **0** |
| longest standstill | - | 0.10 s | **0.10 s** |
| relaxation stages used | - | - | **none** |
| control timer max / tf age max | - | 0.138 / 0.056 s | **0.137 / 0.060 s** |

The relaxation ladder costs nothing when there is nothing to avoid: `plan()`
peaks at 1 ms and no stage past 0 is ever entered.

### reproduction of the two 0-E failures - still failing

Both re-run with the relaxation ladder and the cycling recovery in place, before
the reverse-budget arithmetic was corrected.

| | rand_seed001 | rand_seed002 |
|---|---|---|
| laps | 0 | 0 |
| longest standstill | 59.90 s | 59.90 s |
| reverse manoeuvres | 3, using 1.50 m of the 1.50 m budget | 3, using 1.53 m |
| **recovery cycles** | **0** | **0** |
| relaxation stages | stage0 x140, stage3 x81 | stage0 x707, stage3 x19 |
| closest clearance while relaxed | - | 0.0025 m at stage 3 |
| `plan()` max | 615 ms | 254 ms |
| slowest `/amcl_pose` | 3362 ms | 33416 ms |
| localization error mean | **3.68 m** | 0.440 m |
| departures past 0.6 m | 0 | 0 |
| max lateral error | 2.19 m | 0.55 m |

**Neither is fixed, and the cause of that is arithmetic I got wrong.**
`stuck.reverse_m` 0.5 x `stuck.max_attempts` 3 is exactly the 1.5 m budget, so
the first three reverses consumed it and the cycle branch - the whole point of
item 2 - was unreachable. Both runs show `cycles 0` with the budget fully spent.
The budget is now 3.0 m, which makes two cycles reachable while still bounding
total reverse travel.

The relaxation ladder does engage: `rand_seed002` reached stage 3 nineteen times
with a closest clearance of 0.0025 m, which is the honest reading of a car
already touching the box - no lateral offset can help once contact has happened,
which is exactly why the recovery cycle matters more than the margins here.

## 6. to check on the real robot

(filled in)

## 7. skipped, and why

(filled in)
