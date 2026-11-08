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
| 3. AMCL load sweep | pending |
| reproduction of the two 0-E failures | pending |
| Q1 regression | pending |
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

(filled in)

## 4. random static results

(filled in)

## 5. Q1 and dynamic results

(filled in)

## 6. to check on the real robot

(filled in)

## 7. skipped, and why

(filled in)
