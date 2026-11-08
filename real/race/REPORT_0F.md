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
| 1. progressive margin relaxation | pending |
| 2. recovery cycles instead of settling | pending |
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

(filled in)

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
