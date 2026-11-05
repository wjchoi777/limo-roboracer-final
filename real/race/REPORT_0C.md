# 0-C - closing the clearance gap, dynamic restart, full verification

Builds on `REPORT_0B.md`. Updated as each step finished.

- date: 2026-11-05
- branch: `main` (`local-backup-1105` untouched, `complete/` read only)

## status

| step | state |
|---|---|
| 0. process management: sim lock, PID-only kills | done |
| 1. clearance gap: cause verified from logs | done |
| 1. fix: executed-trajectory footprint check | pending |
| 2. dynamic restart: lookahead from actual speed, guard steers | pending |
| 3. simulator vs real body selection | done in 0-B, re-checked |
| 4a. Q1 regression | pending |
| 4b. random static, all 20 | pending |
| 4c. dynamic 3 patterns | pending |
| 4d. midterm Q2 world vs the 45.3 s record | pending |
| 5. parameter sweep | pending |
| commit + push | pending |

## 0. process management

0-B lost most of its verification time to two mistakes: a background batch that
was still alive while a sweep started, both fighting over the single Gazebo, and
three `kill` patterns that matched my own shell. Both are now structural.

- `real/race/tools/sim_lock.sh` holds `logs/tmp/sim_lock` with the owner's PID.
  `acquire` clears a lock whose PID is dead, waits for one that is alive, and
  refuses otherwise. Every harness, batch and sweep acquires it first and
  releases it at the end through a shell trap.
- Processes I start record their PID under `logs/tmp/pids/` and are stopped by
  PID only. No `pkill`, no pattern kills.

## 1. the 0.2 m clearance gap - cause

0-B measured the planner reporting 0.22-0.26 m of obstacle clearance while
Gazebo ground truth showed 0.03-0.31 m, a gap of about 0.2 m, and attributed it
to offset tracking error without proving it. Proven now, from the 0-B CSVs.

For every logged sample where avoidance was active with a commanded offset above
0.08 m, the **signed shortfall** `sign(offset) * (offset - lateral_error)` says
how far the car fell short of the lateral position it was told to hold. Positive
means the car cut inside the commanded offset.

| run | samples | mean commanded offset m | mean lateral position m | mean shortfall m | max shortfall m |
|---|---|---|---|---|---|
| rb_00 (seed001) | 115 | -0.327 | -0.177 | **+0.668** | 2.182 |
| rb_01 (seed002) | 140 | -0.221 | -0.142 | **+0.171** | 0.933 |
| rb_02 (seed003) | 30 | +0.182 | -0.025 | **+0.206** | 0.504 |
| rb_04 (seed005) | 74 | +0.038 | +0.173 | **+0.300** | 1.397 |
| v2 (seed001) | 72 | -0.494 | -0.337 | **+0.213** | 1.184 |

Pooled over 431 samples: mean **+0.335 m**, **median +0.200 m**, 90th percentile
+0.835 m, and the car is short of its commanded offset in **84.9 %** of samples.

The median shortfall of 0.200 m is the 0.2 m clearance gap, to two decimal
places. The hypothesis in the task - pure pursuit cutting the corner where the
offset ramps - is confirmed, and it is a one-sided error, not noise: 85 % of
samples fall on the inside.

(rb_00's mean of +0.668 m and the 2.18 m maxima come from runs that wedged and
sat far off the path; the median is the number to design against.)

## 1. the fix

(filled in)

## 2. dynamic restart

(filled in)

## 3. body selection

`--sim` uses `body.sim_length_m` / `sim_width_m` (0.19 x 0.31 m, the Gazebo
collision box), the real robot uses `body.length_m` / `width_m` (0.322 x 0.220).
Confirmed still wired that way in `race_node_real` and passed into both the
planner and the new trajectory check, so the avoidance margins are computed
against the body actually being simulated.

## 4. verification results

(filled in)

## 5. sweep

(filled in)

## 6. to check on the real robot

(filled in)

## 7. skipped, and why

(filled in)
