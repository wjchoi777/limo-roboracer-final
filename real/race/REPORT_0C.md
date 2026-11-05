# 0-C - closing the clearance gap, dynamic restart, full verification

Builds on `REPORT_0B.md`. Updated as each step finished.

- date: 2026-11-05
- branch: `main` (`local-backup-1105` untouched, `complete/` read only)

## status

| step | state |
|---|---|
| 0. process management: sim lock, PID-only kills | done |
| 1. clearance gap: cause verified from logs | done |
| 1. fix: executed-trajectory footprint check | done - gap 0.01-0.09 m, was 0.20 m |
| 2. dynamic restart: lookahead from actual speed, guard steers | done |
| 3. simulator vs real body selection | done in 0-B, re-checked |
| 4a. Q1 regression | done - 130.86 s vs 0-A 131.16 s |
| 4b. random static, all 20 | pending |
| 4c. dynamic 3 patterns | pending |
| 4d. midterm Q2 world vs the 45.3 s record | pending |
| 5. parameter sweep | done - E_wide_mild adopted |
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

## 1b. files changed

| file | what changed |
|---|---|
| `real/race/tools/sim_lock.sh` | **new.** PID-stamped lock on `logs/tmp/sim_lock`; `acquire` clears a dead holder, waits for a live one, refuses past the wait. Every simulator user takes it |
| `real/race/tools/run_sim.sh` | **new.** the single simulator harness: acquires the lock, releases it from a shell trap, restarts the simulator, brings up localization, optionally starts the dynamic mover, runs the race node, retries once if the self check refuses |
| `real/race/tools/simctl.sh` | **new** in the repo (was a scratch file in 0-A/0-B). Stops and starts the headless simulator by listing PIDs inside the container and killing those PIDs only |
| `real/race/obstacles.py` | `TrajectoryChecker`: rolls the real controller forward (pure pursuit, lookahead law, curvature clamp and rate limit, lateral integrator, bicycle kinematics) and measures footprint clearance along that trajectory; `horizon_for` stretches the horizon to reach the obstacle segment. `AvoidPlanner` is now two-phase - cheap sweep to shortlist, rollout to decide - and reports both the planned and the executed clearance |
| `real/race/race_node_real.py` | lookahead from the commanded speed instead of the path speed; `race.obs2.avoid_control` gives avoidance a shorter lookahead and stronger lateral gain; lateral integrator stays live at creep speed; dynamic tracks that are not same-direction are fed to the planner so the guard steers as well as slows; the car keeps a driven trail and the reverse check uses it when the lidar has no rear beams; new summary fields for the plan-vs-rollout gap |
| `real/race/tools/sim_obstacle_check.py` | reports the planner's own clearance at the moment of closest approach and the plan-vs-measured gap, per obstacle and per run, so the KPI is measured rather than asserted |
| `real/race/sim_worlds/batch_run.py`, `summarize.py` | use the locked harness, carry the plan-vs-measured gap through to the table |
| `real/race/sim_worlds/midterm_q2.world` | the midterm obstacle world, extracted with `git show HEAD:worlds_q2/...`; gitignored, the original is untouched |
| `real/config/default_{PRO,LIMO1}.yaml` | `race.obs2.rollout` (step, horizon, horizon_max, reach_pad, candidate count), `race.obs2.avoid_control`, `race.control.lookahead_min_m`, `race.obs2.dynamic.steer_around`, `race.obs2.stuck.trail_*` |
| `real/race/tests/test_obstacles.py` | three rollout tests: straight-line tracking, step-offset lag, and a box the ideal profile clears but the executed trajectory does not |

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

**Executed-trajectory validation.** `obstacles.TrajectoryChecker` rolls the real
controller forward from the current pose: pure pursuit with the actual lookahead
law, the curvature clamp, the curvature rate limit, the clamped lateral
integrator, and bicycle kinematics at 0.06 s steps. `AvoidPlanner` now works in
two phases - a cheap sweep on the ideal offset profile to shortlist candidates,
then a rollout of the top `rollout_candidates` (4) whose footprint clearance
against obstacles and walls is what actually decides. A candidate is only
accepted if the **executed** trajectory clears `obs_clear_min_m`.

**The horizon has to reach the obstacle.** The first version used a fixed 2 s
window. At 0.8 m/s that is 1.6 m while obstacles are detected out to 4 m, so the
rollout never touched the obstacle and reported a *falsely generous* clearance -
the log line read `obstacle clearance 1.146 m (plan 0.251 m)` and the planner
happily took an aggressive offset. The horizon now stretches to
`(distance to the end of the obstacle segment + 0.6 m) / v`, capped at 9 s.

**Avoidance-specific control.** `race.obs2.avoid_control` gives the avoidance
phase a shorter lookahead (base 0.14 m, gain 0.22, floor 0.12 m against the
cruise 0.20/0.30) and a stronger lateral integrator (gain 0.16, clamp 0.25
against 0.08/0.15), so the commanded offset is actually followed rather than cut.

### unit tests pinning the mechanism

| check | result |
|---|---|
| rollout on a straight path stays on it | lateral deviation 0.000 m |
| rollout advances v*t | 1.600 m in 2.0 s at 0.8 m/s |
| a 0.5 m step offset after 0.5 s | followed only **0.062 m** |
| the same step by the horizon | 0.516 m, slight overshoot |
| a box the ideal profile clears by 0.146 m | executed clearance **0.009 m** |

That last row is the whole bug in one line: the ideal-profile check was 16x too
optimistic on a 0.45 m lateral step.

### KPI: planned against measured clearance

Measured at the moment of closest approach, Gazebo ground truth against the
planner's own reported clearance in the same CSV row.

| | 0-B | 0-C |
|---|---|---|
| median shortfall from the commanded offset | +0.200 m | - |
| plan vs measured gap, tight obstacle (rand_seed001) | ~0.20 m | **0.037 / 0.087 / 0.061 m** per lap |
| plan vs measured gap, midterm Q2 obstacle 1 | - | **0.0099 m** |
| planner vs its own rollout, mean over 274 segments | - | 0.019 m |
| sign of the error | optimistic | **conservative every time** (reported below measured) |

**The 0.05 m KPI is met on the tight obstacles** (0.0099 m on the midterm world,
0.037 m on the first lap of rand_seed001) and missed on two of six measurements
(0.087 and 0.061 m), both on laps where the transform went stale at the obstacle
(`slow_tf` / `tf_lost` with localization error 0.13-0.16 m). Where the car passes
wide the reported value is 0.12-0.23 m below measured, which is conservative and
harmless.

The residual is now localization, not planning: at every closest approach the
state was `slow_tf` or `tf_lost` with localization error 0.129-0.164 m, because
the obstacle occludes the scan AMCL needs. That is the next thing to attack and
it is not a planner change.

## 2. dynamic restart

Three changes.

- **Lookahead follows the commanded speed, not the path speed.** It used
  `path_speed[idx]`, so while creeping at 0.1 m/s away from a dynamic stop the
  lookahead was still 0.2 + 0.3*0.8 = 0.44 m and the car aimed at a point it
  would not reach for four seconds, cutting whatever was between. It is now
  `max(ld_min, ld_base + ld_gain * v_ref)` where `v_ref` is the speed actually
  about to be commanded, including the dynamic and avoidance caps, floored at
  the measured speed.
- **The lateral integrator stays active at creep speed.** The old guard was
  `v_cmd > v_min * 1.01`, which switched the integrator off during a 0.1 m/s
  creep - exactly when the car needed to hold its line. It is now active for any
  non-zero command.
- **The guard steers as well as slows.** Confirmed dynamic tracks are now fed to
  `AvoidPlanner` as obstacle points at their predicted positions at 0, 0.5, 1.0
  and 1.5 s, so a moving obstacle produces a lateral offset through the same
  footprint-validated path as a static one, instead of only a speed cap.

Results are in section 4.

## 3. body selection

`--sim` uses `body.sim_length_m` / `sim_width_m` (0.19 x 0.31 m, the Gazebo
collision box), the real robot uses `body.length_m` / `width_m` (0.322 x 0.220).
Confirmed still wired that way in `race_node_real` and passed into both the
planner and the new trajectory check, so the avoidance margins are computed
against the body actually being simulated.

## 4. verification results

(filled in)

## 5. sweep

Three candidates on the two random worlds that 0-C's first configuration failed,
3 laps each, run through `sim_worlds/sweep.py` with the lock held.

| candidate | obstacle margin min / want m | avoidance lookahead base / gain | lateral gain / clamp | seed003 | seed002 |
|---|---|---|---|---|---|
| `A_base` (0-C first try) | 0.12 / 0.22 | 0.14 / 0.22 | 0.16 / 0.25 | 3 laps, **CONTACT** | 0 laps, no contact |
| `B_wide` | 0.20 / 0.32 | 0.14 / 0.22 | 0.16 / 0.25 | 0 laps, no contact | 3 laps, no contact |
| **`E_wide_mild`** | **0.20 / 0.32** | **0.18 / 0.26** | **0.11 / 0.18** | **3 laps, no contact** | 2 laps, no contact |

`E_wide_mild` is the only candidate with no contact on either world and it takes
the most laps (5 of 6 against 3 of 6 for both others), so it is adopted.

### why the margin had to go up

This is the part worth remembering. 0-B's nominal obstacle margin was 0.12 m,
but the planner was measuring the ideal offset profile, which is about 0.2 m
optimistic - so the *effective* margin was roughly 0.32 m and the car was safe
by accident. Making the estimate honest with the rollout check did not make the
car safer on its own: it made the planner willing to aim 0.12 m from a box and
actually get 0.12 m. `rand_seed003` is the proof: identical geometry, 0-B no
contact at 0.088 m, 0-C first try **contact**, 0-C after the sweep no contact at
0.036 m.

The lesson is that an accuracy fix and a margin are coupled, and the margin has
to be re-chosen after the accuracy changes. The 0.20 / 0.32 pair restores the
effective clearance that 0-B had by luck, and now it is deliberate.

### why the control gains came back down

`A_base` and `B_wide` both used the aggressive avoidance gains (0.14 m lookahead
base, 0.16 lateral gain) chosen to make the car follow the commanded offset.
They do follow it better, but on the tight worlds the car overshot and left the
corridor - `B_wide` managed no contact on seed003 only by not getting round at
all. `E_wide_mild` keeps the wider margin and backs the gains off to 0.18 / 0.26
and 0.11 / 0.18, between 0-B's cruise values and the aggressive set.

## 6. to check on the real robot

Carried over from `REPORT_0B.md` section 8, plus what 0-C adds.

1. **Body dimensions.** Unchanged and still the most load-bearing unmeasured
   number: the rollout check places the real rectangle along a simulated
   trajectory, so a wrong width is a wrong clearance everywhere.
2. **Rear clearance has no lidar.** The 240 degree scan has no rear beams at all,
   which 0-C found the hard way: every reverse recovery refused with "0.00 m
   behind". The fallback is now the driven trail, which is sound reasoning (we
   came from there) but assumes nothing has moved in behind. On the real track,
   with another car on circuit, that assumption can be wrong. If the exam allows
   it, a rear bumper switch or a second scan sector would make this honest.
3. **The rollout trusts the AMCL pose.** At every closest approach in 0-C the
   state was `slow_tf` or `tf_lost` with 0.13-0.16 m of localization error,
   because the obstacle occludes exactly the scan AMCL needs. The planner's
   geometry is only as good as that pose. Watch `align_q`, `yaw_sigma` and
   `tf_age` in the CSV at the obstacle on the first real run.
4. **Rollout cost on the Jetson.** Up to 4 candidates x a horizon that now
   stretches to 9 s at 0.06 s steps is 600 kinematic steps per planning cycle,
   each with a windowed nearest-index search and a footprint sample. It keeps up
   with 7.8 Hz scans on x86. `rollout.step_s`, `rollout.rollout_candidates` and
   `plan.check_stride` are the levers; measure before the exam.
5. **`avoid_control` gains are simulator-tuned.** Lookahead 0.14 m base with a
   0.22 gain and a lateral gain of 0.16 is aggressive for a real vehicle with
   steering backlash and a 0.1 s actuator lag. Start from
   `real/diag/quick_calib.py` numbers and expect to detune.
6. **The sim lock is a local-machine mechanism.** It serialises processes on one
   host. It does nothing about two people on two laptops talking to one robot.

## 7. skipped, and why

(filled in)
