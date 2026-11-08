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
| 1. rollout check at relaxed margins | done - section 4a, and it removes every bogus relaxed success |
| 2. recovery cycles instead of settling | done - bounded by 3.0 m of cumulative reverse |
| 3. AMCL load sweep | **abandoned on evidence** - AMCL is not involved; sections 3 and 3a |
| reproduction of the two 0-E failures | **still failing** - seed001 0 laps, seed002 2 laps |
| Q1 regression | **pass** - 131.25 s, +0.07 % vs 0-A, 0 departures |
| random static 20 worlds | **done - 6 of 20 against a target of 18**; section 4 |
| cause isolation, 5 variants | done - section 3a |
| README refresh | done |
| tag | **`sim-v3-candidate`**, not `sim-v3` - see the verdict below |

## verdict

**0-F does not meet its acceptance criteria and is not better than `sim-v2`.**
The random-20 batch gives 6 of 20 against a target of 18. On the four worlds
`sim-v2` actually drove (seeds 001-004) it scored 2 of 4 and 0-F also scores
2 of 4, so there is no measured improvement to tag as a release. The tag is
`sim-v3-candidate`.

What 0-F does deliver is a corrected understanding, and three of the four
hypotheses it was asked to test came out negative:

- the gap geometry arithmetic is real but caused neither 0-E failure (section 1)
- AMCL settings and AMCL load are not involved at all (sections 3, 3a)
- near-range lidar dropout from hugging walls does not happen (section 3a)
- margin relaxation, once held honestly to the executed trajectory, almost never
  finds a plan (section 4a)

Two genuine defects were found and fixed: the relaxation ladder had never
executed a relaxed stage because the time budget was per segment and stage 0 ate
it, and relaxed candidates were adopted on their planned clearance while their
executed clearance was near zero. Both are real bugs with measured before and
after. Neither wins laps, because the cars are not failing for want of margin -
they enter pockets they cannot drive out of, which is the next piece of work and
is named in section 4a rather than attempted.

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

**Judgement: AMCL settings are not the cause, and the lighter candidates are
rejected.** The isolation experiment in section 3a settles it. `amcl_B_light`
was run as variant (B) and made localization roughly twenty times worse
(0.687 m mean against 0.036 m) while the car still failed to complete a lap, so
there is no version of "lighter AMCL" worth adopting here. The 0-E parameters
(180 beams, 500-2000 particles, resample every 1) stay exactly as they are, and
no AMCL parameter was changed anywhere in 0-F.

The 60 s `/amcl_pose` gap quoted above was two separate artefacts stacked on top
of each other. The planner budget defect inflated it, and - the larger part - a
long `/amcl_pose` interval is mostly **not** a starvation signal at all: AMCL only
republishes when the filter updates, so a car standing still produces a long gap
by definition. Measuring the actual movement inside the worst gap is what shows
this: 0.016 m in 25.6 s on variant (A). The gap was the symptom of the standstill,
not its cause.

The candidates remain defined in `sim_worlds/sweep.py` and the sweep now records
the slowest `/amcl_pose` interval, the error against ground truth and the
transform age per candidate, but on this evidence running the full sweep is not
worth the simulator time.

## 3a. cause isolation on rand_seed001

Five config-only variants, one run each, same world, nothing else running.
Substitution to note: **(B) as specified was a no-op.** No AMCL parameter was
changed in 0-F (`git diff sim-v2 -- real/config/` shows none), so "revert AMCL to
0-E" would have been identical to (A). (B) was run as `amcl_B_light` instead -
90 beams, 200-800 particles, resample every 2 - so that the AMCL variable
actually varies.

| variant | laps | longest stop | loc err mean / max | longest `/amcl_pose` gap | moved in that gap | plan() p90 / max | relax stages reached |
|---|---|---|---|---|---|---|---|
| (A) 0-F as-is | 0 | 59.93 s | **0.036 / 0.200 m** | 25611 ms | **0.016 m** | 279 / 457 ms | stage0 429, fallback 239 |
| (B) lighter AMCL | 0 | 59.95 s | 0.687 / 1.574 m | 3359 ms | 0.073 m | 277 / 636 ms | stage0 567, fallback 149 |
| (C) 8 ms plan budget | 1 | 59.93 s | 0.932 / 3.365 m | 3409 ms | 0.173 m | 88 / 227 ms | stage0 35, fallback 703 |
| (D) B + C | 0 | 59.92 s | 1.703 / 4.241 m | 5365 ms | 0.002 m | 130 / 234 ms | stage0 39, fallback 532 |
| (E) relaxation off | 1 | 59.94 s | 2.557 / 11.853 m | 3300 ms | 0.089 m | 65 / 266 ms | stage0 240, fallback 55 |

CPU, mean / max per process, sampled every 2 s from `/proc/<pid>/stat`:

| variant | gzserver | amcl | race_node_real |
|---|---|---|---|
| (A) | 18 / 34 % | 5 / 14 % | **114 / 131 %** |
| (B) | 18 / 44 % | 6 / 14 % | 111 / 132 % |
| (C) | 19 / 32 % | 6 / 17 % | 106 / 127 % |
| (D) | 19 / 26 % | 6 / 16 % | 105 / 130 % |
| (E) | 18 / 26 % | 5 / 16 % | 104 / 128 % |

AMCL never exceeds 17 % of a core. The race node sits above one full core in
every variant. Whatever the cost is, it is not AMCL's.

### wheel odometry against ground truth: structurally unmeasurable here

The request was to compare wheel odometry with the Gazebo true value to see
whether the wheels spin while the body is pinned. **That difference cannot be
measured in this simulator.** `libgazebo_ros_ackermann_drive.so` is loaded with
no `odometry_source` tag, so it defaults to world-derived odometry: `/odom` is
computed from the model's true pose, and `--gt-topic` reads the same `/odom`.
They are one signal, so the difference is zero by construction
(mean `|v_meas|` 0.769 against mean `d(gt)/dt` 0.783, the gap being only the
finite-difference window). Wheel slip is unobservable in sim.

This matters for the real robot, and section 6 carries it: the standstill
detector now requires measured pose movement **and** odometry speed, and in sim
the odometry term is trustworthy because it is the true value. On the real robot
it is not - wheels can spin while the body is pinned, which would make the
odometry term report motion and suppress the stuck detector exactly when it is
needed. That is the one place where the sim cannot stand in for the robot.

### state at the moment the error grows

Recorded at each run's worst localization error: nearest wall and obstacle
distance, valid beam fraction, beams at or below `range_min`, relaxation stage.

| variant | at | loc err | body-to-wall | obstacle clr | valid beams | beams <= range_min | nearest valid | stage | state |
|---|---|---|---|---|---|---|---|---|---|
| (A) | 3.3 s | 0.200 m | 0.650 m | n/a | 1.000 | 0 | 0.827 m | 0 | run |
| (B) | 132.9 s | 1.574 m | 0.000 m | 0.010 m | 0.988 | 9 | 0.202 m | 0 | rejoin |
| (C) | 181.0 s | 3.365 m | 0.250 m | 1.232 m | 0.928 | 1 | 0.202 m | 3 | rejoin |
| (D) | 113.6 s | 4.241 m | 0.000 m | 1.078 m | 0.918 | 10 | 0.200 m | 3 | rejoin |
| (E) | 124.7 s | 11.853 m | 0.000 m | n/a | 0.940 | 1 | 0.201 m | 0 | rejoin |

**The near-range dropout hypothesis does not survive this.** Three things rule
it out. The valid beam fraction never falls below 0.918 and beams at or below
`range_min` never exceed 10 of 720, so there is no dropout to speak of even at the
worst moment. Variant (A), the one with relaxation fully enabled, has the *best*
localization of the five (0.036 m mean) and its body never came within 0.18 m of
a wall in 1439 samples - relaxation never put it against a wall at all. And
(E), with relaxation off entirely and 0-E's fixed margins, has the *worst* error
of all five (11.85 m) and still ends up with the body touching a wall
(0.000 m). Wall contact co-occurs with large error, but it happens just as
readily with relaxation disabled, so the causality runs error -> contact, not
relaxation -> contact.

**The long `/amcl_pose` gap is a symptom, not a cause.** AMCL only republishes
when the filter updates, so a stationary car produces a long interval by
definition. Measuring the movement inside the worst gap is what settles it:
0.016 m in 25.6 s on (A), 0.002 m in 5.4 s on (D). The car was parked. Item 3 of
the task was chasing an artefact of the standstill it was meant to explain.

### the cause, and how it was confirmed

| hypothesis | verdict | evidence |
|---|---|---|
| AMCL settings | **ruled out** | (B) made error 19x worse and still failed; AMCL CPU <= 17 % |
| planner CPU load | **not sufficient** | (C) and (D) cut `plan()` to a third and still failed |
| margin relaxation | **ruled out** | (E) with relaxation off failed worst of the five |
| localization collapse | **downstream** | (A) finished with 0.036 m mean error and still failed |

What every variant shares is in the logs, and it is unambiguous: **all 37
fallback events across A, B, C and D report the untouched nominal margins,
`obstacle 0.200 m, wall 0.050 m`.** If a relaxed stage had been attempted the
fallback would report the relaxed figures. So the relaxation ladder - the
headline of item 1 - had never executed a single relaxed stage. The reason is
that the time budget was created *inside* the segment loop and stage 0 consumed
the whole of it, so `if time.time() > t_budget: break` fired before stage 1 was
ever tried. The same defect inflated `plan()` to 457-636 ms, because a
per-segment budget multiplies by the segment count rather than bounding the
call.

### the fix, and what it did and did not achieve

`plan()` now shares one deadline across its segments, and the relaxed stages
draw on a separate `relax_budget_ms` (30 ms) so that they can never take time
from stage 0. One intermediate attempt is worth recording because it failed:
splitting the existing budget evenly across stages starved stage 0, dropping its
success rate from 64 % to 19 %, so the relaxed stages must be given additional
time rather than a share of stage 0's.

`relax_stats` now counts attempted stages as well as successful ones. That
distinction matters and I had initially misread it: a zero stage-1 count means
relaxation never *succeeded*, not that it never ran.

| run | stage0 tried / ok | stage1 tried / ok | stage2 tried / ok | fallback | `plan()` max |
|---|---|---|---|---|---|
| (A) before the fix | - / 429 | never attempted | never attempted | 239 | 457 ms |
| after the budget fix | 651 / 441 | 329 / **0** | still never attempted | 210 | 377 ms |
| `relax_steps: 1` | 218 / 193 | 23 / 0 | **6 / 2** | 23 | 267 ms |

Stage 0's success rate is preserved (68 % against the original 64 %) and the
ladder now works: with `relax_steps` at 3 the three wall-margin entries consumed
the whole relax budget and the obstacle stage was never reached, so the default
is now 1 step per stage, at which the obstacle stage produced **the first relaxed
plans that have ever passed the rollout check**. That is a parameter chosen on a
mechanism plus two measured settings on one world, which is thinner evidence
than a sweep, and it is stated as such.

**What the fix did not do is make rand_seed001 pass.** It still completes 0 laps
with a 60 s standstill. Relaxation succeeded twice in 218 plans, so margin
relaxation was never going to rescue this world - the pocket it wedges in is not
a margin problem. There is a **second, distinct cause** which this experiment
localised but did not fix: the planned offset satisfies the margin while the
executed trajectory does not follow it, `plan_vs_rollout_gap` averaging 0.38 m
and reaching 0.68 m, and the fallback plans graze obstacles at
8.6e-5 to 2.4e-3 m. The car plans a path it cannot drive, noses into an
obstacle, stalls, reverses, and re-enters the same pocket. Isolating that is the
next piece of work and it is not attempted here.

## 3b. how standstill is judged, and whether a spinning wheel counts

Exactly as the code has it. Two independent signals:

- `pose_moved` - the localized map pose has moved more than `stuck.eps_m` over
  the `stuck.trigger_s` window, from the `pose_hist` ring
  (`race_node_real.py:1254`).
- `odom_moving` - `abs(self.v_meas) > motion.min_speed_mps`, default 0.03 m/s,
  straight off `/odom` (`race_node_real.py:1256`).

They are combined as a **conjunction on the moving side**, in two places:

```
stuck_tick:   if not forced and pose_moved and odom_moving: return False
check_stall:  moving = (moved > motion.min_move_m) and odom_moving
```

So the car is treated as moving only when **both** signals agree, and as stopped
when **either** disagrees. 0-E had this as an `or`, which let AMCL jitter alone
satisfy it - the pose wandered past the threshold while the car sat still, the
detector never fired, and one run stayed wedged for 58 s.

**A spinning wheel on the real robot is therefore judged as stopped, which is the
wanted answer.** With the body pinned and the wheels turning, `odom_moving` is
true but the map pose has not moved, so `pose_moved` is false, the conjunction is
false, and both the stuck recovery and the standstill supervisor treat it as a
standstill. No change is needed, and the detector does not need to fall back to
pose movement alone.

I had this backwards in an earlier draft of the README, which claimed the
odometry term would report motion and suppress the detector. That would be true
of a disjunction; the code is a conjunction, and the conjunction is what makes
both failure modes - jittering pose with stopped wheels, and spinning wheels with
a stopped body - come out as stopped. The README is corrected.

One real gap, and it is narrow. `check_stall` falls back to odometry alone while
there is no pose history to measure against:

```
if moved is None:
    moving = odom_moving
```

During the first `motion.window_s` of a run, before the window fills, a spinning
wheel does read as motion. It cannot mask a standstill for longer than that
window, and `stuck_tick` has no such fallback - with `oldest is None` it returns
early rather than trusting odometry - so the reverse recovery is unaffected. It is
listed in section 6 to watch rather than changed, because changing it would mean
the supervisor reporting a standstill before it has any evidence of one.

## 4. random static results

All twenty rule-compliant generated worlds, `--mode q2 --laps 3`, stall timeout
60 s, run as one batch with nothing else on the machine (85 minutes).

| seed | laps | longest stop s | exit | loc err mean m | plan() max ms | reverses / cycles |
|---|---|---|---|---|---|---|
| 001 | 0 | 59.89 | stalled: no movement for 60 s | 2.216 | 610 | 7 / 2 |
| 002 | 2 | 59.93 | stalled: no movement for 60 s | 2.236 | 534 | 6 / 1 |
| 003 **PASS** | 3 | 0.10 | completed 3 laps | 0.051 | 181 | 0 / 0 |
| 004 **PASS** | 3 | 0.10 | completed 3 laps | 0.049 | 95 | 0 / 0 |
| 005 **PASS** | 3 | 0.10 | completed 3 laps | 0.051 | 111 | 0 / 0 |
| 006 | 0 | 59.92 | stalled: no movement for 60 s | 2.255 | 475 | 6 / 1 |
| 007 **PASS** | 3 | 0.10 | completed 3 laps | 0.051 | 368 | 1 / 0 |
| 008 | 1 | 59.92 | stalled: no movement for 60 s | 0.212 | 465 | 7 / 2 |
| 009 | 1 | 60.72 | stalled: no movement for 60 s | 3.322 | 522 | 8 / 2 |
| 010 | 1 | 59.91 | stalled: no movement for 60 s | 0.086 | 643 | 6 / 1 |
| 011 | 0 | 59.92 | stalled: no movement for 60 s | 0.355 | 572 | 7 / 2 |
| 012 | 0 | 60.02 | stalled: no movement for 60 s | 1.643 | 352 | 2 / 0 |
| 013 | 0 | 59.92 | stalled: no movement for 60 s | 0.146 | 544 | 6 / 1 |
| 014 | 0 | 59.92 | stalled: no movement for 60 s | 1.315 | 655 | 6 / 1 |
| 015 **PASS** | 3 | 0.10 | completed 3 laps | 0.048 | 76 | 0 / 0 |
| 016 | 0 | 59.93 | stalled: no movement for 60 s | 0.937 | 633 | 3 / 0 |
| 017 **PASS** | 3 | 0.12 | completed 3 laps | 0.057 | 181 | 0 / 0 |
| 018 | 1 | 59.92 | stalled: no movement for 60 s | 0.068 | 631 | 6 / 1 |
| 019 | 0 | 59.92 | stalled: no movement for 60 s | 0.110 | 648 | 6 / 1 |
| 020 | 0 | 59.92 | stalled: no movement for 60 s | 1.376 | 815 | 7 / 2 |

**6 of 20 pass. The acceptance target was 18, so this fails it, and by a wide
margin.**


| seed | stage0 tried/ok | stage1 tried/ok | stage2 tried/ok | fallback | closest body clearance per stage |
|---|---|---|---|---|---|
| 001 | 773 / 596 | 113 / 4 | 40 / 8 | 165 | stage1 0.2151 m, stage2 0.0007 m, stage3 0.0005 m |
| 002 | 570 / 483 | 63 / 0 | 19 / 2 | 85 | stage2 0.0927 m, stage3 0.0009 m |
| 003 | 172 / 171 | 1 / 0 | 0 / 0 | 1 | stage3 0.2205 m |
| 004 | 95 / 95 | 0 / 0 | 0 / 0 | 0 | - |
| 005 | 402 / 402 | 0 / 0 | 0 / 0 | 0 | - |
| 006 | 488 / 376 | 83 / 0 | 55 / 11 | 101 | stage2 0.0059 m, stage3 0.0004 m |
| 007 | 244 / 132 | 105 / 0 | 81 / 65 | 47 | stage2 0.0477 m, stage3 0.0075 m |
| 008 | 851 / 370 | 337 / 0 | 206 / 8 | 473 | stage2 0.0028 m, stage3 0.0005 m |
| 009 | 350 / 294 | 33 / 0 | 17 / 2 | 54 | stage2 0.0986 m, stage3 0.0014 m |
| 010 | 1337 / 442 | 787 / 2 | 378 / 123 | 770 | stage1 0.4097 m, stage2 0.0005 m, stage3 0.0001 m |
| 011 | 645 / 33 | 544 / 0 | 476 / 406 | 206 | stage2 0.0014 m, stage3 0.0002 m |
| 012 | 605 / 418 | 167 / 0 | 77 / 1 | 186 | stage2 0.0085 m, stage3 0.0006 m |
| 013 | 655 / 332 | 215 / 1 | 132 / 2 | 320 | stage1 0.1552 m, stage2 0.0041 m, stage3 0.0003 m |
| 014 | 384 / 273 | 74 / 0 | 28 / 1 | 110 | stage2 2.7023 m, stage3 0.0008 m |
| 015 | 99 / 99 | 0 / 0 | 0 / 0 | 0 | - |
| 016 | 393 / 79 | 282 / 1 | 146 / 3 | 310 | stage1 0.0084 m, stage2 1.2084 m, stage3 0.0002 m |
| 017 | 511 / 464 | 47 / 0 | 44 / 39 | 8 | stage2 0.0058 m, stage3 0.2332 m |
| 018 | 676 / 465 | 160 / 0 | 67 / 11 | 200 | stage2 0.0045 m, stage3 0.0006 m |
| 019 | 534 / 202 | 243 / 1 | 33 / 4 | 327 | stage1 0.0115 m, stage2 0.0172 m, stage3 0.0002 m |
| 020 | 492 / 49 | 218 / 0 | 37 / 9 | 434 | stage2 0.0087 m, stage3 0.0003 m |

totals across the batch: {'stage0': 5775, 'stage1': 9, 'stage2': 695, 'stage3': 3797, 'tried0': 10276, 'tried1': 3472, 'tried2': 1836}


The relaxation usage statistics requested in the acceptance criteria are the
columns above, and they say something sharper than a pass count. Two things:

**Wall-margin relaxation is all but useless: 3472 attempts across the batch
produced 9 successes.** The asymmetry it was built on is sound - a wall touch
keeps the lap, an obstacle touch voids it - but in practice when no nominal
offset exists, shaving the wall margin from 0.05 m to 0.02 m almost never creates
one. The 0.03 m it frees is simply too small to matter. Obstacle relaxation does
the real work, 695 successes from 1836 attempts.

**The stage-2 successes are not real.** Look at the closest body clearance column
on any failing world: stage 2 is credited with a success and the body then passes
within 0.0005 to 0.009 m of an obstacle, against the 0.06 m floor that stage is
supposed to guarantee. On `rand_seed011` stage 2 "succeeded" 406 times and the
car still completed no laps. The six worlds that pass are exactly the six where
relaxation barely engaged at all (stages 1 and 2 attempted 0-1 times): **the
worlds that needed the ladder are the worlds that failed.**

The cause is in `plan()`, in the rollout grading. When no candidate met the
stage's thresholds on the executed trajectory, the code took the best one anyway:

```
elif graded:
    checked = max(graded, key=...)
    checked['feasible'] = False
```

It flags the plan infeasible and then drives it. So a stage-2 plan was adopted on
the strength of its *planned* path clearance while its *executed* clearance was
near zero, which is how a car with a margin ladder still noses into a box. The
`plan_vs_rollout_gap` of 0.38 m mean and 0.68 m max is the same fact stated
another way.

This is the second cause named at the end of section 3a, now confirmed across
twenty worlds rather than one. Section 4a is the fix.

## 4a. rollout check inside the relaxation ladder

The change: a candidate from a relaxed stage is adopted only if its **executed
trajectory** clears that stage's thresholds, not its planned path. If nothing
passes at a stage, the ladder moves to the next one; if nothing passes at the
last stage, the car stops and hands over to recovery. The two defects removed:

- The rollout grading sat *after* the ladder and was applied once, at whatever
  stage happened to be current. It is now inside the loop and runs at each
  stage's own thresholds (`_rollout_pick`).
- When no candidate met the thresholds, `elif graded:` adopted the best one
  anyway with `feasible = False`. Nothing downstream read that flag, so the plan
  was driven. An infeasible plan now caps the segment speed at zero, which is the
  stop-and-recover path.

Re-run of `rand_seed001` and three worlds that failed the batch:

| world | laps before -> after | `plan_vs_rollout_gap` mean / max | closest actual clearance per stage, before | after |
|---|---|---|---|---|
| rand_seed001 | 0 -> 0 | -0.020 / 0.708 -> 0.114 / 0.580 | stage1 0.2151, stage2 **0.0007**, stage3 0.0005 | stage1 0.3592, stage2 **0.1164**, stage3 0.0004 |
| rand_seed008 | **1 -> 0** | -0.024 / 0.356 -> -0.027 / 0.356 | stage2 **0.0028**, stage3 0.0005 | stage3 0.0006 |
| rand_seed011 | 0 -> 0 | 0.045 / 0.160 -> 0.076 / 0.382 | stage2 **0.0014**, stage3 0.0002 | stage3 0.0002 |
| rand_seed020 | 0 -> 0 | -0.055 / 0.563 -> 0.138 / 0.752 | stage2 **0.0087**, stage3 0.0003 | stage3 0.0004 |

| world | stage1 tried/ok | stage2 tried/ok | rollout rejects, after | stops with no feasible plan |
|---|---|---|---|---|
| rand_seed001 | 113/4 -> 312/1 | 40/8 -> **47/1** | stage0 159, stage1 9, stage2 1 | 405 |
| rand_seed008 | 337/0 -> 265/0 | 206/8 -> **29/0** | stage0 112, stage1 15, stage2 1 | 366 |
| rand_seed011 | 544/0 -> 396/0 | 476/**406** -> **130/0** | stage0 102, stage1 2, stage2 45 | 604 |
| rand_seed020 | 218/0 -> 347/0 | 37/9 -> **85/0** | stage0 120, stage1 1, stage2 3 | 480 |

| world | loc err mean | longest standstill |
|---|---|---|
| rand_seed001 | 2.216 -> **0.075 m** | 59.9 -> 59.9 s |
| rand_seed008 | 0.212 -> 1.250 m | 59.9 -> 59.9 s |
| rand_seed011 | 0.355 -> **0.129 m** | 59.9 -> 59.9 s |
| rand_seed020 | 1.376 -> **0.084 m** | 59.9 -> **72.0 s** |

**The check does what it was asked to do, and it does not win laps.** Both halves
of that need stating.

It works: every bogus relaxed success is gone. `rand_seed011` credited stage 2
with 406 successes whose body passed within 0.0014 m of an obstacle; it now
records none. Where a relaxed stage still succeeds, the clearance is real -
`rand_seed001` stage 2 at 0.1164 m against its 0.06 m floor, stage 1 at 0.3592 m.
`plan_vs_rollout_gap` turns from negative to positive on three of four worlds,
meaning the adopted plan is now more conservative than the planned path rather
than less. Localization error falls sharply where it was bad (2.216 -> 0.075 m on
seed001, 1.376 -> 0.084 m on seed020), which is further confirmation of section
3a's finding that the error was downstream of getting wedged.

It does not help: laps are unchanged on three worlds and **`rand_seed008`
regressed from 1 lap to 0**, and seed020's longest standstill grew from 59.9 s to
72.0 s. The reason is visible in the last column - 366 to 604 stop events per
run. Once the relaxed stages are judged honestly, almost nothing passes them, so
the ladder's answer is "stop" rather than "squeeze through". The previous
behaviour completed slightly more of a lap by driving plans that grazed obstacles
at a fraction of a millimetre, which is not a trade worth having on a real car,
but it is the reason the lap counts do not improve.

**The honest conclusion is that margin relaxation cannot solve these worlds.** It
was the right hypothesis to test and the measurements do not support it: wall
relaxation succeeds 9 times in 3472 attempts, and obstacle relaxation, once held
to its own standard on the executed trajectory, succeeds 1 time in 291 across
these four worlds. The cars are not failing for want of a few centimetres of
margin. They are failing because they enter pockets they cannot drive out of, and
what the ladder adds there is a well-justified stop.

That is where this stops. The symptom has had its two permitted changes.

## 4b. obstacle detection distance

Range from the car when each track is first created, and when it is confirmed and
so becomes eligible for avoidance (`confirm_hits`, default 3). Instrumentation
added for this, so the aggregate covers the **four re-run worlds, not all
twenty** - 215 confirmations.

| world | first seen (n) | median / min first-seen | confirmed (n) | median / min confirm | median range lost |
|---|---|---|---|---|---|
| rand_seed001 | 120 | 1.69 / 0.23 m | 62 | 1.55 / 0.43 m | 0.08 m |
| rand_seed008 | 85 | 1.33 / 0.41 m | 42 | 1.51 / 0.27 m | 0.01 m |
| rand_seed011 | 126 | 1.76 / 0.07 m | 74 | 1.49 / 0.11 m | 0.06 m |
| rand_seed020 | 67 | 1.42 / 0.15 m | 37 | 1.31 / 0.29 m | 0.02 m |

Across the four: first seen median 1.61 m (10th percentile 0.54 m), confirmed
median 1.49 m (10th percentile 0.63 m), range lost between first sight and
confirmation median 0.04 m and worst 0.72 m. Only **14 of 215 confirmations, 7 %,
happen closer than 0.50 m.** At 0.3-0.5 m/s specifically, 12 samples, confirmation
distance median 1.37 m and minimum 0.60 m.

**This qualifies the detection-latency reading of `rand_seed002` in section 1.**
Confirmation costs 0.04 m of approach in the median case, not the metre that
"latency" implies, and the car normally confirms an obstacle a metre and a half
out. seed002's `nearest 0.22 m` was not the tracker being slow in general; it was
an obstacle that first entered the scan at close range, which is what happens
when the car is already off the line or reversing in a pocket. Detection timing
is not a cause worth fixing on this evidence - the 7 % tail of close
confirmations is a consequence of being somewhere it should not be.

## 5. Q1 and reproduction results

### Q1 regression - passes

Re-run after the rollout gate, since that change touches the ordinary path too.

| | 0-A | 0-E | 0-F mid | **0-F final** |
|---|---|---|---|---|
| lap times s | 44.32 / 43.42 / 43.42 | 43.92 / 43.62 / 43.52 | 44.02 / 43.62 / 43.61 | **44.02 / 43.62 / 43.52** |
| total s | 131.16 | 131.05 | 131.25 | **131.16** |
| vs 0-A | - | -0.08 % | +0.07 % | **0.00 %** |
| `plan()` max | - | - | - | **1.7 ms** |
| localization error mean | - | - | - | **0.055 m** |
| departures past 0.6 m | - | 0 | 0 | **0** |
| reverse manoeuvres | - | 0 | 0 | **0** |
| longest standstill | - | 0.10 s | 0.10 s | **0.11 s** |
| relaxation stages used | - | - | none | **none** |
| control timer max / tf age max | - | 0.138 / 0.056 s | 0.137 / 0.060 s | - |

The clean track has no obstacles, so the ladder and its rollout gate never
engage (`relax_stats` empty, `plan()` max 1.7 ms) - which is the point of running
it: **the obstacle work costs the clean lap nothing.** 131.16 s is 0-A's time to
the centisecond, with zero corridor departures.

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

Carried over from `REPORT_0E.md` section 5, with 0-F's additions.

1. **Can the real car pass a rule-minimum gap?** This is the question 0-F's
   geometry section exists to answer. At stage 0 the planner demands
   `0.22 + 0.20 + 0.05 = 0.47 m`, which fits inside the 0.50 m the rules
   guarantee with 0.03 m to spare - so **yes, but with no margin for
   localization error.** With the ladder it demands as little as
   `0.22 + 0.06 + 0.02 = 0.30 m`, which is comfortable. Measure the real car's
   width before trusting either number: every 0.01 m of extra width comes
   straight off that 0.03 m.
2. **The simulator body cannot pass a rule-minimum gap at stage 0** (0.31 + 0.25
   = 0.56 m against 0.50 m), so any simulator result on a minimum-width gap is
   testing the ladder, not the nominal margins. Two of the twenty generated
   worlds sit within 0.02 m of that boundary.
3. **Localization error is a consequence of getting wedged, not the cause of
   it.** An earlier draft of this section had it the other way round - planner
   load starving AMCL and collapsing localization - and section 3a disproves
   that. AMCL never exceeded 17 % of a core in any of the five variants, and the
   variant with the healthiest localization (0.036 m mean) still failed to
   complete a lap, while the variant with relaxation disabled had the worst error
   of all (11.85 m). The error grows *after* the car is stuck and reversing in a
   pocket, which is also when the body ends up against a wall. A long
   `/amcl_pose` interval is likewise not a starvation signal: AMCL only
   republishes when the filter updates, and the worst 25.6 s gap contained
   0.016 m of movement.

   For the robot this changes what to watch. There is no `loc_err` without ground
   truth, so watch the `/amcl_pose` covariance, and read a long `/amcl_pose` gap
   together with the measured speed - a long gap while the car is driving is a
   real problem, a long gap while it is stopped is arithmetic.
4. **`plan()` is bounded as a whole now, and the remaining cost is the rollout
   phase.** The per-segment budget was the defect behind the 457-636 ms figures
   quoted earlier; one deadline now spans the call and the relaxed stages draw on
   a separate `relax_budget_ms`. `plan()` max came down to 267-377 ms, which is
   still above `budget_ms` because the rollout checks sit outside the deadline.
   0-E's threading keeps the control loop at 0.137-0.148 s regardless, so this
   costs plan freshness rather than steering, but on the Orin it is the number to
   watch - `plan_age_max` is the one that matters, not `plan_ms_max`.
5. **Obstacle confirmation distance at 0.3-0.5 m/s.** In the simulator the car
   confirms an obstacle at 1.37 m median and 0.60 m worst in that speed band, and
   confirmation costs only 0.04 m of approach (section 4b). Measure the same thing
   on the robot before trusting it: drive at 0.3 and at 0.5 m/s past a known box
   and read `n_static` rising against the logged range. The real lidar has a
   different near-field, mounting height and noise floor, and `confirm_hits` 3 at
   a real scan rate is a different amount of time than it is at the simulator's
   6.4 Hz. If the real confirmation distance comes in under about 0.6 m, the car
   will be committing to avoid at a range where it cannot, and `confirm_hits` is
   the knob.
6. **A spinning wheel is judged as stopped, except in the first
   `motion.window_s`.** Section 3b has the detail. The conjunction handles the
   pinned-body case correctly, but `check_stall` falls back to odometry alone
   before the motion window has filled, so a wheel spinning from a standing start
   reads as motion for that window. Watch the first recovery of the first real
   run specifically.
7. **The reverse budget is 3.0 m of cumulative travel.** On a live circuit that
   is a lot of backwards motion. `modes.race.allow_reverse` is false, so the
   final uses forward recovery only - drive one lap in `race` mode before the
   final to see what that does when the car gets pinned.

## 7. skipped, and why

- **The AMCL sweep was abandoned, on evidence rather than for time.** Section 3a
  shows AMCL never exceeding 17 % of a core, the lighter candidate making
  localization 19x worse, and the long `/amcl_pose` interval being the arithmetic
  consequence of a stopped car. The candidates and measurement columns are in
  place if anyone wants the numbers, but there is no load problem to sweep for.
- **Dynamic patterns and slowdown 5 were not re-run.** The task put them last
  and the batch had priority.
- **The rollout phase is still outside the time budget.** The per-segment budget
  was restructured - one deadline now spans `plan()` and the relaxed stages have
  their own `relax_budget_ms` - but the rollout checks themselves are not
  budgeted, so `plan()` still reaches 267-772 ms against a 45 ms `budget_ms`.
  0-E's threading keeps the control loop intact regardless, so this costs plan
  freshness, not steering; `plan_age_max` is the number to watch.
- **The pocket-escape failure is not fixed.** Sections 4 and 4a establish that
  the remaining failures are cars entering geometry they cannot drive out of,
  with the planner correctly reporting no feasible plan. That needs its own
  isolation and it would have been a third change to a symptom capped at two.
- **No margin sweep.** The relaxation ladder replaces the fixed margin, so the
  0-C choice of 0.20 / 0.32 is now only the *starting* point of a ladder; sweeping
  it would be sweeping the wrong parameter.
