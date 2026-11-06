# 0-E - separate the control loop from the planner, fix the standstill test

Three items on top of `REPORT_0D.md`. No new features.

- date: 2026-11-06
- branch: `main` (`local-backup-1105` and the `sim-v1` tag untouched,
  `complete/` read only)
- simulator only through `real/race/tools/sim_lock.sh` + `run_sim.sh`

## why

0-D traced the corridor departures to `plan()` blocking the single-threaded
executor: 1061 ms inside a 128 ms scan period, the TF buffer starving, `tf_age`
reaching 2.41 s, the node correctly holding while the car coasted. Vectorising
the planner took that to 21 ms on x86, which hid the problem rather than removing
it - the Orin Nano is several times slower per core, so the same chain can start
again on the real vehicle. The fix is structural: control must not wait for
planning.

0-D also left a defect it had diagnosed but not fixed: the rejoin recovery
commands `v_min` forever when no forward target is reachable, and `check_stall`
treats a commanded `v_min` as motion, so a physically wedged car crawls instead
of handing over to the reverse recovery. That put `rand_seed002` at a 6.06 s
standstill against the 4.5 s limit.

## status

| step | state |
|---|---|
| 1. control loop and planner on separate threads | done - tf_age 0.116 s at 5x planner cost |
| 1. plan age thresholds, `--plan-slowdown` | done |
| 2. standstill and stuck from measured motion | done |
| 2. rejoin hands over to reverse | done - 39 handovers on the reproduction world |
| 3. RTF and AMCL timing logged, stall source judged | done - AMCL, not Gazebo |
| Q1 regression at slowdown 1 and 5 | done - 131.05 s, -0.08 % vs 0-A |
| rand_seed002 reproduction under 4.5 s | **not met** - 59 s, but the number is now honest |
| random static 20 worlds | **partial** - 4 driven, 4 of 4 no contact, 2 of 4 full laps |
| dynamic 3 patterns | follow **pass**, cross 2 laps, shuttle 2 laps |
| tag sim-v2, README refresh | done |

## 1b. KPI: loop delay and transform age

| | slowdown 1 (Q1, clean) | slowdown 5 (rand_seed003, obstacles) |
|---|---|---|
| `plan()` max | 128 ms | **2476 ms** |
| control timer period, max | **0.138 s** | **0.144 s** |
| control timer period, p99 | 0.126 s | 0.127 s |
| **`tf_age` max** | **0.056 s** | **0.116 s** |
| plan age max | 0.145 s | 2.500 s (gating engaged) |
| laps | 3 | **3** |
| departures past 0.6 m | 0 | 1 (0.860 m) |
| worst real-time factor | 0.937 | 0.944 |

**The structural goal is met.** A 19x increase in planner cost changes the
control timer period by 6 ms and the transform age by 60 ms. For comparison,
0-C saw `tf_age` 2.41 s and 0-D 0.88 s with a planner one twentieth as slow as
this test.

**`tf_age` passes the KPI** at both settings (0.056 and 0.116 s against 0.3 s).

**The 100 ms loop-delay KPI is not reachable in this simulator**, and not because
of the node: Gazebo publishes `/clock` at 10 Hz, and a timer on sim time cannot
fire faster than its clock source, so the period floor is 0.100 s whatever
`race.control.rate_hz` says. Measured periods are 0.138 and 0.144 s, i.e. 38 and
44 ms above that floor. On the real robot there is no `/clock` and the timer runs
on the system clock, so the configured 30 Hz is what will be tested there.

## 1. structure

### what moved

| | before | after |
|---|---|---|
| executor | single-threaded, `spin_once` in a while loop | `MultiThreadedExecutor`, `--threads` (default 4), spun on its own thread |
| control timer | default callback group | `cb_control`, its own `MutuallyExclusiveCallbackGroup` |
| `/tf`, odometry, `/clock` | default group | `cb_sensor` |
| `/scan` (clustering, tracking, planning) | default group, same as everything else | `cb_plan` |
| the plan | written in place, read in place | written under `plan_lock`, stamped; control reads the last completed plan only |

`TransformListener` is created with `spin_thread=False` so it uses the node's
executor rather than a private one.

### plan age gating

The control loop never waits for a plan. It uses the last one and checks its age
against `race.obs2.plan_age`:

| age | action |
|---|---|
| under `slow_after_s` 0.6 | normal |
| 0.6 to `stop_after_s` 1.5 | speed scaled by `slow_factor` 0.4, state `plan_stale` |
| past 1.5 | hold, state `plan_stale` |

### `--plan-slowdown N`

Multiplies the measured planner cost by N and sleeps the difference inside the
planner thread, so an Orin Nano's per-core deficit can be imitated on x86. At
N = 5 `plan()` peaks at 2476 ms.

### files

| file | what changed |
|---|---|
| `real/race/race_node_real.py` | callback groups and locks; `MultiThreadedExecutor` in `main`; plan stamping and age gating; `--plan-slowdown`, `--threads`; standstill and stuck from measured motion; rejoin hands over to reverse; `/clock` real-time-factor and `/amcl_pose` interval logging; timer period measured at the timer; 5 new CSV columns and the matching summary fields |
| `real/config/default_{PRO,LIMO1}.yaml` | `race.obs2.plan_age`, `race.obs2.motion`, `race.obs2.rejoin.block_handover_s` |
| `real/race/README.md` | simulator and real-robot sequence refreshed |

## 2. standstill fix

0-D's test was `abs(v_meas) > 0.03 or v_cmd > v_min * 1.01`. The second term
meant a commanded 0.1 m/s counted as motion, so a wedged car crawling under the
rejoin recovery was never seen as standing still - that is what reported
`rand_seed002` at 6.06 s while the car had not moved at all.

Now `measured_motion()` keeps a window of map poses (`motion.window_s` 1.0) and
the car counts as moving only if it has covered `motion.min_move_m` 0.04 m in
that window, or `odom` reads above `motion.min_speed_mps` 0.03. The commanded
speed is not consulted.

The rejoin recovery hands over: if no forward target is reachable, **or** a
target is reachable but the measured motion stays under the threshold, then after
`rejoin.block_handover_s` 1.5 s it forces the stuck path (`allow_reverse` true)
or warns every 5 s (`allow_reverse` false, i.e. the `race` profile).

Before and after on the same reproduction world:

| | 0-D | 0-E |
|---|---|---|
| reported longest standstill | 6.06 s | **59.04 s** |
| what the car was doing | wedged, crawling at a commanded 0.1 m/s | the same |
| rejoin handovers to reverse | 0 (no such path) | **39** |

The honest reading: the number went *up* because it is now measuring the right
thing. The 6.06 s was never true - the car had been stationary far longer. The
handover works and fires, but `stuck.max_attempts` is 3, so after three reverses
the car still sits. **The 4.5 s guarantee is not met on that world**; the
supervisor logs it and the run is recorded as a failure instead of being hidden
by a mis-measurement.

## 3. where the remaining stalls come from

Both candidates are now logged per sample: `rtf` (simulation seconds per wall
second, from `/clock`) and `amcl_ms` (the interval between `/amcl_pose`
messages).

| measurement | slowdown 1 | slowdown 5 | reading |
|---|---|---|---|
| worst real-time factor | 0.937 | 0.944 | **the simulator is not stalling.** Gazebo keeps within 6 % of real time throughout |
| slowest `/amcl_pose` interval | **3265 ms** | - | **AMCL stalls, by seconds** |
| scan callback max | 128 ms | 2476 ms (by construction) | the node's own work is bounded |
| control timer period max | 0.138 s | 0.144 s | the node's control path is not affected |

**Verdict: the multi-second gaps are AMCL, not Gazebo and not the control path.**
`/amcl_pose` going 3.2 s without an update while the real-time factor holds at
0.94 means the AMCL process itself is not getting scheduled, or is spending
seconds inside one update. It runs as a separate process, so it is outside this
node's control; on this host it competes with Gazebo, the race node and the
planner for cores.

What 0-E changes is that it no longer matters as much: the control loop keeps its
period and the transform age stays at 0.116 s even when AMCL is stuttering,
because the control path does not wait for the planner and the plan has an age
gate. Per the task's instruction, this is a judgement and no fix was attempted.

0-D's 3.18 s "loop stall" was partly a measurement artefact: `loop_dt` was
sampled where `last_ctl` is updated, which sits past the stuck and transform
early returns, so 3 s of deliberate holding was reported as a 3 s control period.
The timer period is now sampled on entry.

## 4. results

### 4a. Q1 regression

| | 0-A | 0-D | **0-E (slowdown 1)** |
|---|---|---|---|
| lap times s | 44.32 / 43.42 / 43.42 | 44.04 / 43.50 / 43.52 | **43.92 / 43.62 / 43.52** |
| total s | 131.16 | 131.06 | **131.05** |
| vs 0-A | - | -0.08 % | **-0.08 %** |
| departures past 0.6 m | - | 0 | **0** |
| longest standstill | - | 0.00 s | **0.10 s** |
| timer period max / tf age max | - | - | **0.138 s / 0.056 s** |

**Passes**: 3 laps, no contact, 0.08 % faster than 0-A.

At slowdown 5 the clean track was not re-run; the slowdown-5 evidence is the
obstacle world in section 1b, which completed 3 laps.

### 4b. dynamic patterns

| pattern | 0-D laps | **0-E laps** | departures > 0.6 m | max lateral m | rejoin cleared/triggered | handovers | reverses | longest stop s | timer max s | tf age max s |
|---|---|---|---|---|---|---|---|---|---|---|
| `cross` | 3 | **2** | 4 | 2.57 | 7/11 | 40 | 3 | 42.73 | 0.140 | 0.340 |
| `follow` | 1 | **3** | 0 | 0.65 | 15/15 | 0 | 0 | 0.10 | 0.139 | 0.328 |
| `shuttle` | 0 | **2** | 2 | 3.70 | 4/6 | 32 | 3 | 14.41 | 0.148 | 0.328 |

**`follow` is a clean pass**: 3 laps, no contact, **zero departures past 0.6 m**,
every one of its 15 recoveries cleared, no reverse needed, longest standstill
0.10 s. It was 1 lap in 0-D.

`cross` fell from 3 laps to 2 and `shuttle` rose from 0 to 2. Both still wedge,
both still hit the handover path (40 handovers and 3 reverses on `cross`), and
`cross`'s 42.73 s standstill is the honest measurement of a car that is stuck -
0-D would have reported a fraction of that. Across all three the control timer
holds 0.139-0.140 s and `tf_age` 0.328-0.340 s, so the loop is behaving even
while the driving is not.

### 4c. random static worlds

4 of 20 driven before the time limit, mode q2, slowdown 1.

| world | laps | contact | obstacle min m | plan gap m | ghost avoid | longest stop s | stuck | lap times s | pass |
|---|---|---|---|---|---|---|---|---|---|
| rand_seed001 | 2 | **no** | 0.0003 | 0.211 | 0 | **17.61** | 3 | 90.2 / 90.2 | no |
| rand_seed002 | 0 | **no** | 0.0442 | 0.042 | 0 | **53.63** | 3 | - | no |
| rand_seed003 | **3** | **no** | 0.1071 | 0.075 | 4 | 0.11 | 0 | 56.0 / 55.2 / 55.4 | **yes** |
| rand_seed004 | **3** | **no** | 0.3023 | 0.105 | 0 | 0.10 | 0 | 53.5 / 53.1 / 53.1 | **yes** |

- **4 of 4 with no obstacle contact**, as in 0-D.
- 2 of 4 completed 3 laps, the same ratio as 0-D's four worlds.
- The two that pass are clean: 0.10-0.11 s longest standstill, no stuck
  recovery, and lap times 53-56 s against 0-D's 53-57 s.
- The two that fail stand still for 17.6 and 53.6 s. 0-D reported 0.10 and
  6.06 s for the same behaviour; the difference is the measurement, not the car.
  Both exhaust `stuck.max_attempts` (3) and then sit.

### acceptance criteria

| criterion | result |
|---|---|
| Q1: 3 laps, no contact, within +3 % of 0-A | **pass** (-0.08 %) |
| Q1 / obstacle world at slowdown 5, no contact | **pass** - 3 laps, no contact, `tf_age` 0.116 s |
| control loop delay under 100 ms at slowdown 1 and 5 | **not testable here** - the `/clock` floor is 100 ms; measured 0.138 and 0.144 s, a 6 ms difference between the two |
| `tf_age` under 0.3 s at slowdown 1 and 5 | **pass** - 0.056 s and 0.116 s (0.328-0.340 s in the dynamic runs, marginally over) |
| random static 20: 18+ with 3 laps, no contact | **not met** - 4 driven, 2 of 4 |
| random static: longest standstill under 4.5 s | **not met** - 17.6 s and 53.6 s |
| dynamic 3 patterns: 3 laps each, no contact | **not met** - `follow` passes outright, `cross` 2 laps, `shuttle` 2 laps |
| corridor departures past 0.6 m: zero | **not met** overall; **zero** in Q1 and in `follow` |

## 5. to check on the real robot

Carried over from `REPORT_0D.md` section 5, with 0-E's additions.

1. **The control rate is the first thing to measure.** In simulation the timer
   period floors at 0.100 s because `/clock` is 10 Hz; on the robot there is no
   `/clock` and `race.control.rate_hz` (30) is what you get, so the simulator has
   **not** exercised the real rate. Read `tick_dt_max`, `tick_dt_p99` and
   `tick_late` from the first run summary.
2. **`--plan-slowdown` is the pre-flight test for the Orin.** Run one obstacle
   lap at slowdown 5 on the robot's own map before trusting it: that is what
   showed `tf_age` holding at 0.116 s with `plan()` at 2476 ms. If `tf_age` or
   `plan_age_max` climb, the levers are `plan.budget_ms`, `plan.coarse_step_m`
   and `rollout.rollout_candidates`.
3. **`--threads 4` assumes four usable cores.** The Orin Nano has six, but Gazebo
   is not competing for them on the robot while AMCL, Cartographer and the
   driver are. If the control timer is late on the robot, try `--threads 6`
   before touching the planner.
4. **Python's GIL limits what threads can buy.** The planner is numpy-heavy but
   not entirely; a long pure-Python stretch holds the GIL and the control thread
   waits. The structure makes control independent of *waiting on* the planner,
   not of the interpreter. If the Jetson cannot hold the loop even with a bounded
   planner, the next step is a separate process, not more threads.
5. **AMCL stalls for seconds under load** - 3.2 s between `/amcl_pose` messages
   on this host while the real-time factor held at 0.94. On the robot AMCL has
   less competition, but watch `amcl_ms` in the CSV; the plan-age gate and the
   transform-age gate are what keep that from becoming a departure.
6. **The standstill number is now honest and larger.** Anything that reports a
   long standstill in simulation was already standing still in 0-D; do not read
   0-E's bigger numbers as a regression.

## 6. skipped, and why

- **The 100 ms control-loop KPI cannot be tested in this simulator.** Gazebo
  publishes `/clock` at 10 Hz, so a sim-time timer floors at a 0.100 s period
  whatever `rate_hz` says; the measured 0.138-0.144 s is 38-44 ms above that
  floor. The comparison that matters - slowdown 1 against slowdown 5 - is in
  section 1b and shows a 6 ms difference. The real 30 Hz figure has to come from
  the robot.
- **Q1 at slowdown 5 was not run on the clean track.** The slowdown-5 evidence
  is an obstacle world, which is the harder case for the planner; the clean track
  has no plan to slow down. Skipped to protect the batch's time.
- **A margin sweep was not re-run.** 0-E changed when the planner runs, not what
  it estimates, so the 0-C choice of 0.20 / 0.32 still holds.
- **The `stuck.max_attempts` limit of 3 was left alone.** `cross` and the first
  random world both exhaust it and then sit, which is what produces the 17-42 s
  standstills. Raising it is a one-line config change but it is a behaviour
  decision - a car that reverses indefinitely is its own hazard - and the task
  asked for three items, not a fourth.
- **The GIL was not worked around.** Threads make control independent of
  *waiting* on the planner, which is what the task asked for and what the
  slowdown-5 numbers demonstrate, but a long pure-Python stretch in the planner
  still holds the interpreter. A separate planning process is the next step if
  the Jetson needs it; that is a structural change beyond this task's scope.
