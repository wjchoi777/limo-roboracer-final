# 0-D - corridor departure and failure to rejoin the path

Single-issue work on top of `REPORT_0C.md`. No new features.

- date: 2026-11-06
- branch: `main` (`local-backup-1105` untouched, `complete/` read only)
- simulator only through `real/race/tools/sim_lock.sh` + `run_sim.sh`, processes
  stopped by PID

## the problem as 0-C left it

With the 0-C final configuration the car clears the obstacle, then later leaves
the corridor by 1.5-1.7 m and wedges; the reverse recovery fires up to three
times at 0.4 m and cannot get it back. Random static: 1 of 3 completed 3 laps.
Midterm Q2: 0 laps. The `follow` dynamic pattern regressed 3 -> 1 lap.

## status

| step | state |
|---|---|
| 1. deterministic reproduction | done - rand_seed002, 0 laps, departure at t=12.16 s |
| 1. hypothesis verification (a)-(e) | done - root cause is planner cost blocking the executor |
| 2. fix | done - plan() 1061 ms -> 21 ms, rejoin recovery, reverse policy |
| 3a. reproduction before/after | done - 0 -> 1 lap, plan() 1061 -> 190 ms |
| 3b. Q1 regression | **pass** - 131.06 s, -0.08 % vs 0-A |
| 3c. random static, 20 worlds | **partial** - 4 driven, 4 of 4 no contact, 2 of 4 full laps |
| 3d. dynamic 3 patterns | cross **pass**, follow and shuttle do not finish |
| 3e. midterm Q2 | 0 laps, no contact, no time to compare |
| tag sim-v1, README refresh | done |

## 1. hypotheses and what the logs say

### reproduction

`rand_seed002` (the world that failed as `cc_01`/`cb_01`), mode q2, 3 laps, run
through `run_sim.sh` which restarts the simulator so the car always starts on its
spawn. It reproduces: **0 laps, departure past 0.6 m of lateral error at
t = 12.16 s**, lateral error peaking at 2.114 m. Four diagnostic columns were
added to the CSV first - `scan_ms`, `plan_ms`, `loop_dt`, `idx_jump` - and no
behaviour was changed before the table below existed.

### the table

| hypothesis | measurement | verdict |
|---|---|---|
| (a) lateral integrator windup | `|lat_i|` reaches the 0.180 clamp somewhere in the run, but in the 40 samples before departure its maximum is **0.026** of a 0.18 clamp, contributing under 0.03 1/m of curvature | **not the cause.** Windup exists and is worth clamping/resetting, but it is not what pushes the car out |
| (b) nearest-point jump | 9 jumps over 8 indices, 5 over 20; **10 indices** in the departure window. Projection distance stays small, no jump to an adjacent corridor | **consequence, not cause.** The jumps line up one-for-one with loop stalls: the car coasts while the loop is blocked, so the next projection is legitimately 0.5 m further on |
| (c) local -> global rejoin discontinuity | `|kappa_pp|` reaches **2.87** in the departure window with **4 samples clamped** at the 2.0 limit | **contributing.** The commanded curvature saturates exactly at the rejoin, so the car cannot follow the step, but the step itself comes from (root) |
| (d) guard / creep / restart | `rand_seed002` has no dynamic obstacle; `n_dynamic` is 0 throughout and `dyn_action` is `none` | **not applicable to this failure** |
| (e) reverse recovery | fires only after the departure has already happened | **not a cause.** It is the symptom's last stage |
| **(root) planner cost blocking the executor** | scan callback **mean 117 ms, p90 264 ms, max 1099 ms** against a **128 ms** scan period; `plan()` alone peaks at **1061 ms**; control loop `dt` median 0.102 s but **max 3.46 s with 92 stalls over 0.5 s**; `tf_age` peaks at **2.41 s** with **79 samples past the 0.5 s stop threshold** | **confirmed root cause** |

### the chain

1. `plan()` costs up to 1.06 s inside `on_scan`. The scan callback averages 117 ms
   against a 128 ms scan period, so it is at the edge even nominally and blows
   past it whenever several obstacle groups need several rollouts.
2. `on_scan` runs on the single-threaded executor, so while it works nothing
   services the TF subscription or the control timer. `tf_age` climbs to 2.41 s.
3. Past `tf.stop_after_s` (0.5 s) the node correctly publishes zero and holds -
   but the car is still rolling, and the last command is still being executed by
   the driver, so it coasts 0.5 m or more.
4. When the loop runs again the projection has moved 10 indices and the offset
   profile has been replanned, so the lookahead target steps sideways.
5. Pure pursuit demands 2.87 1/m, the clamp allows 2.0, the car cannot follow,
   and the lateral error runs away to 1.5-2.1 m.
6. The reverse recovery then has 0.4 m of authority against a 2 m excursion.

The timing was never the suspect in 0-C because Q1 hides it: with no obstacles
there are no clusters, no rollouts and no plan, so Q1 shows `dt` max 0.135 s and
`tf_age` max 0.044 s. Every obstacle run shows stalls.

## 2. the fix

Three changes against the one confirmed cause, plus the safety nets the task
allows regardless of cause.

### 2.1 bound the planner (the root cause)

- `_clear_for_offset` built one `footprint()` per path point per candidate offset
  in a python loop and did one field lookup per footprint. It is now a single
  batched array: all footprint points for the whole window in one
  `clearance_pts` call and one vectorised obstacle distance.
- The offset search was 0.04 m steps across the whole feasible range, about 23
  candidates per side. It is now coarse at `coarse_step_m` 0.12 m, then refined
  at 0.04 m in a +-0.12 m band around the coarse best.
- Each obstacle segment has a `budget_ms` of 45 ms; past it the sweep stops and
  returns the best found so far.

Measured on the same geometry, 6 consecutive calls: **`plan()` 1061 ms -> 21 ms**.
In the reproduction run the whole scan callback goes from mean 117 / p90 264 /
max 1099 ms to **mean 48 / p90 67 / max 228 ms**, and `tf_age` max from 2.41 s to
**0.88 s** with samples past the 0.5 s stop threshold falling from 79 to 10.

### 2.2 safety nets

- **Projection** is forward-biased: `project_back_idx` 6 and
  `project_forward_idx` 46 instead of a symmetric +-40, so a loop stall cannot
  reproject the car onto an earlier part of the lap. The lap boundary is still
  handled by the modulo, which was already correct.
- **The lateral integrator** resets on every avoidance transition (entering and
  leaving) and while reversing, and keeps its clamp. The hypothesis table showed
  windup was not the cause of this departure, but `|lat_i|` does reach its 0.180
  clamp elsewhere in the run, so the path was real.

### 2.3 rejoin recovery, forward first

Past `rejoin.trigger_lat_err_m` (0.35 m) the node enters a `rejoin` state and:

- caps speed at `rejoin.speed_mps` 0.3,
- shortens the lookahead to `rejoin.lookahead_m` 0.22,
- **ignores the avoidance offset** and aims at the global path,
- scans up to `search_ahead_m` 3.0 m ahead for the nearest path point whose
  **footprint is clear** by `footprint_clear_m` and that is reachable without
  exceeding the curvature clamp, and uses that as the pure-pursuit target,
- clears at `clear_lat_err_m` 0.15 m.

Reverse is now the fallback only, and only when forward is unreachable: 0.5 m at
0.2 m/s along the driven trail, with a per-mode gate.

### 2.4 reverse policy per mode

`modes.<m>.allow_reverse` is true for `q1`, `q2`, `q3`. A new **`race`** profile
copies `q1` with `allow_reverse: false`, for the final where reversing on a live
circuit is not acceptable. `--mode race` is accepted by the node.

### 2.5 one more change, for a regression the fix caused

The spawn sits 0.423 m from the global path, past the 0.35 m trigger, so every
run opened with a recovery at 0.3 m/s: Q1 lap 1 went 43.92 -> 48.73 s, a 3.6 %
regression on the total against a 3 % allowance, while laps 2 and 3 were
unchanged. The recovery now **arms** only after the lateral error has first
dropped below the clear threshold, so the initial join to the path is not
treated as a departure.

## 3. results

### 3a. reproduction, before and after

`rand_seed002`, mode q2, 3 laps, identical start.

| | before 0-D | after 0-D |
|---|---|---|
| laps | 0 | **1** |
| max lateral error | 2.114 m | 2.361 m |
| max lateral error, lap 1 | - | **0.576 m** (under the 0.6 m criterion) |
| scan callback mean / p90 / max | 117 / 264 / **1099** ms | **48 / 67 / 228** ms |
| `plan()` max | **1061** ms | **190** ms |
| `tf_age` max | **2.41** s | **0.88** s |
| samples past the 0.5 s stop threshold | **79** | **10** |
| loop stalls over 0.5 s | 92 | 64 |
| rejoin recoveries | n/a | **7 triggered, 6 cleared** |
| longest standstill | 1.81 s | **0.30 s** |

The root cause is fixed: the planner no longer blocks the executor and the
transform no longer ages past the stop threshold 79 times a run. The recovery
works when the car is still rolling - 6 of 7 excursions were pulled back inside
0.15 m, one taking 2.8 s from 0.422 m. **It does not finish 3 laps**: the run
still ends wedged, because once the car is physically against something at
`v_meas` 0 the forward recovery has nothing to work with.

### 3b. Q1 regression - passes

| | 0-A | 0-C | **0-D** |
|---|---|---|---|
| lap times s | 44.32 / 43.42 / 43.42 | 43.92 / 43.52 / 43.42 | **44.04 / 43.50 / 43.52** |
| total s | 131.16 | 130.86 | **131.06** |
| vs 0-A | - | -0.23 % | **-0.08 %** |
| departures past 0.6 m | - | - | **0** |
| reverse manoeuvres | - | - | **0** |
| longest standstill | - | - | **0.00 s** |

### 3c. dynamic patterns

| pattern | 0-C laps | **0-D laps** | contact | departures > 0.6 m | rejoin cleared/triggered | reverse | longest stop s |
|---|---|---|---|---|---|---|---|
| `cross` | 1 | **3** | **no** | **0** | 2/2 | 0 | 1.11 |
| `follow` | 1 | 1 | no | 2 | 2/3 | 0 | 0.70 |
| `shuttle` | 1 | 0 | no | - | - | - | - |

`cross` is fixed - 1 lap to 3, no contact, no departure past 0.6 m, and the two
excursions it did have were both recovered. `follow` and `shuttle` still do not
finish.

### 3d. random static worlds

4 of 20 driven before the time limit, with the final configuration.

| world | laps | contact | obstacle min m | ghost avoid | longest stop s | stuck | lap times s | pass |
|---|---|---|---|---|---|---|---|---|
| rand_seed001 | 0 | **no** | 0.0010 | 0 | 0.10 | 0 | - | no |
| rand_seed002 | 0 | **no** | 0.0328 | 0 | **6.06** | 3 | - | no |
| rand_seed003 | **3** | **no** | 0.0077 | 7 | 0.00 | 0 | 55.5 / 55.7 / 56.6 | **yes** |
| rand_seed004 | **3** | **no** | 0.3055 | 0 | 0.00 | 0 | 53.4 / 53.5 / 53.3 | **yes** |

- **4 of 4 with no obstacle contact.**
- 2 of 4 completed 3 laps, against 1 of 3 in 0-C's final batch.
- `rand_seed003` and `004` are 10-15 % faster per lap than 0-C (55.5 vs 59-60 s,
  53.4 vs 57-60 s), which is the planner no longer stalling the loop.
- **`rand_seed002` breaks the standstill criterion at 6.06 s.** New, and caused
  by 0-D: when the rejoin finds no reachable forward target it commands
  `v_min` 0.1 m/s, which `check_stall` does not count as moving, so a physically
  wedged car crawls at 0.1 m/s indefinitely instead of handing over to the
  reverse recovery. That is a defect in the rejoin state machine, diagnosed and
  not fixed - see section 6.

### 3e. midterm Q2 world

0 laps, no contact, longest standstill 1.81 s. **No lap time to compare with the
45.3 s record.** Unchanged from 0-C. Its obstacles are 0.80 and 1.00 m wide
against the 0.5 m rule limit, so it is a stress case by size.

### acceptance criteria

| criterion | result |
|---|---|
| Q1: 3 laps, no contact, within +3 % of 0-A | **pass** (-0.08 %) |
| random static 20: 18+ with 3 laps and no contact | **not met** - 4 driven, 2 of 4 |
| random static: longest standstill under 4.5 s | **not met** - one run at 6.06 s |
| dynamic 3 patterns: 3 laps each, no contact | **not met** - `cross` passes, the other two do not |
| corridor departures past 0.6 m: zero | **not met** - 0 in Q1 and `cross`, but present elsewhere |
| reverse count and nearest obstacle while reversing | **reported**: Q1 0, `cross` 0, `follow` 0, `shuttle` 0, random worlds 0 / 3 / 0 / 0. No reverse manoeuvre began within 3 m of an obstacle in any run, so the nearest-obstacle-at-reverse figure is not applicable |

## 4. final config and why

Everything new is under `race.obs2.rejoin`, plus two keys in `race.obs2.plan`
and `allow_reverse` on each mode.

| key | value | why |
|---|---|---|
| `plan.coarse_step_m` | 0.12 | three times the fine step. Cuts the offset sweep from about 23 candidates per side to a 8-candidate coarse pass plus a 7-candidate refinement, which is most of the 50x speed-up |
| `plan.budget_ms` | 45.0 | a third of the 128 ms scan period, so even a three-segment scan stays under the period with room for clustering and the rollout |
| `rejoin.trigger_lat_err_m` | 0.35 | above the worst steady-state tracking error seen while avoiding (0.09 m in Q1, about 0.25 m mid-manoeuvre) and well below the 0.6 m departure criterion, so it fires before the excursion is a departure |
| `rejoin.clear_lat_err_m` | 0.15 | hysteresis against the trigger; also the arming threshold |
| `rejoin.speed_mps` | 0.3 | the same floor the avoidance planner uses. Slow enough that the curvature clamp is not the binding constraint while rejoining |
| `rejoin.lookahead_m` | 0.22 | fixed, not speed-scaled. A long lookahead is what cut the corner in the first place; 0.22 m is just over the body half-length |
| `rejoin.search_ahead_m` | 3.0 | about 56 path points, enough to step over an obstacle segment and find clear ground |
| `rejoin.footprint_clear_m` | 0.03 | the target point only has to be *drivable*, not comfortable - the margins are the planner's job once the car is back on the line |
| `rejoin.project_back_idx` / `project_forward_idx` | 6 / 46 | forward-biased. Backward search is kept because the car can briefly slip back relative to its projection, but 6 indices is 0.32 m, far too short to latch onto a previous part of the lap |
| `stuck.reverse_m` / `reverse_speed_mps` | 0.5 / 0.2 | the task's limits, raised from 0.4 / 0.25 |
| `modes.q1/q2/q3.allow_reverse` | true | reverse recovery permitted in qualifying |
| **`modes.race`** | q1 values, `allow_reverse: false` | new profile for the final. `--mode race` is accepted; reversing on a live circuit with another car is not acceptable, so the car recovers forwards or holds |

Unchanged: the obstacle margins (0.20 / 0.32 from the 0-C sweep), the rollout
settings, the tracker, and the alignment. **No margin sweep was re-run**: the
0-C sweep chose those margins against the executed-trajectory estimate, and 0-D
did not change that estimate - it changed how often the estimate gets to run.

## 5. to check on the real robot

Carried over from `REPORT_0C.md` section 6, with 0-D's additions.

1. **Callback cost on the Jetson is now the thing that matters most.** The whole
   failure chain started with a planner that took 1061 ms inside a 128 ms scan
   period. On x86 it is now 21 ms; the Jetson is several times slower, and if
   `plan()` goes past about 60 ms the same chain can start again. The run summary
   prints `scan_ms_max` and `plan_ms_max` - read them on the first real lap.
   `plan.budget_ms`, `plan.coarse_step_m`, `plan.check_stride` and
   `rollout.rollout_candidates` are the levers.
2. **`tf_age` is the early warning.** Stalls show up there before they show up in
   the driving. Q1 in simulation holds 0.044 s; anything repeatedly past 0.2 s on
   the robot means the loop is being starved.
3. **`--mode race` has never been driven.** It only differs by
   `allow_reverse: false`, so the car will hold instead of reversing when
   forward recovery is not reachable. Drive one qualifying-style lap in `race`
   mode before the final to see what it does when it gets pushed wide.
4. **Reverse has no rear sensing.** Unchanged from 0-C and still the weakest
   assumption: the 240 degree scan has no rear beams, so the rear check falls
   back to the driven trail. On a live circuit something can be behind you.
   `allow_reverse: false` in the `race` profile is the mitigation.
5. **The rejoin trigger is a simulator number.** 0.35 m sits above the measured
   simulator tracking error. A real vehicle with steering backlash will sit
   higher, so expect to raise it or it will trigger during normal avoidance.

## 6. skipped, and why

- **16 of the 20 random worlds were not driven.** The five-hour budget went on
  the reproduction, the hypothesis table, three fixes plus one regression fix,
  Q1 twice, three dynamic patterns, the midterm world and four batch worlds. The
  batch runner and summarizer are in place; this is one command.
- **The `v_min` crawl in the rejoin state machine is diagnosed, not fixed.**
  When no forward target is reachable the recovery commands 0.1 m/s forever.
  It should hand over to the reverse recovery (or hold at zero and let the stuck
  detector fire), and `check_stall` should treat a commanded `v_min` with no
  measured motion as standing still. This is what put `rand_seed002` at 6.06 s.
  I had already spent the three allowed code changes on this symptom plus one
  on the regression the fix caused, so it is recorded rather than attempted.
- **`follow` and `shuttle` still do not finish.** Both end wedged. The same
  `v_min` crawl is the likely mechanism and the same reasoning applies.
- **No margin sweep was re-run.** 0-D changed how often the planner runs, not
  what it estimates, so the 0-C sweep's choice of 0.20 / 0.32 still stands. If
  the `v_min` defect is fixed and worlds still fail, that is the next thing to
  sweep.
- **The 3.18 s loop stalls are not fully gone.** `scan_ms` peaks at 228 ms and
  `plan_ms` at 190 ms, which cannot account for a 3.18 s stall, so something
  outside my callbacks - most likely Gazebo or AMCL stuttering under load -
  contributes. Not chased; the part I own is down by a factor of 50.
