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
| 3a. reproduction before/after | pending |
| 3b. Q1 regression | pending |
| 3c. random static, 20 worlds | pending |
| 3d. dynamic 3 patterns | pending |
| 3e. midterm Q2 | pending |
| tag sim-v1, README refresh | pending |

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

(filled in)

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

(filled in)
