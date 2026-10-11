# rear_left_wheel_joint divergence repro

`ackermann_direct_test.py` publishes a fixed `Twist(linear.x=--speed, angular.z=--steer)`
directly to `--topic` (default `/ackermann_controller/cmd_vel`, bypassing
`ackermann_twist_adapter.py`), logs `rear_left_wheel_joint` / `rear_right_wheel_joint`
velocity from `/joint_states` to `--out`, and reports the time at which either wheel's
speed crosses `--threshold` rad/s (default 50).

Run against a running simulation (`ros2 launch limo_car roboracer_sim.launch.py`):

```
python3 ackermann_direct_test.py --speed 0.3 --steer 0.15 --duration 25 --out run.csv
```

For a clean result, restart the simulation between runs (reset_world alone does not
always clear the effect) — kill `gzserver`/`gzclient`/`ros2 launch` and relaunch.

## Results on this machine (fresh simulation restart before each run)

| test | topic | speed | steer | result |
|---|---|---|---|---|
| task2 | `/ackermann_controller/cmd_vel` (adapter bypassed) | 0.30 | 0.15 rad | diverged t=4.89s |
| task3 | same | 0.15 | 0.15 rad | diverged t=10.84s |
| task3 | same | 0.25 | 0.15 rad | diverged t=5.40s |
| task3 | same | 0.35 | 0.15 rad | diverged t=4.03s |
| task3 | same | 0.50 | 0.15 rad | diverged t=2.01s |

`rear_right_wheel_joint` stayed under ~13 rad/s in every run; `rear_left_wheel_joint`
always crossed the 50 rad/s threshold.

## A/B test: `linear_velocity_i_range` (`ab_test/`)

The real `gazebo/ackermann.xacro` is never modified. `ab_test/ackermann_base.xacro`
and `ab_test/ackermann_izero.xacro` are plain file copies (verified identical except
one line: `<linear_velocity_i_range>-1 1</linear_velocity_i_range>` vs `0 0`).
`ab_test/wrapper_base.xacro` / `wrapper_izero.xacro` are copies of
`ackermann_with_sensor.xacro` with their `xacro:include` of `ackermann.xacro`
repointed at the respective copy (`$(find limo_car)/...` can't be made to resolve
to a /tmp path, so the include path has to be rewritten in the copy). `launch_base.py`
/ `launch_izero.py` are minimal standalone launch files (robot_state_publisher +
gazebo + spawn only, no adapter/rviz) that xacro-process the respective wrapper.

To rerun: `docker cp` this `ab_test/` directory to `/tmp/ackermann_ab_test` inside the
container (the include paths are hardcoded to that absolute path), then
`ros2 launch /tmp/ackermann_ab_test/launch_base.py` (or `launch_izero.py`), and run
`ackermann_direct_test.py` against it as above.

Same condition both times: fixed steer 0.15 rad, `linear.x`=0.3, fresh simulation
restart before each run.

| condition | i_range | result |
|---|---|---|
| base (unmodified value) | `-1 1` | diverged t=4.10s (rl max 50.3, rr max 7.9) |
| izero | `0 0` | **no divergence in 60s** (rl max 5.93, rr max 6.73) |

Disabling the integral term removes the divergence entirely over a 60s window (12x
longer than the baseline's time-to-divergence), and rear_left/rear_right max speeds
become symmetric (5.93 vs 6.73 rad/s) instead of one wheel running away. This is
strong evidence the integral windup in `linear_velocity_pid_gain`/`i_range` is the
mechanism, not just a correlate.

Confirmed unchanged by md5sum before and after all testing:
`15342e315a81d0d33f8b925fa4dd2b9d  gazebo/ackermann.xacro` (both `src/` and the
installed `install/limo_car/share/...` copy).

## Steady-state speed calibration (izero copy, `launch_izero_full.py`)

`speed_calibration.py` publishes constant `Twist(linear.x=--speed, angular.z=0)` to
`/cmd_vel` (through `ackermann_twist_adapter.py`, i.e. what `race_node` actually
sends) and averages `/odom` `twist.twist.linear.x` over a `--settle`-to-`--duration`
window. First attempt at `--duration 10 --settle 5` for 0.15 m/s was contaminated —
driving straight with zero steering runs the car into a wall after ~0.75 m (~5.2 s at
0.15 m/s), so the "steady state" window landed after a stop. Re-run with a window
entirely before that (`--settle`/`--duration` scaled down per speed):

| commanded linear.x | steady-state /odom linear.x | ratio |
|---|---|---|
| 0.15 | 0.1500 | 0.9999 |
| 0.30 | 0.3000 | 0.9999 |
| 0.50 | 0.4999 | 0.9997 |

No correction needed — error is within noise (<0.05%). `race_node.py` got a
`speed_cmd_gain` parameter (default `1.0`) documenting this so a future calibration
run on a different drivetrain can override it without code changes.

## Full-lap test, izero copy, real `race_node` controller

Ran `race_node.py` unmodified (current defaults: `max_steer_cmd=0.15`,
`steer_rate_limit=0.4`, `yaw_rate_max=0.15`, `max_speed=0.35`) against the izero sim,
once on `maps/track_newmap.yaml` (no obstacle) and once on
`diagnostics/maps/track_newmap_obstacle.yaml` (synthetic obstacle added at the widest
point of the track via `maps/make_obstacle_map.py`, confirmed by
`maps/obstacle_path_overlay.png` that the planned raceline detours around it cleanly).

| map | completed lap? | lap time | collision check |
|---|---|---|---|
| no obstacle | **no** — stuck at t≈16s | n/a | near-wall graze at t≈2.3-2.6s (clearance down to 0.00-0.10 m, within/at the 0.11 m vehicle half-width) near spawn, car continued fine afterward; real stop was a drivetrain lockup, not a wall hit |
| obstacle | **no** — stuck at t≈15s, before ever reaching the obstacle | n/a | same early near-wall graze near spawn; obstacle never reached |

**This is a surprising negative result**: `rear_left_wheel_joint` still spikes
(214 rad/s observed) and the car still freezes, at the same world location
(`x≈1.69, y≈-0.60`) in both runs — despite the isolated A/B test showing **zero**
divergence over 60s at a comparable *fixed* 0.15 rad steering angle. The difference
appears to be `race_node`'s *time-varying* commands (steering continuously
rate-limited toward changing curvature targets) vs. the A/B test's *constant* command.
Since `linear_velocity_i_range=0 0` already forces the velocity-PID's integral
contribution to zero, the remaining mechanism is not that integral term — it's
something else (candidate: the steering PID, or a contact/friction effect under
continuously changing steering, previously masked by the much faster, dominant
integral-windup failure). Not isolated further — flagged here, not chased past this
task's scope.

Raw traces: `lap_clean_trace.csv`, `lap_obstacle_trace.csv`,
`lap_clean_race.log`, `lap_obstacle_race.log`. Collision check:
`python3 check_collision.py <map.yaml> <trace.csv>`.

## teleop-style fixed `/cmd_vel` sweep, original vs. izero (`cond{A,B,C}_{orig,izero}_*`)

No `race_node`/planner involved. `/cmd_vel` published directly (same topic
`teleop_twist_keyboard` uses), going through the real, unmodified
`ackermann_twist_adapter.py` both times — original run via the stock
`roboracer_sim.launch.py` (real `ackermann.xacro`), izero run via
`ab_test/launch_izero_full.py` (izero copy + adapter node added). Three conditions,
fresh sim restart before each of the six runs:

- **A**: `linear.x=0.1, angular.z=0.3` — exactly the README's
  `teleop_twist_keyboard speed:=0.1 turn:=0.3`.
- **B**: `linear.x=0.3`, `angular.z=0.188881` — solved from the adapter's own
  `angle = atan(wheelbase*yaw_rate/speed)` for `angle=0.15 rad`, `wheelbase=0.24`.
- **C**: `linear.x=0.3`, `angular.z=0.386670` — same, for `angle=0.30 rad`.

**Spawn site selection** (`find_circle_spawn.py`, read-only — loads the real map,
searches for a spawn/circle that avoids walls at the condition's turn radius
`r=v/yaw_rate`, confirmed visually in `circle_spawn_preview.png`):

| cond | radius | spawn_x | spawn_y | spawn_yaw | fits clear? |
|---|---|---|---|---|---|
| A | 0.333 m | -0.750 | -0.453 | 0.0 | yes, 0.71 m margin to spare |
| C | 0.775 m | -0.750 | -0.895 | 0.0 | yes, 0.27 m margin to spare |
| B | 1.587 m | -10.350 | 2.693 | 0.0 | **no** — no location on this track clears a 1.587 m-radius circle; best achievable still comes up 0.16 m short, predicted contact ~130° (~12 s) into the circle |

**Results:**

| cond | xacro | max rear_left | max rear_right | diverged (>50 rad/s)? | collision? |
|---|---|---|---|---|---|
| A | original | 50.87 | 3.24 | yes, t=37.31s | no |
| A | izero | 2.81 | 2.68 | **no** (60s) | no |
| B | original | 52.22 | 10.65 | yes, t=6.76s (confounded, see below) | yes, t=2.97s |
| B | izero | 6.32 | 7.19 | **no** (60s) | yes, t=3.06s (same site limit) |
| C | original | 52.58 | 7.77 | yes, t=0.44s | no |
| C | izero | 50.55 | 6.32 | yes, t=40.53s | no |

Condition B hit the known geometric site limit in *both* xacro versions (collision
at t≈3s, a few seconds earlier than the idealized-circle prediction of ~12s — real
transient dynamics during the initial accel/turn-in cut the margin tighter than the
steady-state circle math). After contact the car stayed wedged against the wall for
the rest of the run in both cases. This confounds B's divergence timing (original)
but is still informative: under identical wall contact, original still reached
52.22 rad/s while izero stayed at 6.32/7.19 — i.e. izero held up even while jammed
against a wall, original did not.

**Confirmed:** izero prevents or massively delays the rear_left runaway at every
tested magnitude — A: no divergence in 60s vs. 37.31s; C: 40.53s vs. 0.44s (~92x);
B: no divergence in 60s under conditions where original reached 52 rad/s (though B
itself is confounded by the unavoidable wall contact, so take it as corroborating,
not primary, evidence).

**Inferred, not verified:** C still eventually diverges on izero (t=40.53s) with a
clean (collision-free) trace beforehand, so whatever residual mechanism survives
`i_range=0 0` (flagged in the full-lap test above — plausibly the steering PID, or a
contact/friction effect under sustained steering) scales with how demanding/sustained
the turn is, same as the original config, just needs much longer to manifest. Not
isolated further here.

Original xacro confirmed unchanged by md5sum after all six runs:
`15342e315a81d0d33f8b925fa4dd2b9d` (both `src/` and the installed copy).

## First-corner spawn sweep (izero copy only, `spawn_sweep*.py`, `world_walls.py`)

Goal: choose `spawn_x/spawn_y/spawn_yaw` along the drawn start line (x≈-0.2,
y=-0.8..3m) that gives the gentlest first right-hand turn, read-only, no
race_node/planner driving anything — only geometry.

**Important correction found mid-task:** my first pass (`spawn_sweep.py`, walking the
*extracted* centerline) and second pass (`spawn_sweep2.py`, using the *2D occupancy
map*'s clearance) both ranked `spawn_y≈2.8–3.0` as by far the safest (min radius up to
3.1 m). Spawning there in the izero sim to confirm produced a **tilted robot at
z≈0.65 m with a non-trivial orientation quaternion** — wrong immediately, flat ground
is z≈0.144 m. Parsing the actual `.world` file's wall collision boxes (266 axis-aligned
boxes, `world_walls.py`) showed why: real clearance at `(-0.2, 3.0)` is **0.048 m** and
at `(-0.2, 2.8)` is **0.0 m (inside a wall box)** — a cluster of wall segments exists
there in the live Gazebo world with **no corresponding wall in `track_newmap.pgm`**
(`world_vs_map_crop.png` shows the mismatch directly: red = real wall boxes, overlaid
on the 2D map). This is a genuine, confirmed map/world misalignment, localized to
roughly `y=2.6–3.0` near the start line — distinct from the alignment I verified at the
default spawn at the very start of this session, which was fine. `spawn_sweep.py` /
`spawn_sweep2.py` and their results are kept in the repo as a record of the mistake,
not as a recommendation — **`spawn_sweep3.py`, driven by the real wall boxes, is the
authoritative one.**

Re-running against real wall clearance, `spawn_x=-0.2` also turned out to be
partially blocked at the sweep's own edges — `y∈[-0.8,-0.5]` and `y∈[2.6,3.0]` all
have real clearance under the 0.16 m margin needed (several are 0.0, i.e. inside a
wall). The safe band sits in the middle of the drawn line, `y≈0.5–1.3`.

| spawn_y | yaw | spawn clearance | best right-turn radius | margin | straight runway | hold time @0.3m/s |
|---|---|---|---|---|---|---|
| **0.80** | **20°** | 0.891 m | **2.50 m** | 0.162 m | 0.90 m | 13.1 s |
| 0.70 | 20° | 0.974 m | 2.30 m | 0.182 m | 1.00 m | 12.0 s |
| 0.90 | 15° | 0.812 m | 2.20 m | 0.201 m | 0.85 m | 11.5 s |
| *(current default)* 1.00 | 0° | 0.614 m | 1.60 m | 0.161 m | 0.80 m | 8.4 s |

Chosen: **`spawn_x=-0.2, spawn_y=0.80, spawn_yaw=0.3491 rad (20°)`** — the largest
achievable minimum turning radius (2.5 m vs. 1.6 m for the current default, a real
corner, not a sweep artifact — visually confirmed in `world_vs_map_crop.png`, magenta
marker). Deviation from the project's existing default `(0, 1, 0)`: **Δx=-0.2 m,
Δy=-0.2 m, Δyaw=+20°**. Position along the drawn start line (`y=-0.8` to `y=3.0`,
3.8 m long): 1.6 m from the near end, comfortably inside it, not at either edge.

**Confirmed empirically** (izero sim, fresh restart, spawn at this exact pose,
`linear.x=0.3`, `angular.z=-0.12` ≈ the fitted 2.5 m-radius right turn, 20 s): spawn
height/orientation normal (z=0.144, flat), **no divergence** (max rear_left=7.06,
rear_right=6.45 rad/s), and the real-wall clearance check on the logged trajectory
confirms **min clearance 0.165 m**, matching the geometric prediction (0.162 m) within
rounding — no collision.

Applied: `race.launch.py`'s `spawn_x`/`spawn_y`/`spawn_yaw` launch-argument defaults
updated to `-0.2` / `0.80` / `0.3491`. `gazebo/ackermann.xacro` untouched throughout —
confirmed by md5sum after this task too: `15342e315a81d0d33f8b925fa4dd2b9d` (both
`src/` and installed copy).

**Inferred, not verified:** the 2.5 m-radius turn should hold up much longer under
sustained steering than the default's 1.6 m one, per the earlier A/B/C sweep's
radius-vs-divergence-time relationship (C: 0.78 m radius → diverged even on izero at
40.5 s) — but that wasn't independently re-measured at the new spawn's exact radius
here; the 20 s confirmation run is shorter than that and only shows it starts clean,
not that it survives indefinitely.

## P / Q (AgileX-style gain) vs. izero vs. deployed original (`ackermann_P.xacro`, `ackermann_Q.xacro`)

Copies only, same rules as before — `gazebo/ackermann.xacro` never touched.

- **P**: copy of the deployed xacro with *only* `linear_velocity_pid_gain` changed to
  `0.5 10 0.001` and *only* `linear_velocity_i_range` changed to `0 0`. Everything
  else (steering PID, max_steer, max_speed, contact params, etc.) stays exactly as
  deployed.
- **Q**: P + `<max_wheel_torque>20</max_wheel_torque>` and
  `<max_wheel_acceleration>1.0</max_wheel_acceleration>` added to the same plugin
  block.
- **izero**: the already-existing copy from earlier (deployed gains, only
  `i_range` zeroed).

`launch_P_full.py`/`launch_Q_full.py` (sim+adapter, no race_node — for A/C) and
`launch_P_race.py`/`launch_Q_race.py` (sim+adapter+race_node — for D) mirror the
izero harness, xacro includes repointed at the respective copy.

Same three conditions as the earlier izero-vs-original round, fresh sim restart
each time, max 60 s: **A** (`0.1`, `0.3`), **C** (`0.3`, steer≈0.30 rad ⇒
`angular.z=0.38667`, reusing the earlier non-wall-touching spawn
`-0.750,-0.895,0`), **D** (`race_node`, obstacle-free map, new spawn default
`-0.2,0.80,0.3491`). A and C for izero and the deployed original reuse the prior
round's results rather than rerunning, per instruction; D for the deployed original
was rerun clean this round (the version in the previous message was corrupted by a
duplicate stale `race_node` process that survived an incomplete cleanup — not
reused).

| variant | cond | max rear_left (rad/s) | max rear_right | diverged (>50 rad/s) | collision | D: completed? / lap time |
|---|---|---|---|---|---|---|
| **P** | A | **NaN** | NaN | n/a (NaN, see below) | n/a | — |
| **P** | C | **NaN** | NaN | n/a | n/a | — |
| **P** | D | **NaN** | NaN | n/a | n/a | no |
| **Q** | A | **NaN** | NaN | n/a | n/a | — |
| **Q** | C | **NaN** | NaN | n/a | n/a | — |
| **Q** | D | **NaN** | NaN | n/a | n/a | no |
| deployed original | A | 50.87 | 3.24 | yes, t=37.31s | no | — |
| deployed original | C | 52.58 | 7.77 | yes, t=0.44s | no | — |
| deployed original | D | not measured¹ | not measured¹ | not measured¹ | **no** (min clearance 0.1655m, essentially touching) | **no**, stopped ~t=12–17s at (2.00,−0.60) |
| izero | A | 2.81 | 2.68 | **no** (60s) | no | — |
| izero | C | 50.55 | 6.32 | yes, t=40.53s | no | — |
| izero | D | not obtained² | not obtained² | not obtained² | not obtained² | not obtained² |

¹ Rear-wheel velocity wasn't captured for this run specifically — see the DDS issue
below; completion/stop-position/collision were captured via the position logger,
which did work.
² Could not obtain *any* data for izero-D this round — see below.

**Confirmed:** P and Q both make the simulation diverge to NaN (`rear_left_vel` and
`rear_right_vel` both exactly `nan`, odometry position and orientation collapse to
exactly `(0,0,0)`) within **~5–10 milliseconds** of any nonzero steering command, in
*every* condition tested (A, C, D), on both variants. This is far more severe than
the deployed original's worst case (0.44 s) — P and Q are not an improvement, they
are catastrophic. `max_wheel_torque`/`max_wheel_acceleration` (Q vs. P) made no
measurable difference whatsoever — same failure, same timing, down to similar
sub-10ms onset in every condition.

**Confirmed, re-run clean:** deployed original on the new spawn default does **not**
complete the lap — it stops after roughly 12–17 seconds at world position
`(2.00, -0.60)`, which is also where the earlier "second, unmapped inner wall loop"
finding (see below / your Q3) put real-wall clearance at only 0.1655 m — just above
the 0.11 m vehicle half-width, i.e. technically not a geometric collision by that
margin, but close enough that a slightly different trajectory would have been one.

**Not obtained — infrastructure failure, not a result:** `rear_left`/`rear_right`
max velocity for deployed-original-D, and *all* data for izero-D. Partway through
this round, this container (uptime ~14h at the time) developed a severe, reproducible
hang in `rclpy` **node construction** specifically — confirmed in isolation
(`rclpy.init()` returns instantly; `Node(...)` then hangs indefinitely) and
independent of which script, launch file, or xacro variant was involved; it also hung
plain `ros2 topic echo --once`. A full kill of every ROS-related process in the
container temporarily fixed it (confirmed via an isolated probe immediately after),
but it recurred on later attempts, including after repeated full resets. P/Q/A/C and
deployed-original-D happened to be collected before/around this; izero-D could not be
collected despite five separate attempts (including starting the logger processes
*before* `race_node`, and using the single combined launch file that worked reliably
for P-D/Q-D). This is reported as a gap, not papered over with a guess.

**Inferred, not confirmed:** given izero's large, confirmed advantage over the
deployed original at both A (no divergence vs. 37.31s) and C (40.53s vs. 0.44s), it
would likely also outperform deployed-original on D (which failed at only ~12–17s of
cumulative driving) — but this was not independently measured this round.

## gzserver log check: does the plugin read `max_wheel_torque` / `max_wheel_acceleration` / `wheel_separation` / `wheel_diameter`?

**Cannot determine from source** — only `gazebo_ros_ackermann_drive.hpp` is installed
in this container, not the `.cpp`; the actual parameter-parsing logic isn't
available to read.

**From logs: no evidence either way.** Searched the P and Q launch logs
(`gzserver` stdout/stderr) for any mention of `torque`, `acceleration`,
`wheel_separation`, `wheel_diameter`, `unknown`, `ignor*`, or generic SDF-parameter
warnings — nothing. The plugin never logs anything about reading or ignoring these
specific tags (it does warn about the unrelated missing `steering_wheel_joint`, so
the plugin *can* emit SDF-related warnings — it just doesn't for these three tags,
in either direction).

**From behavior: no measurable effect, but this doesn't resolve the question.** Q
(P + both new tags) failed identically to P — same instant-NaN signature, same
sub-10ms timing, in all three conditions. This is consistent with the plugin
either (a) not reading `max_wheel_torque`/`max_wheel_acceleration` at all, or (b)
reading them but them being irrelevant to this specific failure mode (e.g. if
the NaN originates in the velocity-PID output itself, before any torque/acceleration
limiting would apply). **I cannot distinguish (a) from (b) with the evidence
available, so I'm reporting this as undetermined rather than guessing.**
`wheel_separation`/`wheel_diameter` were never added to any test variant, so there's
no evidence about them at all this round.

Original xacro confirmed unchanged by md5sum after this entire round:
`15342e315a81d0d33f8b925fa4dd2b9d` (both `src/` and the installed copy).
