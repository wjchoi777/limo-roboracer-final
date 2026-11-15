# real/race - racing on the map alone

No world file, no ground-truth `/odom`. The car localizes against a Cartographer
map with its own lidar, and the global path comes from the map's occupancy cells.

Every script takes `--help`, prints the model, hostname and config it chose on
the first line, has an overall `--timeout`, and accepts `--yes` wherever it would
otherwise wait for you. Add `--sim` in Gazebo.

## Revision and qualification

The real-car baseline is the **`real-v1` tag** (the preflight_heading_20261110_1601
source, see `REAL_V1.md`); the robot checks out tag **`real-v3.1`** from the
`limo-roboracer-final` repository, which drives the whole event from one
`unified` configuration (no `--mode`), which adds the
operational fixes listed in
`real/IMPROVEMENT_PLAN.md`, and `real/REAL_RUNBOOK.md` is the session-by-session
procedure for the robot. `REPORT_0I.md` documents the historical 1–16/K5 fixes;
`REPORT_0J.md`, `REPORT_0K.md` and `PREFLIGHT_STATUS.md` record follow-up work and
measured limits.

Q1 and process-level stop/recovery tests are separate from obstacle-race
qualification. Dynamic and difficult static scenes still have failures. Do not
interpret successful startup, unit tests, or a lap count alone as a race pass.
The simulator harness requires three laps, measured standstill under 4.5 s,
independent pose coverage, and a complete all-link physics contact stream.

The shared class driver is **not patched** (`REAL_V1.md`, driver policy). Its
`(v, omega) = (0, 0)` stop conversion is checked on the robot with the wheels off
the ground before anything drives; `real/diag/driver_patch/` is kept as analysis
material only.

Then use the provided 0.20 m/s profile after the physical direction/stop checks,
mapping, and localization below (or `default_PRO.yaml` with `--speed-cap 0.2`,
which lets one path serve the whole 0.2 -> 1.0 m/s progression):

```bash
python3 real/race/precompute_real.py --model PRO --config real/config/first_drive_PRO.yaml --map-name track_real
python3 real/race/race_node_real.py --model PRO --config real/config/first_drive_PRO.yaml --map-name track_real --mode q1 --duration 20 --timeout 90
```

Enter `go` only when the empty test area and physical emergency stop are ready.
This profile keeps reverse off. Rebuild the path after changing body dimensions.

Two experimental settings exist in the config and are **off by default** -
`race.obs2.plan.kappa_gate_enable` and `race.control.lookahead_floor_enable`.
0-H measured both and did not adopt either: the better of them gained one world
in twenty, which is deviation rather than effect, and cost a dynamic pattern
outright. Leave them off unless you are repeating that measurement.

### reverse is off by default, and is a last resort

`allow_reverse` is **false in every mode**, including `q1` to `q3`. Reverse is
insurance against a wedge, not a manoeuvre the car should use to get round
things, and the reason is measured: 0-G found that at the point a car has wedged
itself a forward escape existed with a usable margin in 0 of 14 cases while
reverse worked in 14 of 14, and 0-I found that a car which simply stops instead
of reversing completes *more* laps, not fewer.

To enable it for a qualifying session:

```bash
python3 real/race/race_node_real.py --mode q2 --map-name track_real --laps 3   --allow-reverse
```

`--allow-reverse` is **refused in `race` mode** even if you pass it. When
enabled, a reverse fires only when all of these hold: forward recovery is
exhausted, no forward arc within `kappa_max` clears `stuck.escape_margin_m`, and
the measured standstill has lasted `stuck.reverse_standstill_s` (2.5 s). The
withheld reason is logged every time. The manoeuvre runs at 0.15 m/s for the
smaller of the rear clearance minus the stopping distance and
`stuck.reverse_step_cap_m` (0.3 m), within a cumulative `stuck.reverse_budget_m`
of 0.6 m, and every control cycle re-checks the rear swept footprint, the plan
age and the dynamic verdict, aborting to a stop on any of them. Read the
`REVERSE FIRED` and `REVERSE ABORTED` lines after any run that enables it, and
do the wheels-off-the-ground direction check below first.

## One-time, on the robot

```bash
docker pull wj7777/limo_race:latest
cd ~/Documents && GIT_TERMINAL_PROMPT=0 git clone <repo>   # PAT details in real/diag/README.md
```

## Every session

### 1. Bring the base up

LIMO1 inside the practice container, PRO on the host:

```bash
ros2 launch wego teleop_launch.py
```

`/limo_status` lives in a separate workspace, `~/Documents/limo_basic_ws` or
`~/Documents/limo_ws` depending on the course material. Source it in every
shell that needs the Ackermann-mode and battery checks; the helper tries both
names in that order, honours `LIMO_DRIVER_WS`, and lists every
`install/setup.bash` under `~/Documents` when neither exists:

```bash
source real/race/tools/overlay.sh
```

`docker/run_robot.sh` runs the same lookup on the host and passes the result
into the container as `LIMO_DRIVER_WS`.

Without it the self check reports `/limo_status` as missing and refuses to drive.
`--force` only overrides startup checks; required runtime vehicle-status checks
still hold zero. Source the message package and restore healthy status rather
than using that flag as a way to drive without status.

On the real robot do **not** start `ackermann_twist_adapter`. The driver reads
`/cmd_vel angular.z` as a yaw rate already. The adapter is for Gazebo only.

### 2. Enter the race container

```bash
cd ~/Documents/limo-roboracer-final
./docker/run_robot.sh
```

### 3. Check the plumbing

```bash
./real/diag/topic_probe.py
./real/diag/quick_calib.py
```

### 4. Map the track

Drive one lap slowly with teleop while this runs, then press Ctrl+C:

```bash
python3 real/race/mapping_real.py --map-name track_real
```

It runs Cartographer (`real/race/config/limo_2d_real.lua`, IMU off), records the
`map -> base_link` trajectory every 5 cm in map coordinates, saves
`map.pgm`/`map.yaml` and `map.pbstream`, removes occupied blobs that are detached
from the walls (the other car's ghost) with before/after images in the log
directory, writes `start_pose.yaml`, and then builds the path.

Everything lands in `real/race/maps/track_real/`.

### 5. Build the global path

Done automatically by step 4. To redo it:

```bash
python3 real/race/precompute_real.py --map-name track_real
python3 real/race/precompute_real.py --map-name track_real --fast --time-budget 60
```

It always saves exactly one path so nobody has to pick one at the track. If no
candidate meets every limit it saves the best-ranked one and prints `WARN` with
the reasons. Path length is judged against the mapping lap length, not a fixed
range.

### 6. Start localization

```bash
python3 real/race/localization/launch_amcl.py --map-name track_real --hold
```

`--loc carto` hands over to Cartographer pure localization against the pbstream:

```bash
python3 real/race/localization/launch_carto_loc.py --map-name track_real --hold
```

Both seed the initial pose from `start_pose.yaml` (`--initial-pose x,y,yaw`
overrides), prefer `/odom/filtered` over `/odom` when it exists, and check that
only one node publishes `odom -> base_link`. Neither publishes that transform
itself: AMCL and Cartographer both add `map -> odom` on top of the base's own
odometry TF.

### 7. Race

In another shell:

```bash
python3 real/race/race_node_real.py --mode q1 --map-name track_real --laps 3
```

Modes come from `race.modes` in the config:

| mode | speed max | `allow_reverse` | use |
|---|---|---|---|
| `q1` | 1.0 m/s | false (`--allow-reverse` may enable it) | qualifying |
| `q2` | 0.8 m/s | false (`--allow-reverse` may enable it) | qualifying, lower lateral-acceleration limit |
| `q3` | 1.0 m/s | false (`--allow-reverse` may enable it) | qualifying |
| `race` | 1.0 m/s | **false, flag refused** | the final - reversing on a live circuit is not acceptable |

`--speed-cap X` lowers the mode limit to X m/s (never raises it) and is recorded in
the report. A lap crossing faster than `race.control.lap_min_fraction` (0.5) of
`path length / speed limit` is rejected as a localization jump and does not count
toward `--laps`; it is listed under `laps_rejected`.

`allow_reverse` is the single most consequential mode setting, and 0-G measured
why. At the point where a car has wedged itself, a forward-only escape existed
with a usable 2 cm margin in **0 of 14** measured cases, while reverse worked in
**14 of 14**. So in `q1` to `q3` the reverse recovery is what gets the car moving
again, and in `race` there is no recovery from that state at all. The conclusion
for the final is not to tune the recovery but to keep the car out of the
condition: drive one lap in `race` mode before the final and treat any wedge as a
result that needs fixing upstream, not as something the recovery will handle.

The node runs a multi-threaded executor: the control timer, the sensor
subscriptions and the scan-plus-planner each have their own callback group, so a
slow plan cannot stop the car being steered. Control always uses the last
completed plan and checks its age - past `race.obs2.plan_age.slow_after_s` it
scales speed down, past `stop_after_s` it holds. Useful flags:

```bash
--plan-slowdown 5    # multiply planner cost to imitate a slower CPU before trusting the Jetson
--threads 4          # executor width
```

Read `tick_dt_max`, `tf_age_max` and `plan_age_max` from the run summary on the
first real lap. If the timer period runs well past `1/rate_hz` or `tf_age`
climbs past 0.3 s, the Jetson is not keeping up: lower
`race.obs2.plan.budget_ms`, raise `plan.coarse_step_m`, or drop
`rollout.rollout_candidates`.

Then type `go` and press Enter. While running: `e` toggles the software
emergency stop, `q` ends the run. `/race/estop` (std_msgs/Bool) does the same
thing from another node, `/race/go` (std_msgs/Bool true) is the remote `go`,
and the node publishes a one-line `/race/state` (std_msgs/String) twice a
second with `state`, `started`, `estop`, `laps`, the last command and the map
pose.

### detached sessions and remote control (Wi-Fi independence)

On the robot every long-running node goes through `real/race/tools/session.sh`
so that a dropped ssh connection does not take the car's software with it:

```bash
bash real/race/tools/session.sh amcl --model PRO --config real/config/measured_PRO.yaml --map-name track_real
bash real/race/tools/session.sh race --model PRO --config real/config/measured_PRO.yaml --map-name track_real --mode q1 --laps 3 --timeout 420
bash real/race/tools/session.sh status           # pid, backend, last log lines
bash real/race/tools/session.sh logs race        # follow; Ctrl+C leaves the node running
bash real/race/tools/session.sh stop race        # SIGINT, then SIGTERM, then SIGKILL by pid
python3 real/race/tools/racectl.py go|estop|release|status
```

`session.sh` uses tmux when the image has it (`session.sh attach race` then
type `go`, `e`, `q`; detach with Ctrl+b d) and otherwise `setsid -f` with stdin
from `/dev/null` and output appended to `logs/tmp/sessions/<name>.log`. The
`setsid` path is the one verified in the simulator by
`real/race/tools/test_session_detach.sh`: the launching shell is killed with
SIGKILL, the race node keeps running, `racectl.py go` starts it, `estop`
stops it and disarms, `release` leaves it stopped until the next `go`, and
the lap completes. `racectl.py` waits for the race node's subscription before
publishing and fails loudly when no node is reachable.

Re-seeding localization after the car was lifted and put back (the rules
allow keyboard use for this):

```bash
python3 real/race/tools/set_initialpose.py --model PRO --config real/config/measured_PRO.yaml --map-name track_real
python3 real/race/tools/set_initialpose.py --model PRO --config real/config/measured_PRO.yaml --map-name track_real --pose 1.20,-0.35,1.57
```

Without `--pose` it sends `race_initial` from the map's `start_pose.yaml`; it
refuses to seed the map origin when neither exists. It requests a few
stationary AMCL updates, prints the resulting `/amcl_pose`, its distance from
the seed and the covariance against the self-check limits, and exits 0 on
`PASS`, 3 on `WARN`, 1 when AMCL is not running.

Before it moves it checks `/scan` rate, the `map -> base_link` age, duplicate
odometry TF, `motion_mode`, battery, localization covariance and the wall
clearance at the start pose. It prints every failure and refuses to drive;
`--force` overrides.

Each run writes `race_raw.csv`, `race_node_real.json` and `race_node_real.md`
with lap times, per-lap maximum lateral error and, in the simulator, the
localization error against ground truth. The summary also carries the scan and
planner callback cost, the rejoin recovery count, how many times the lateral
error went past 0.6 m, and every reverse manoeuvre with the clearance behind the
car at the time.

If the car is pushed off the racing line it recovers forwards first: past 0.35 m
of lateral error it drops to 0.3 m/s, shortens its lookahead, ignores the
avoidance offset and aims at the nearest path point ahead whose footprint is
clear and that it can reach inside its turning limit. If that target is
unreachable, or the car is commanded forward but the **map pose does not
actually move**, it hands over to the reverse recovery after
`race.obs2.rejoin.block_handover_s` - 0.5 m at 0.2 m/s along ground it has
already driven - and only in modes where `allow_reverse` is true. In `race` mode
it warns and holds instead.

Standing still is judged from measured movement, not from the commanded speed.
The car counts as moving only if the map pose has covered
`race.obs2.motion.min_move_m` within `motion.window_s` **and** odometry reads
above `motion.min_speed_mps`. Both are required, not either: localization jitter
alone can move the map pose further than the threshold while the car sits still,
which previously defeated the detector and left it wedged for a minute.

Requiring both is what makes a spinning wheel count as stuck. If the wheels turn
while the body is pinned, odometry reads above the threshold but the map pose has
not moved, so `pose_moved` is false, the conjunction is false, and the car is
judged stopped - which is the wanted answer. The one gap is before the motion
window has filled: `check_stall` falls back to odometry alone while
`measured_motion` has no history yet, so during the first `motion.window_s` of a
run a spinning wheel does read as motion.

After `stuck.max_attempts` reverses the car does not settle into standing still.
It cycles: re-plan with relaxed margins, retry forwards, then reverse again,
bounded by `stuck.reverse_budget_m` of cumulative reverse distance (3.0 m) so the
cycle cannot run away backwards. Once that budget is spent it keeps trying
forward recovery only. The 4.5 s standstill supervisor still runs underneath all
of it. The summary reports `recovery_cycles` and `reverse_used_m`.

### checking the reverse steering direction on the real car

Do this once, with the car on blocks and the wheels off the ground, before any
real run that enables reverse. The sign convention is a place where a mistake is
invisible until the car is already wedged.

The convention, as the code defines it: `reverse_steer()` returns the **commanded
curvature**, and the log names both that and the direction the nose actually
swings, because reversing inverts them. An obstacle on the left gives positive
curvature, which the log calls `left by the curvature sign`, and the nose swings
**right** - away from the obstacle - because the yaw rate is `v * kappa` and `v`
is negative. An obstacle on the right is the mirror of that.

```bash
# wheels off the ground, then in another shell
ros2 topic pub --once /race/estop std_msgs/Bool "{data: false}"
python3 real/race/race_node_real.py --mode q1 --map-name track_real --laps 1   --allow-reverse
```

Put something inside the lidar's view on one side, let the car wedge itself, and
watch the `REVERSE FIRED` line. Confirm that the wheels turn in the direction
that would steer the nose away from the obstacle, and that the line's `nose
swings` word matches what you see. If they disagree, the sign is wrong for your
driver and `stuck.reverse_kappa` needs its sign inverted - do not guess it on the
ground.

### narrow gaps and margin relaxation

When no lateral offset clears both the obstacle margin and the wall margin, the
planner steps the margins down instead of stopping, in a fixed order, and keeps
the executed-trajectory check at every step:

| stage | obstacle margin | wall margin |
|---|---|---|
| 0 | `obs_clear_min` 0.20 m | `wall_clear_min` 0.05 m |
| 1 | 0.20 m | down to `wall_clear_floor_m` 0.02 m |
| 2 | down to `obs_clear_floor_m` 0.06 m | 0.02 m |
| 3 | geometric fallback, widest offset available |

Wall margin goes first on purpose: in qualifying a wall touch keeps the lap as
long as the car keeps driving, while touching an obstacle voids it. Speed is
scaled down whenever a relaxed stage is in use, with `relaxed_speed_min_mps`
(0.2 m/s) as the floor.

`relax_steps` is the number of entries per stage, and **1 is the right value**.
At 3 the wall entries consumed the whole relaxation time budget and the obstacle
stage was never reached at all. The relaxed stages get their own
`relax_budget_ms` (30 ms) on top of `budget_ms`, rather than a share of it, so
searching for a relaxed plan never slows the nominal search down. `budget_ms`
bounds `plan()` as a whole, not each segment within it.

The run summary reports `relax_stats` as `triedN` and `stageN` per stage -
attempted and succeeded are different numbers, and the attempted count is the one
that tells you whether a stage is being reached - plus `relax_min_obs_clear`, the
closest the body actually came at each stage.

## Simulator

One simulator at a time, enforced by a lock. Never start Gazebo by hand while a
batch is running - `run_sim.sh` takes `real/race/tools/sim_lock.sh` and releases
it from a shell trap, and the batch and sweep runners go through the same
harness.

```bash
bash real/race/tools/sim_lock.sh status            # free / held / stale

# one run: restarts the simulator, brings up AMCL, optionally drives a mover
WORLD=$PWD/real/race/sim_worlds/generated/rand_seed001.world \
  bash real/race/tools/run_sim.sh myrun --mode q2 --laps 3 --stall-timeout 60

# the whole generated set, tabulated
python3 real/race/sim_worlds/batch_run.py --mode q2 --laps 3 --tag-prefix b1
python3 real/race/sim_worlds/summarize.py --prefix b1

# config candidates compared on a subset
python3 real/race/sim_worlds/sweep.py --worlds <w1> <w2> --candidates B_wide E_wide_mild
```

Building the map in the simulator, if you need to redo it:

```bash
python3 complete/race_node.py                      # one slow lap to drive the mapping
python3 real/race/mapping_real.py --sim --map-name sim_track --duration 120
```

Measuring how close the car came to an obstacle, from Gazebo ground truth:

```bash
python3 real/race/tools/sim_obstacle_check.py --csv <logdir>/race_raw.csv \
    --world <world> --map-name sim_track --body-length 0.37 --body-width 0.31
```

The body size differs between the simulator and the real car: the complete
Gazebo envelope is 0.37 x 0.31 m, the configured real LIMO PRO is 0.322 x 0.220 m. `--sim` uses
`body.sim_*` from the config automatically; the check tool needs it on the
command line.

In Gazebo `/cmd_vel` still goes through the course's `ackermann_twist_adapter`,
unchanged. Driving `complete/race_node.py` to generate the mapping lap is a
simulator-only shortcut; on the real robot you drive the lap with teleop.

## Simulator validation

`run_sim.sh` records Gazebo ModelStates independently of localization and all
physics contact pairs, including wheel contacts. Floor and wall contacts are
excluded from obstacle contact by the world obstacle model names. Missing or
lagged contact data cannot produce a passing obstacle-run verdict. The displayed
rectangle distance is to the body box; the pass/fail contact decision covers all
robot links.

The complete simulator footprint is **0.37 × 0.31 m**, covering the wheels at all
steering angles. The older 0.19 × 0.31 m dimensions described only the body box.
Real dimensions remain **0.322 × 0.220 m** pending measurement on the actual car.
`precompute_real.py --sim` now uses simulator dimensions; the path metadata
records the body dimensions and startup rejects a path built for a smaller body.

## Review follow-up fixes (working tree after sim-v4-candidate)

Rebuild every saved global path once before running this version. The loader now
requires `geometry_version=cell-centres-v1`, `verdict=PASS`, and both map hashes;
body_length_m/body_width_m must cover the runtime body. Older NPZ files cannot
prove that they used the same geometry and must be rebuilt.
For example, after mapping the real circuit:

```bash
python3 real/race/precompute_real.py --model PRO --map-name track_real
```

Both keyboard `e` and `/race/estop` disarm the start state. After releasing the
stop, enter `go` again. `--yes` only supplies the initial start; it still allows
keyboard input when stdin is available. A headless process with closed stdin
must be restarted after estop release. SIGINT/SIGTERM set stop flags; normal
cleanup cancels timers and publishes the final zeros without taking a lock from
inside the signal handler.

Planning and recovery use one completed snapshot per control tick. Scan age is
measured from acquisition, including a bounded 0.3 s wait for delayed TF. Missing
lidar mounting TF now fails the real-robot self check. Rejoin validation rejects
checker errors, checks rate-limited steering to the target, and predicts moving
objects at trajectory times. Its candidate search has a 20 ms deadline; it holds
when no candidate is validated. Reverse remains disabled by default. With the
qualifying-only `--allow-reverse` flag, each tick checks the latest plan/scan and
the curved reverse sweep including its stopping tail. These checks do not make
reverse safe without current rear observations.

`quick_calib` treats filtered odometry as optional, refuses motion without raw
odometry, and writes INCOMPLETE on missing required input. Existing Docker
containers are checked against local image ID, workspace mount, domain and RMW
settings; use `--recreate` when these differ.

Regression checks (inside a sourced ROS2 Humble environment):

```bash
python3 real/race/tests/test_safety.py
python3 real/race/tests/test_obstacles.py
ROS_DOMAIN_ID=219 python3 real/race/tests/test_review_regressions.py
```

The last suite substitutes command publishers and never spins a driving executor.
See `REPORT_0J.md` for measured simulator results and remaining limits.

The keyboard reader uses interruptible raw descriptor reads and is joined during
shutdown; this avoids Python aborting while a daemon holds the stdin buffer.
Covariance holds request AMCL stationary updates asynchronously at most once per
second; they never bypass a stop or reset the initial pose. Nonfinite/bad scan
geometry and predominantly invalid ranges stop output; +inf clear returns remain
valid. Odometry freshness uses the header stamp, not only arrival time.

Additional checks (no robot driver is launched):

```bash
python3 real/race/tests/test_tracking_collision.py
python3 real/race/tests/test_preflight_tools.py
python3 real/race/tools/test_ros_faults.py --path-npz <rebuilt-sim-path.npz> --outdir <new-logdir>
```

The fault tool uses DDS domain 224, localhost-only synthetic inputs and no
`/clock`, and deliberately bypasses the absent vehicle-status check with
`--force` inside its child fixture. That override is for this isolated test only.
It verifies actual command messages and process exit, including sensor recovery,
planner delay, estop rearming and SIGTERM.

The real controller also monitors vehicle status during driving: required status
must keep arriving (receipt watchdog 1 s), Ackermann mode must remain selected,
and driver errors or invalid/low battery hold zero. `--force` does not disable
runtime input watchdogs. Status loss/mode/error holds recover when healthy data
returns. Both diagnostic motion tools abort to zero on stale stamps, nonfinite
odometry or invalid quaternion, and handle repeated SIGTERM with ROS still alive
for final stop publications.

Moving-obstacle speed checks use the plan's permitted speed. The final control
command is checked again at its actual selected speed, including a deceleration
model and the fixed-target recovery route where applicable. A prediction timeout
stops output. A dynamic stop never expires into forced creep.

Gazebo clock rate is supplied as an initialization parameter (100 Hz); changing
the parameter value after Gazebo creation alone does not recreate its timer.
For repeatable tests, run the harness from an immutable source snapshot; changing
an executing bash file can corrupt its unread command tail. Each run records
source/world hashes, exact arguments and independent ground-truth evidence.
