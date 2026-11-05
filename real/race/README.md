# real/race - racing on the map alone

No world file, no ground-truth `/odom`. The car localizes against a Cartographer
map with its own lidar, and the global path comes from the map's occupancy cells.

Every script takes `--help`, prints the model, hostname and config it chose on
the first line, has an overall `--timeout`, and accepts `--yes` wherever it would
otherwise wait for you. Add `--sim` in Gazebo.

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

`/limo_status` lives in a separate workspace. Source it in every shell that
needs the Ackermann-mode and battery checks:

```bash
[ -f ~/Documents/limo_basic_ws/install/setup.bash ] && source ~/Documents/limo_basic_ws/install/setup.bash
```

Without it the self check reports `/limo_status` as missing and refuses to drive;
`--force` overrides that, at the cost of not knowing the drive mode.

On the real robot do **not** start `ackermann_twist_adapter`. The driver reads
`/cmd_vel angular.z` as a yaw rate already. The adapter is for Gazebo only.

### 2. Enter the race container

```bash
cd ~/Documents/limo-roboracer-midterm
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

Then type `go` and press Enter. While running: `e` toggles the software
emergency stop, `q` ends the run. `/race/estop` (std_msgs/Bool) does the same
thing from another node.

Before it moves it checks `/scan` rate, the `map -> base_link` age, duplicate
odometry TF, `motion_mode`, battery, localization covariance and the wall
clearance at the start pose. It prints every failure and refuses to drive;
`--force` overrides.

Modes come from `race.modes` in the config: `q1` 1.0 m/s, `q2` 0.8 m/s with a
lower lateral-acceleration limit, `q3` same as q1.

Each run writes `race_raw.csv`, `race_node_real.json` and `race_node_real.md`
with lap times, per-lap maximum lateral error and, in the simulator, the
localization error against ground truth.

## Simulator

```bash
ros2 launch limo_car roboracer_sim.launch.py rviz:=false gui:=false
python3 complete/race_node.py                      # one slow lap to drive the mapping
python3 real/race/mapping_real.py --sim --map-name sim_track --duration 120
python3 real/race/localization/launch_amcl.py --sim --map-name sim_track --hold
python3 real/race/race_node_real.py --sim --mode q1 --map-name sim_track --laps 3 --yes
python3 real/race/tools/sim_obstacle_check.py --csv <logdir>/race_raw.csv \
    --world worlds_q2/test_c_2obs_str_exit.world
```

In Gazebo `/cmd_vel` still goes through the course's `ackermann_twist_adapter`,
unchanged. Driving `complete/race_node.py` to generate the mapping lap is a
simulator-only shortcut; on the real robot you drive the lap with teleop.

## What is not here

Dynamic obstacles, obstacle tracking, gap threading narrower than the configured
`narrow_gate`, and stuck recovery. `real/race/REPORT.md` section 8 lists what the
current structure already supports and what each of those still needs.
