# Real-vehicle preparation - one line at a time

Everything here is read-only with respect to `complete/`. The diagnostics only
publish `/cmd_vel` and only when you tell them to.

Vehicles: **LIMO1** (Jetson Nano, practice) and **PRO** (LIMO PRO / Jetson Orin
Nano, the exam vehicle). Every script reads `/proc/device-tree/model`, picks
`real/config/default_<model>.yaml`, and puts the model and hostname in every log
directory name. The first line each script prints is the model, the hostname and
the config it chose - check it before you let the robot move.

All scripts take `--help`. Every step that waits for Enter takes `--yes` instead.
Every ROS script has an overall time limit (`--timeout`, default 300 s) and
reports a topic that never arrives as `missing` instead of hanging.

## 0. Before you touch the robot

Space: the floor tests fit inside **2 m x 2 m**. Straight runs stop themselves
past 1.5 m of odometry, curvature sweeps stop before one full turn, and each
sweep step pauses so you can put the robot back in the middle. Keep a hand on
the kill switch anyway.

## 1. Pull the image (robot, host shell)

```bash
docker pull wj7777/limo_race:latest
```

## 2. Clone the repo under ~/Documents (robot, host shell)

Code lives only under `~/Documents`, which is the directory mounted into the
container. The practice images are wiped after each session, so clone fresh
every time.

```bash
cd ~/Documents
GIT_TERMINAL_PROMPT=0 git clone https://github.com/wjchoi777/limo-roboracer-midterm.git
```

Private repo, so use a personal access token. Either paste it when git asks for
the password (username `wjchoi777`, password = the PAT), or put it in the URL
once and drop it from the shell history afterwards:

```bash
git clone https://wjchoi777:<PAT>@github.com/wjchoi777/limo-roboracer-midterm.git
history -d $((HISTCMD-1))
```

On a repeat visit: `cd ~/Documents/limo-roboracer-midterm && git pull`.

## 3. Bring up the base

- **LIMO1**: bringup runs inside the practice container.
  ```bash
  ros2 launch wego teleop_launch.py
  ```
  (workspace `~/Documents/limo_basic_ws`)
- **PRO**: check first whether bringup already runs on the host or in a
  container. `ros2 topic list | grep limo_status` from the host tells you. If it
  is on the host, leave it there - `run_robot.sh` shares topics with it over host
  networking.

The drive mode is a hardware state, not a parameter. `/limo_status
motion_mode` must report Ackermann (expected value `1`) before anything drives.

## 4. Enter the race container

```bash
cd ~/Documents/limo-roboracer-midterm
./docker/run_robot.sh            # detects the model, creates or re-enters limo_race
./docker/run_robot.sh --help     # device mapping and ROS_DOMAIN_ID details
```

On the PRO this container maps no serial device: bringup stays where it is and
the container only joins the same `ROS_DOMAIN_ID`.

## 5. Check the environment

```bash
./real/diag/env_check.sh          # add --pull to also time a docker pull
```
Writes `logs/<model>_<host>_<stamp>/env.txt`. Missing packages are reported with
the install command only - nothing is installed for you.

## 6. Probe the topics

```bash
./real/diag/topic_probe.py
```
Writes `probe.json` and `probe.md`. Read `probe.md` before driving: Ackermann
mode, `/scan` geometry and the chassis-blocked beams, who publishes
`odom -> base_link`, the `base_link -> lidar` transform, and the gyro z bias.

## 7. Wheels off the ground

```bash
./real/diag/ackermann_test.py --stand
```
Speed tracking and the curvature sweep with the robot on a stand. No space
limits apply and the stopping test is skipped.

## 8. On the floor

```bash
./real/diag/ackermann_test.py --floor
./real/diag/ackermann_test.py --floor --reverse      # reverse and the reversal deadtime
./real/diag/ackermann_test.py --floor --measure      # circle, then type the tape diameter
./real/diag/ackermann_test.py --floor --fast         # adds the v=0.5 straight run
```
Default speed cap is 0.3 m/s; `--max-speed` is the only way to raise it.
Each run writes `ackermann_raw.csv`, `ackermann_test.json` and `summary.md`.

## 9. Odometry drift over a lap

```bash
./real/diag/ackermann_test.py --floor --drift
```
Mark the start pose on the floor, drive one lap, put the robot back on the mark,
press Enter, then type the lap length. Reports the closure error for `/odom` and
`/odom/filtered` separately, in metres and per metre driven.

## 10. Ten-minute recheck

```bash
./real/diag/quick_calib.py
```
Straight pull, max left/right realized curvature, speed tracking ratio and
stopping distance, compared against the thresholds in the config. It **warns
only** - it never writes a value back. Writes `quick_calib.md`.

## 11. Time the path solver on this board

```bash
./real/diag/bench_precompute.sh --per-candidate
```
Runs `complete/precompute_path.py` on `maps/track_newmap`, from a copy in
`logs/tmp/`, so the committed `complete/global_path.npz` is never overwritten.
Writes `bench_precompute.md` with the wall and build time, the candidate lines
and the core count.

## 12. Only if a run went wrong

```bash
./real/diag/record_bag.sh --duration 60
```
sqlite3 bag of `/scan /odom /odom/filtered /imu /tf /tf_static /cmd_vel
/limo_status`. Bags are gitignored; copy them off the robot by hand.

## 13. Push the logs

Raw CSVs and bags stay out of `main`. Put the whole log directory on
`robot-logs` instead:

```bash
cd ~/Documents/limo-roboracer-midterm
git checkout -B robot-logs
git add -f logs/
git -c user.name=wjchoi777 -c user.email=wonjun0206@gmail.com \
    commit -m "robot-logs: <model> <date> diagnostics"
GIT_TERMINAL_PROMPT=0 git push -u origin robot-logs
```

## Simulator differences

Gazebo has no `/odom/filtered` and no `/limo_status`. Pass `--sim` and the
scripts skip the `motion_mode` check, mark those topics `missing` in the report
and carry on. In the simulator `/cmd_vel` still goes through the course's
`ackermann_twist_adapter`, unchanged.
