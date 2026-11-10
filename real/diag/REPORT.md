# Real-vehicle tooling - build report

Updated as each step finished, so a stop in the middle still leaves results.

- date: 2026-11-05
- tag created before any change: `midterm-final` at `075b068` (pushed)
- branch: `main` (`local-backup-1105` untouched, `complete/` untouched)

## status

| step | state |
|---|---|
| `midterm-final` tag | done |
| base image architecture check | done - arm64 |
| docker/ (Dockerfile, build_push.sh, run_robot.sh) | done |
| image build + push | done - `wj7777/limo_race:latest`, 1.74 GB |
| real/config defaults | done |
| real/diag scripts | done |
| sim verification in `limo_gazebo_humble` | done - all four scripts ran end to end |
| final commit + push | done |

## 1. files

### docker/
| file | what it does |
|---|---|
| `docker/Dockerfile` | `FROM yspark98/limo1_humble`, adds cartographer_ros, nav2_amcl, nav2_map_server, nav2_lifecycle_manager, ackermann_msgs, python3-numpy, python3-yaml and clears the apt cache |
| `docker/build_push.sh` | buildx + QEMU build for `linux/arm64`, loads the image, pushes `wj7777/limo_race:latest` and prints the final size; `--no-push` builds only |
| `docker/run_robot.sh` | reads `/proc/device-tree/model`, creates or re-enters the `limo_race` container; LIMO1 gets `/dev/ttyTHS1`, `/dev/ttyUSB0` and `/dev/bus/usb`, PRO gets no serial device and inherits the host `ROS_DOMAIN_ID` over host networking |

### real/config/
| file | what it does |
|---|---|
| `real/config/default_PRO.yaml` | PRO defaults: wheelbase 0.2 m, track 0.172 m, max inner steer 0.48869 rad, theoretical kappa 2.160 1/m, path kappa cap 1.40, speed cap 1.0 m/s, a_lat 1.4, a_long 0.6, diagnostic speed cap 0.3 m/s under its own `diag` key, and the `calib_warn` thresholds |
| `real/config/default_LIMO1.yaml` | the same numbers for LIMO1; the geometry and the driver clamp are identical, so only the model and description differ |

### real/diag/
| file | what it does |
|---|---|
| `real/diag/diaglib.py` | shared helpers: model detection, config loading, log-directory naming, the banner, the overall deadline, `--yes` prompts, the missing-topic record, and the publisher-filtered topic lookup |
| `real/diag/env_check.sh` | host facts (arch, nproc, memory, disk, L4T, docker, host ROS) and the ROS environment, reports missing packages with the install command only, `--pull` times a `docker pull` |
| `real/diag/topic_probe.py` | every topic's type, endpoints and 10 s average rate; `/scan` geometry and chassis-blocked beams; odom frames and covariance; who publishes `odom -> base_link` and whether two nodes do; IMU frame and standing gyro z bias; the full TF tree and the composed `base_link -> lidar`; `/limo_status` fields with an Ackermann verdict; `/cmd_vel` consumers and anything joystick or stop related. Writes `probe.json` and `probe.md` |
| `real/diag/ackermann_test.py` | the driving measurements: straight speed tracking and rise time, the commanded-vs-realized curvature sweep with saturation and left/right asymmetry, steering pull on a straight command, stopping distance, `--drift` lap closure for `/odom` and `/odom/filtered`, `--reverse` reverse driving and the forward/reverse deadtime, `--measure` tape-measured circle. Writes `ackermann_raw.csv`, `ackermann_test.json` and `summary.md` |
| `real/diag/quick_calib.py` | the ten-minute recheck of straight pull, max left/right realized curvature, speed tracking ratio and stopping distance against the config thresholds; warns only, never writes a value back. Writes `quick_calib.md` |
| `real/diag/bench_precompute.sh` | runs `complete/precompute_path.py` on `maps/track_newmap` from a copy in `logs/tmp/`, recording the wall and solver build time, the candidate lines, the verdict and the core count; `--per-candidate` times each candidate alone. Writes `bench_precompute.md` |
| `real/diag/record_bag.sh` | sqlite3 bag of `/scan /odom /odom/filtered /imu /tf /tf_static /cmd_vel /limo_status` with the model and timestamp in the name, skipping topics that do not exist; insurance only |
| `real/diag/README.md` | the practice session as one numbered line each, from `docker pull` through the PAT clone, bringup per model, the diagnostics in order, to pushing the logs to `robot-logs` |
| `real/diag/REPORT.md` | this report |

Safety built into every driving script: diagnostic speed cap 0.3 m/s raised only
by `--max-speed`, 4 s per test, ten zero commands on exit, SIGINT or exception,
2 s between tests, a prompt before the first move, and a refusal to drive when
`/limo_status` does not report Ackermann (`--force-mode` overrides, `--sim`
skips the check). Space limits under `--floor`: straight runs stop past 1.5 m of
odometry, sweeps stop before 2 pi of cumulative yaw, and every sweep step pauses
for repositioning.

## 2. simulator results

Run in the existing `limo_gazebo_humble` container, headless
(`roboracer_sim.launch.py rviz:=false gui:=false`, no `gzclient`). The simulator
was stopped and restarted between scripts to put the robot back on its spawn at
(0.000, 1.000) m. It is stopped now; the container is left running.

Committed artifacts live under `logs/SIM_<host>_<stamp>/`. Raw CSVs are
gitignored.

### topic_probe (`..._184623/probe.md`)

- 13 topics discovered, all four completion-condition scripts finished inside
  their time limits
- `/scan`: `laser_link`, -120.0 deg .. +120.0 deg, 0.334 deg increment, **720
  beams** (matching the angle span), range 0.200 .. 8.000 m, inf 5.56% of beams,
  no NaN, no zeros, 7.80 Hz
- one chassis-blocked beam run: index 311..350, 40 beams, -16.2 deg .. -3.2 deg
- `/odom`: `odom -> base_link`, 250.0 Hz, pose covariance diag
  `[1e-05, 1e-05, 1e12, 1e12, 1e12, 0.001]`
- `/tf`: 292.9 Hz from two nodes (`limo_ackermann_controller`,
  `robot_state_publisher`); `odom -> base_link` at 249.6 Hz with **0 stamp
  regressions and 0 repeated stamps**, so only one node publishes it. The probe
  still raises the two-publisher warning, which is the intended behaviour
- `base_link -> laser_link` composed from `/tf_static`: **[0.1236, 0.0000,
  -0.0100] m**, rotation [0, 0, 0] rad
- IMU: `/imu` is not published, so the probe measured `/imu_plugin/out`
  (`imu_link`, 416 samples), gyro z bias **0.00000 rad/s**, stdev 0.00002
- marked **missing**: `/imu`, `/odom/filtered`, `/limo_status` (not advertised)
  and `/cmd_vel` (advertised, no message) - exactly the simulator gap the task
  called for, and the script did not stop

### ackermann_test --floor --sim --yes --reverse (`..._183844/summary.md`)

Elapsed 217.4 s, 22 506 `/odom` and 9 711 IMU messages.

| v_cmd | v_odom | ratio | rise to 63% | odom distance |
|---|---|---|---|---|
| +0.10 | 0.100 | **1.000** | 0.142 s | 0.401 m |
| +0.20 | 0.037 | 0.187 | 0.181 s | 0.444 m |
| +0.30 | 0.022 | 0.073 | n/a | 0.223 m |

Only the v=0.10 run is a real measurement. The midterm track has no open
2 m x 2 m area: the robot reaches a wall about 0.4 m past the spawn, so every
later run is against an obstacle. Each of those is reported as **discarded**
with its measured speed, rather than as a number. All 24 curvature sweep runs,
both stopping-distance runs and the reverse runs were discarded this way. The
sweep, the saturation search, the left/right asymmetry, the stopping distance
and the deadtime therefore have **no valid simulator numbers** - what the run
proves is that the code path, the space limits, the per-step gating and the
reporting all work.

### quick_calib --sim --yes (`..._183750/quick_calib.md`)

Verdict **3 WARNING(S)**, nothing written back to the config.

- straight v=0.20: v_odom **0.182 m/s**, ratio **0.911** (inside 0.90..1.10),
  yaw rate **0.0117 rad/s** (inside the 0.05 limit) - both thresholds pass
- max curvature left and right at kappa_cmd 1.40: **discarded**, v_odom 0.056
  and 0.008 m/s, under 50% of the command. A 1.40 1/m circle is 1.43 m across
  and does not fit in the track corridor
- stopping distance at v=0.30: **discarded**, the robot never moved

An earlier run of the same script, before the speed-validity guard, reported
kappa 5.634 and 8.628 1/m against the 1.40 reference and then "found" a 42.0%
left/right asymmetry. Those numbers were pure artefacts of dividing a yaw rate
by a near-zero speed. That is what the guard now prevents.

### bench_precompute --per-candidate (`..._184251/bench_precompute.md`)

x86 host, **16 cores**, `maps/track_newmap.yaml`, solver copied into
`logs/tmp/` so `complete/global_path.npz` was never touched.

| run | wall s | solver build s | verdict | length m | max kappa | ideal lap s |
|---|---|---|---|---|---|---|
| full (`15:2,0:2,25:3`, parallel 1) | **50.40** | **49.73** | PASS | 42.71 | 1.389 | 42.71 |
| candidate `15:2` alone | 43.57 | 43.13 | PASS | 42.67 | 1.396 | 42.67 |
| candidate `0:2` alone | 42.93 | 42.49 | PASS | 42.71 | 1.389 | 42.71 |
| candidate `25:3` alone | 43.06 | 42.63 | PASS | 42.84 | 1.396 | 42.84 |

All three candidates passed inside the full run (body clearance 0.1624, 0.1360
and 0.1936 m, none under 8 cm). The full run costs about 7 s more than one
candidate alone, so the three candidates share most of their work rather than
costing 3x. Expect the Jetson to be several times slower; this number is the
x86 baseline to compare against.

## 3. image

- base `yspark98/limo1_humble`: single-manifest **linux/arm64**, so the build went ahead
- built `wj7777/limo_race:latest`: **arm64/linux, 1 738 335 688 bytes (1.74 GB)**
- push: **succeeded** (digest `sha256:3bcbf35f...`)
- the Docker Hub repository has to be flipped to public once in the web UI; the
  CLI cannot set repository visibility

## 4. unverified on the real robot

Nothing below could be checked from this machine. Check each one on the robot
before trusting a number that depends on it.

1. **`/limo_status` message type and field names.** The probe reads the type off
   the graph and dumps every field, so it adapts, but the Ackermann verdict
   assumes a field called `motion_mode` whose Ackermann value is `1`. That value
   lives in `limo_status.ackermann_motion_mode` in the config. Read the raw
   `motion_mode` in `probe.md` on the robot and fix the config if it differs -
   `ackermann_test` and `quick_calib` refuse to drive on a mismatch
   (`--force-mode` overrides).
2. **Whether `/imu` is the real topic name.** Gazebo publishes
   `/imu_plugin/out`, so the scripts now fall back to any `sensor_msgs/msg/Imu`
   topic that has a publisher. On the robot confirm the name in `probe.md`.
3. **Whether the PRO runs bringup on the host or in a container.** `run_robot.sh`
   assumes the host for PRO: it maps no serial device and only shares topics over
   host networking and the inherited `ROS_DOMAIN_ID`. If PRO bringup turns out to
   be containerised, pass `--model LIMO1` to get the device mappings, or add them.
4. **`/dev/ttyTHS1` and `/dev/ttyUSB0` existing on LIMO1.** The script warns and
   skips a missing device instead of failing; the warning has not been seen for
   real.
5. **Every driving number.** The simulator has no open 2 m x 2 m area, so the
   curvature sweep, the stopping distance, the drift test, the reverse tests and
   the deadtime have all run as code but none has produced a trustworthy
   measurement. The first real numbers will come from the robot.
6. **`run_robot.sh` itself.** It was never executed - there is no arm64 machine
   here. The image it runs was built and pushed, but the container has not been
   created once.
7. **`env_check.sh` on a Tegra board.** The L4T and `nproc`/memory branches were
   exercised on an x86 host only; `/etc/nv_tegra_release` was reported missing,
   which is the non-Tegra path.
8. **`docker pull` time on the robot** (`env_check.sh --pull`), and whether the
   Docker Hub repository is actually public - the CLI cannot set visibility, so
   flip it once in the web UI.
9. **The Ackermann inner-angle clamp.** `kappa_max_theoretical: 2.160` 1/m in the
   config is derived from the driver source (L=0.2, track=0.172, inner clamp
   0.48869 rad), not measured. The curvature sweep up to `kappa_cmd` 2.2 is what
   checks it.

## 5. skipped steps

- **Timing the solver per candidate on an arm64 board.** `bench_precompute.sh`
  ran on this x86 host. The Jetson numbers will be several times larger and have
  to be measured on the robot.
- **An empty-world Gazebo run to get real driving numbers.** Tried once:
  `roboracer_sim.launch.py world:=/usr/share/gazebo-11/worlds/empty.world`
  starts `gzserver` but `spawn_entity.py` then hangs, most likely on the Gazebo
  model database fetch for `ground_plane`/`sun`. Abandoned after one attempt
  rather than retried, and the race-track world was restored.
- **`--drift` and `--measure` in the simulator.** Both need a human to move the
  robot onto a floor mark and to read a tape measure, so `--yes` cannot stand in
  for the operator. The code paths run, but there is nothing to verify.
- **Testing `record_bag.sh` by recording a bag.** It was syntax-checked and its
  topic filter logic reviewed, but no bag was recorded, to avoid writing a large
  file into the repository.

## 6. judgement calls

1. **`--load` plus `docker push`, not `buildx --push`.** The default buildx
   driver cannot export straight to a registry, and the alternative was creating
   a `docker-container` builder. Building one arm64 platform, loading it and
   pushing keeps the local image inspectable and creates nothing extra.
2. **`run_robot.sh` uses `-it` only when stdin is a terminal.** It has to give
   you a shell on the robot, but it also has to be safe to call from a script, so
   the TTY flags are conditional.
3. **Discarding a measurement when the robot does not reach the commanded
   speed.** `kappa = yaw_rate / v` explodes as `v` goes to zero: the first
   simulator run reported 5.6 and 8.6 1/m against a 1.40 reference and then
   "flagged" a 42% left/right asymmetry, all from a robot pressed against a
   wall. Any run whose measured speed is under `diag.min_speed_fraction` (0.5) of
   the command is now reported as discarded with the reason, and is left out of
   the summary and the thresholds. This matters on the robot too - a blocked
   wheel or heavy slip looks the same.
4. **Falling back to any published IMU topic.** The configured `/imu` does not
   exist in Gazebo. The lookup only accepts a topic that has a publisher,
   because a script's own subscription otherwise makes `/imu` look present.
5. **Refusing to drive without `/limo_status`, overridable.** Not being able to
   confirm Ackermann mode is treated the same as the wrong mode. `--force-mode`
   exists because a missing topic should not make the robot untestable.
6. **`motion_mode == 1` as Ackermann.** Taken from the Agilex driver convention
   and put in the config rather than the code, and the raw value is always
   printed, so it is one edit if it turns out to be different.
7. **A shared `diaglib.py`.** The model banner, the deadline, the `--yes`
   prompts and the missing-topic record are identical in four scripts; one copy
   keeps them from drifting apart. `quick_calib.py` imports the measurement
   routines from `ackermann_test.py` for the same reason.
8. **A 0.5 m/s cap behind `--fast`, instead of inside the 0.3 default.** The
   v=0.5 straight test needs the cap raised, so `--fast` raises it to
   `diag.speed_max_fast_mps` automatically rather than making you pass two flags.
9. **`bench_precompute.sh --per-candidate` is opt-in.** The full run already
   prints a line per candidate; timing each one on its own multiplies the
   runtime, which is worth it on the Jetson but not by default.
10. **`logs/` summaries committed to `main`, raw data not.** `.gitignore` now
    drops `logs/tmp/`, `logs/bags/`, `*.db3` and `logs/**/*.csv`, so the
    Markdown and JSON summaries can be committed with a plain `git add`.
