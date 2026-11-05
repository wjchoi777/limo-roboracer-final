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
| sim verification in `limo_gazebo_humble` | pending |
| final commit + push | pending |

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

(filled in at the end)

## 3. image

- base `yspark98/limo1_humble`: single-manifest **linux/arm64**, so the build went ahead
- built `wj7777/limo_race:latest`: **arm64/linux, 1 738 335 688 bytes (1.74 GB)**
- push: **succeeded** (digest `sha256:3bcbf35f...`)
- the Docker Hub repository has to be flipped to public once in the web UI; the
  CLI cannot set repository visibility

## 4. unverified on the real robot

(filled in at the end)

## 5. skipped steps

(filled in at the end)

## 6. judgement calls

(filled in at the end)
