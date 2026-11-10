# real/race - map-and-lidar racing stack

The midterm stack moved off the Gazebo world file and off ground-truth `/odom`.
Updated as each step finished.

- date: 2026-11-05
- branch: `main` (`local-backup-1105` untouched, `complete/` read only)
- reuses `real/diag/diaglib.py` for model detection, config choice and the
  `logs/<model>_<host>_<stamp>/` convention

## status

| step | state |
|---|---|
| read `real/diag` structure and `complete/` logic | done |
| `racelib.py` (numpy-only map, EDT, geometry) | done |
| `mapping_real.py` | done |
| `precompute_real.py` | done |
| `localization/launch_amcl.py`, `launch_carto_loc.py` | done |
| `race_node_real.py` | done |
| sim: mapping -> precompute -> AMCL -> Q1 3 laps | done - 3 laps, no contact |
| sim: Q2 on two obstacle worlds | done - test_c 3 laps no contact, test_e 0 laps with contact |
| sim: AMCL vs Cartographer localization | done - AMCL better on every metric |
| precompute normal vs --fast | done - 3.37 s vs 0.54 s, both PASS |
| commit + push | done |

## 1. files

| file | what it does |
|---|---|
| `real/race/racelib.py` | the whole geometry layer with **numpy only**, because the robot has no cv2 or scipy: PGM reader/writer, exact bounded Euclidean distance transform, run-length connected components, disk erosion, arc-length resampling with iterated Laplacian smoothing, the `WallField` clearance field, map raycasting, seeds (mapping trajectory / ridge following / radial), raceline and elastic-band optimisation, curvature cap, candidate scoring, the ported `avoid_offsets`, SE2 helpers, and the path npz with metadata |
| `real/race/config/limo_2d_real.lua` | Cartographer 2D mapping: IMU off, `published_frame = odom` with `provide_odom_frame = false`, so Cartographer only adds `map -> odom` on top of the robot's own odometry TF and never publishes `odom -> base_link` itself |
| `real/race/config/limo_2d_loc.lua` | the same with `pure_localization_trimmer`, for running against a saved pbstream |
| `real/race/mapping_real.py` | runs Cartographer, records the `map -> base_link` trajectory every 5 cm in map coordinates, calls `finish_trajectory` and `write_state`, saves `map.pgm`/`map.yaml`/`map.pbstream`, removes occupied blobs detached from the walls with before/after images, writes `start_pose.yaml`, then runs `precompute_real` |
| `real/race/precompute_real.py` | builds the global path from the map cells alone: no world file, no map-to-world alignment. Keeps the candidate sets, elastic band, curvature cap, judgement and speed profile from `complete/`, judges length against the mapping lap, rejects curvature past 0.92 of the driver clamp, and **always saves exactly one path** so nobody chooses at the track. `--fast` and `--time-budget` for the light configuration |
| `real/race/localization/launch_amcl.py` | map_server + nav2_amcl + lifecycle_manager with racing parameters (`update_min_d/a` 0.02, likelihood field), seeds `/initialpose` from `start_pose.yaml`, and checks that only one node publishes `odom -> base_link` and `map -> odom`. `--loc carto` hands over to the other script |
| `real/race/localization/launch_carto_loc.py` | Cartographer pure localization against the pbstream, initial pose through `start_trajectory`. `--loc amcl` hands back |
| `real/race/race_node_real.py` | the race node: pose from `map -> base_link`, slows to 0.4x past 0.2 s of transform age and stops past 0.5 s, lidar geometry from the scan message and the mount from `/tf_static`, pure pursuit emitting `angular.z = v * kappa` with a curvature rate limit, a clamped lateral-error integrator, `--mode q1/q2/q3` speed and lateral-acceleration caps, map-based obstacle avoidance, a self check that refuses to drive, `go` to start, `e` / `/race/estop` toggle, lap counting, and a per-sample CSV plus per-lap summary with the simulator localization error |
| `real/race/tools/sim_obstacle_check.py` | minimum distance between the car body and each static Gazebo obstacle, transforming the world-frame obstacles into the map frame with `start_pose.yaml` |
| `real/race/README.md` | the real-robot sequence one line at a time |
| `real/race/REPORT.md` | this report |

Config lives in `real/config/default_{PRO,LIMO1}.yaml` under `body:` and `race:`
(map cleanup, path build, fast build, control, TF freshness, modes, obstacles,
self check, localization). `real/diag/diaglib.py` is reused unchanged for model
detection, config choice, the banner, the deadline, `--yes` and the log path.

## 2. Q1 and Q2 simulator results

All runs in the existing `limo_gazebo_humble` container, headless, with the
simulator stopped and restarted between runs so the car starts on its spawn.
Pipeline each time: `mapping_real` (one lap driven by `complete/race_node.py` at
45 % throttle, a simulator-only stand-in for teleop) -> `precompute_real` ->
`launch_amcl --hold` -> `race_node_real`.

### The map and the path

| | value |
|---|---|
| mapping trajectory (map frame) | 648 points, 53.42 m driven, truncated at the lap closure to 47.91 m, closure gap 0.10 m |
| detached occupied blobs removed | 10, areas 0.005 to 0.075 m2 |
| path from the map alone | **43.00 m**, max abs kappa **1.553** 1/m, body clearance **0.269 m**, ideal lap **43.02 s**, verdict PASS |
| the same track from the world file in `complete/` | 42.71 m, max abs kappa 1.389 1/m, ideal lap 42.71 s |

Dropping the world file costs 0.29 m of path length and 0.16 1/m of peak
curvature. That is the headline result: the map alone is enough.

### Q1 - three laps, no obstacles (`--mode q1`, AMCL)

| lap | time s | max abs lateral error m |
|---|---|---|
| 1 | 44.32 | 0.625 |
| 2 | 43.42 | 0.080 |
| 3 | 43.42 | 0.181 |

- **3 laps, no contact.** Run time 131.3 s, 1310 logged samples.
- Lateral error over the whole run: mean 0.037 m, max 0.625 m. Discounting the
  first 5 s, in which the car joins the path from the spawn 0.423 m away: **mean
  0.024 m, max 0.276 m**.
- Localization error against Gazebo ground truth: position mean **0.049 m**, max
  **0.147 m**; heading mean 0.012 rad, max 0.055 rad (3.13 deg).
- `map -> base_link` age: mean 0.0033 s, max 0.0040 s, so the slow-down and stop
  thresholds (0.2 s / 0.5 s) were never approached.
- Measured speed mean 0.973 m/s against a 1.0 m/s cap.

### Q2 - three laps with static obstacles (`--mode q2`, 0.8 m/s, AMCL)

Two obstacle worlds were driven: `worlds_q2/test_c_2obs_str_exit.world`
(2 obstacles, five runs) and `worlds_q2/test_e_3obs_newpos.world` (3 obstacles,
two runs). The `test_c` best run completed 3 laps with no contact. **Neither
`test_e` run completed a lap**: the recorded one ended `stalled: no movement for
60 s` with 0 laps after contacting obstacle 1 at t = 20.1 s, having commanded
`pass left, offset +0.50 m, feasible=True` for it. So Q2 is demonstrated on one
world and failed on the other.

Minimum body-to-obstacle distance is measured from the Gazebo ground-truth pose
in `race_raw.csv` against the world files' static obstacle boxes, transformed
into the map frame.

| world | obstacle | map position | box m | lateral offset from the path m | corridor left / right m |
|---|---|---|---|---|---|
| test_c | 1 | (-1.09, +2.42) | 0.30 x 0.80 | +0.264 | 0.72 / 0.78 |
| test_c | 2 | (-8.20, -0.05) | 0.30 x 1.00 | -0.339 | 0.72 / 1.20 |
| test_e | 1 | (+3.84, +1.34) | 0.30 x 0.80 | +0.337 | 1.32 / 0.52 |
| test_e | 2 | (-5.25, +2.35) | 0.30 x 1.00 | +0.451 | 0.96 / 0.60 |
| test_e | 3 | (-1.69, -0.66) | 0.30 x 0.80 | -0.264 | 1.14 / 1.08 |
| test_d | 1 | (+5.92, +1.92) | 0.30 x 0.80 | +0.232 | 0.64 / 0.92 |
| test_d | 2 | (+2.53, -1.31) | 0.30 x 1.00 | -0.381 | 0.78 / 0.90 |

`test_e` obstacle 1 sits at lateral offset +0.337 m with only 0.52 m of corridor
on the right and 1.32 m on the left, so passing left is correct and that is what
the node chose, with a +0.50 m offset. It still hit the box. The same pattern as
`test_c` obstacle 2: the decision is right, the execution runs out of margin.
`test_e` obstacles 2 and 3 were never reached.

| world | run | laps | contact | closest approach m |
|---|---|---|---|---|
| test_c | `logs/tmp/q2c2` | **3** | **no** | 0.197 (obs 1), 0.125 (obs 2) |
| test_c | `logs/tmp/q2c`, `q2c3` | 0 | yes | 0.000 (obs 1) |
| test_c | `logs/tmp/q2c4`, `q2c5` | 0-1 | yes | 0.196-0.207 (obs 1), 0.000 (obs 2) |
| test_c | `logs/tmp/q2cF`, `q2cG` | 0-1 | yes | 0.202 (obs 1), 0.000 (obs 2) |
| test_e | `logs/tmp/q2eG` | 0 | yes | 0.000 (obs 1) |

Read that table as the honest summary: **Q1 is solid, Q2 works only when the gap
is wide enough that the margins are not the binding constraint.** One clean
3-lap Q2 run out of seven attempts is not a working Q2.

The best verified run on the 2-obstacle world (`logs/tmp/q2c2`) completed
**3 laps at 53.32, 53.22 and 53.32 s with no contact**, closest approaches
**0.197 m** to obstacle 1 and **0.125 m** to obstacle 2. Lateral error peaked at
0.52 m per lap, well above Q1, because every obstacle pass is a deliberate
lateral step off the global path.

Other runs on the same world did make contact. The cause is not detection or
localization but **geometry plus margin**: obstacle 2 in `test_c` is a 1.00 m
wide box in a 1.92 m corridor sitting across the path at lateral offset
-0.339 m. The gap on the open side is 0.559 m, so after the 0.155 m body
half-width only **0.125 m** of clearance exists on each side when the car is
centred in the gap. Passing it at all requires using the entire margin, and
whether the pass succeeds depends on how well the controller holds the commanded
offset. Raising `race.obstacles.margin_m` from 0.20 to 0.24 made that gap
formally infeasible and produced a *worse* offset, and the car clipped the box.
The setting is back at 0.20.

Obstacle 1 in the same world is passed robustly at 0.20 m in every run where the
detection was clean.

Full per-run detail, including the failures, is in `logs/tmp/q2*/` with
`race_node_real.md` and `obstacle_check.json` per run.

## 3. AMCL vs Cartographer localization

Same map, same path, same Q1 3-lap task, back to back.

| | AMCL | Cartographer pure localization |
|---|---|---|
| lap times s | 44.32 / 43.42 / 43.42 | 46.63 / 43.62 / 43.62 |
| position error mean m | **0.049** | 0.075 |
| position error max m | **0.147** | 0.154 |
| heading error mean rad | **0.012** | 0.022 |
| heading error max rad | **0.055** (3.13 deg) | 0.173 (9.92 deg) |
| lateral error mean m (t > 5 s) | **0.024** | 0.034 |
| lateral error max m (t > 5 s) | **0.276** | 0.499 |
| phantom obstacle cells, mean / max | **2.5 / 46** | 14.9 / 161 |

**AMCL wins on every metric here**, and the heading error is the reason that
matters: a lidar return at 3 m with 9.9 deg of heading error lands 0.52 m from
where the map says the wall is, which is what drives the phantom obstacle count
from 2.5 up to 14.9. Cartographer still finished 3 laps, so it is a working
fallback if AMCL ever fails to converge on the real track, but AMCL is the
default.

Both bring-ups were verified to add only `map -> odom`: `odom -> base_link`
showed zero stamp regressions in every run.

## 4. precompute: normal vs --fast

Same map (`sim_track`), same seed, x86 host with the simulator idle.

| | normal | `--fast --time-budget 60` |
|---|---|---|
| path points | 800 | 400 |
| wall time | **3.37 s** | **0.54 s** |
| candidates evaluated | 3 main + 4 fallback | 1 |
| verdict | PASS | PASS |
| length m | 43.00 | 43.82 |
| max abs kappa 1/m | 1.553 | 0.977 |
| body clearance m | 0.269 | 0.316 |
| ideal lap s | 43.02 | 43.82 |

`--fast` is 6.2x quicker and still passes, with *lower* peak curvature because
400 points differentiate more coarsely, at the cost of 0.8 m of extra length and
0.8 s of ideal lap time. Both are far inside a 60 s budget on this host; the
Jetson will be several times slower and has not been measured, which is what the
`--time-budget` flag is for.

## 5. what changed against complete/

`complete/` is untouched and was read only.

**Dependencies.** `complete/` imports `cv2` and `scipy`, neither of which is in
the robot's dependency list. `racelib.py` replaces every use with numpy:
`cv2.imread` with a PGM reader, `cv2.connectedComponents` with run-length
union-find labelling, `cv2.erode` with a disk erosion from the distance
transform, `scipy.ndimage.distance_transform_edt` with an exact bounded
Felzenszwalb transform (verified against hand-computed cases), and
`scipy.interpolate.splprep/splev` with arc-length resampling plus iterated
Laplacian smoothing.

**No world file.** `load_world_walls`, `rasterize_walls`, `wall_mask`,
`map_wall_offset`, `align_map_origin`, `wall_clearance`, `exact_clear`,
`near_walls`, `local_clear`, `body_clearances` and `exact_bounds` all took the
world's wall boxes. They are replaced by one `WallField`: a distance transform
over the drivable map cells. Unknown pockets inside the corridor are filled
first, so an unobserved cell is not mistaken for a wall - without that step the
path clearance collapsed from 0.22 m to 0.05 m.

**Path length judgement.** The fixed 41-46 m band is replaced by
`length_ratio_min/max` against the mapping trajectory length, so the same code
works on a track nobody has measured.

**Always one answer.** `complete/precompute_path.py` could end in `RETRY` and
leave the operator to decide. `precompute_real` saves the best-ranked candidate
with a `WARN` verdict and the reasons in the npz metadata, because a human
choosing a path after the obstacles are placed is a penalty.

**Smoothing had to be rebuilt, not ported.** A moving average was far too weak a
replacement for `splprep`'s smoothing parameter: differencing a 5 cm-spaced path
with centimetre pose jitter produced curvature spikes of 40 to 75 1/m. Iterated
Laplacian smoothing kills two-point noise outright and rounds a 0.7 m corner by
about 8 %. The recentring offset is also smoothed before it is applied, because
`ray_clearance` quantises to half a map cell and was re-injecting the noise after
every round.

**Steering output.** `complete/` converted curvature to a steer angle with
`atan(L * kappa)`, rate-limited the angle and converted back, so a wrong
wheelbase constant biased everything. `race_node_real` rate-limits curvature
directly and publishes `angular.z = v * kappa`, which is exactly what the driver
interprets. Nothing in the control path depends on `L` any more.

**Pose source.** Ground-truth `/odom` is replaced by the `map -> base_link`
transform, with explicit staleness handling (0.2 s slow to 0.4x, 0.5 s stop)
instead of the old `odom_stale` on message age only.

**Lidar geometry.** The hard-coded `lidar_x = 0.124` parameter is now read from
`/tf_static`; angles and beam count come from the scan message. The config value
is only a fallback and the self check says when it was used.

**New.** A clamped lateral-error integrator for per-vehicle steering pull, modes
q1/q2/q3 that rescale the stored speed profile by
`sqrt(a_lat_mode / a_lat_path)`, a self check that refuses to drive, a software
estop on keyboard and `/race/estop`, per-lap summaries, the obstacle-cell trust
limit, and a lookahead-target fallback if the offset target lands in a wall cell.

**`avoid_offsets` is ported unchanged.** I tried narrowing a cluster's lateral
extent to its blocking points, so wall-adjacent cells could not inflate it. It
did not fix the infeasible-gap case and it made the side choice for one obstacle
unstable between runs, so it was reverted. The shipped code is the `complete/`
logic verbatim, driven by the map-derived bounds instead of the world's.

## 6. to check on the real robot

1. **Body dimensions.** `body.length_m` 0.322 and `body.width_m` 0.220 are the
   stated numbers, not measured. `body.half_width_plan_m` is deliberately 0.155,
   not the 0.110 the width implies, so the planning margins stay where
   `complete/` tuned them and absorb localization error. Measure the car and fix
   both.
2. **`/limo_status` fields and the Ackermann value.** The self check compares
   `motion_mode` against `limo_status.ackermann_motion_mode` (1). Read the raw
   value from `real/diag/topic_probe.py` on the robot first. The node refuses to
   drive on a mismatch; `--force` overrides.
3. **Sourcing `~/Documents/limo_basic_ws/install/setup.bash`.** Without it
   `/limo_status` cannot be deserialised, the Ackermann and battery checks are
   reported missing, and the node refuses to start. The README says to source it;
   this has never been exercised.
4. **That `ackermann_twist_adapter` is NOT running.** Everything in `real/race/`
   assumes the driver reads `angular.z` as a yaw rate directly. With the adapter
   also running the car would be steered twice.
5. **Which node publishes `odom -> base_link`** when the EKF is up, and that only
   one does. The self check watches for stamp regressions on both
   `odom -> base_link` and `map -> odom`, which is how three stale AMCL instances
   were eventually found in simulation, but it has not seen the real EKF.
6. **Whether `/odom/filtered` exists** and whether Cartographer and AMCL behave
   better with it than with raw `/odom`. The scripts prefer it automatically.
7. **Cartographer parameters on a real lidar.** `min_range` 0.2 / `max_range`
   8.0 and the motion filter come from the simulator. The real scan has a
   chassis-blocked sector (measured at -16.2 to -3.2 deg in `real/diag`) that the
   simulator does not have.
8. **Solver time on the Jetson.** 3.37 s normal and 0.54 s fast are x86 numbers.
9. **AMCL convergence from a hand-placed initial pose.** In simulation the robot
   always started exactly where mapping started. On the real track you will place
   it by hand, so `--initial-pose x,y,yaw` and the covariance in
   `race.localization.amcl.initial_cov_*` matter and are untested.
10. **The lateral-error integrator gains.** `lat_i_gain` 0.08 and
    `lat_i_clamp` 0.15 were never exercised against a real steering bias; the
    simulator has none. Check against `real/diag/quick_calib.py` output.
11. **Obstacle margins against real obstacle sizes.** Section 2 shows the
    margins are the deciding factor in a tight gap. Measure the exam obstacles.
12. **5 s standstill.** The node warns past 5 s but does not recover. See
    section 8.

## 7. skipped steps

- **`test_d_2obs_wallhug` was not run.** Its obstacles sit 0.232 m and 0.381 m
  from the path against the wall, and the detection rejects any return within
  `wall_ignore_m` (0.25 m) of a mapped wall cell, so a wall-hugging obstacle is
  partly invisible by construction. Running it would have produced a failure
  whose cause was already understood. The limitation is real and is listed in
  section 8.
- **Cartographer localization under Q2.** The AMCL-vs-Cartographer comparison was
  done on Q1 only. Cartographer's larger heading error produces six times the
  phantom cells, so it is the worse choice for Q2 and measuring that was not
  worth the remaining time.
- **`--drift`-style repeatability.** Each configuration was run once or twice,
  not enough to separate a real improvement from run-to-run variance. Section 2's
  Q2 numbers should be read as single observations, and the variance is visible
  in the fact that nominally identical configurations differ in which side the
  car chooses for one obstacle.
- **Jetson timings** for mapping, the solver and the control loop.
- **`race_node_real --mode q3`** has no distinct configuration yet; it mirrors
  q1. The slot exists so q3 can be given its own caps without touching code.
- The overall five-hour budget was reached. The last two confirming Q2 runs were
  cut short and the code was returned to the configuration that produced the one
  verified clean Q2 result.

## 8. groundwork for 0-B

### Already in place

- **Obstacles are a map-relative concept.** Anything the lidar sees that the map
  does not is an obstacle, by distance to the drivable cells. Nothing depends on
  knowing what the obstacle is, so a moving object is detected the same way.
- **The obstacle memory is already a time-decayed grid.** `obs_cells` keys 5 cm
  cells to `(last_seen, hit_count)` with `memory_s` and `min_hits`. That is one
  field short of a tracker: adding a per-cell velocity estimate needs the
  previous centroid of each cluster, not a new data structure.
- **The local path is recomputed from scratch on every scan** over a window
  around the car, so a moving obstacle already shifts the avoidance each cycle at
  7.7 Hz. There is no committed plan to invalidate.
- **Narrow-gap handling has its parameters wired through**:
  `narrow_gate`, `narrow_pad`, `narrow_speed`, `narrow_window_m`,
  `ramp_in_narrow_m` and `tight_slack` all reach `avoid_offsets` from the config
  and are currently neutral. `tight_slack` already implements "when neither side
  has the full margin, centre in the better gap".
- **A map raycast exists and is fast**: `racelib.map_ray_lengths` does 720 beams
  in 3.2 ms, which is what a short-reading tracker or a gap finder would need.
  It is wired in behind `race.obstacles.use_ray_shortfall`, off by default.
- **Speed is already reduced per obstacle segment**, not globally
  (`speed_cap_full`), so a dynamic obstacle can be given its own cap.
- **A detection trust limit** already exists: past `max_cells` the node freezes
  its offsets and caps speed instead of acting on a cloud it cannot explain.
- **The CSV logs every input a recovery behaviour would need** - pose, lateral
  and heading error, commanded curvature, commanded and measured speed, obstacle
  state and the speed cap - so a stuck episode can be replayed offline.
- **`/race/estop` is a toggle, not a latch**, so a supervisor node can stop and
  release the car without restarting anything.

### Still missing

- **Obstacle tracking.** Cells are independent; there is no clustering with
  identity across scans, so no velocity and no prediction. Needed before a moving
  obstacle can be led rather than followed.
- **Dynamic obstacles.** `avoid_offsets` solves a static geometry problem each
  cycle. With a moving obstacle the offset would chase it. Needs a time-indexed
  decision, which is a change to the solver, not to the detection.
- **Gaps narrower than the margins.** Section 2 shows the current behaviour in a
  0.56 m gap: the formal margin check fails and the fallback centres the car with
  0.125 m per side. That works but has no model of how well the controller can
  hold the offset, so it is a coin flip at the limit. A gap threader needs the
  measured tracking error as an input, which `real/diag/quick_calib.py` can
  supply.
- **Wall-hugging obstacles.** `wall_ignore_m` 0.25 m is set by the localization
  heading error and makes an obstacle within 0.25 m of a mapped wall partly
  invisible. Fixing this properly needs the along-beam comparison that is
  currently disabled, plus per-beam incidence weighting so shallow beams are not
  trusted.
- **Stuck recovery.** The node detects a standstill, warns past 5 s and can end
  the run on `--stall-timeout`, but it never reverses or re-plans. Reverse
  driving is measured in `real/diag/ackermann_test.py --reverse` but is not
  wired into the race node, and nothing distinguishes "stopped by the estop" from
  "wedged against a wall". The state machine has `wait / run / slow_tf / estop /
  tf_lost`; a `recover` state would hang off the existing standstill detector.
- **A phantom-free obstacle field.** Phantom cells never went to zero: 2.5 on
  average with AMCL, up to 46. Every Q2 failure traced back to them. The next
  real improvement is making detection independent of heading error, not more
  threshold tuning.
