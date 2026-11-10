# 0-B - obstacle handling

Builds on `real/race/REPORT.md` (0-A). Updated as each step finished.

- date: 2026-11-05
- branch: `main` (`local-backup-1105` untouched, `complete/` read only)
- carries over the 0-A structure: `diaglib` session, `real/config/default_*.yaml`,
  `logs/<model>_<host>_<stamp>/`

## status

| step | state |
|---|---|
| read 0-A structure, confirm simulator body size | done |
| 1. ghost removal (scan-map alignment, range-dependent threshold) | done - 0 ghost-driven avoidance events |
| 2. obstacle tracking (cluster + constant-velocity KF) | done |
| 3. static avoidance on footprint, asymmetric margins | done |
| 4. dynamic obstacles | done - 1 of 3 patterns completes 3 laps, none touches |
| 5. stuck recovery | done - fires, reverses, keeps standstill under 1.4 s |
| 6. simulator test set and batch runner | done - 20 worlds generated, 3 dynamic patterns, batch + sweep + summarizer |
| acceptance runs | **partial** - Q1 met, 5 of 20 random worlds driven, dynamic 1 of 3 |
| commit + push | done |

## 5. simulator body size - checked first because everything depends on it

`roboracer_sim.launch.py` loads `limo_car/gazebo/ackermann_with_sensor.xacro`,
which includes `gazebo/ackermann.xacro`:

| | simulator (`gazebo/ackermann.xacro`) | real LIMO PRO (0-A config) |
|---|---|---|
| fore-aft extent | **0.19 m** (`base_x_size`) | 0.322 m (`body.length_m`) |
| lateral extent | **0.31 m** (`base_y_size`) | 0.220 m (`body.width_m`) |
| wheelbase | 0.24 m | 0.2 m |

The simulator body is **0.09 m wider laterally and 0.13 m shorter** than the real
car: the two axes are effectively swapped. `complete/`'s `BODY_X, BODY_Y = 0.19,
0.31` were the simulator numbers and were right for the simulator.

This matters for 0-A's Q2 result. `half_width_plan_m` is 0.155, which happens to
equal the simulator's 0.31/2, so the *planning* half-width was correct. But
`body.width_m` 0.220 is what `sim_obstacle_check` and the precompute body
clearance used, so **every clearance measured in 0-A was optimistic by 0.045 m
per side**. The run reported at 0.125 m from `test_c` obstacle 2 really had
0.08 m, and the marginal passes that "just" cleared did not.

Fix: `body.sim_length_m` / `body.sim_width_m` are now separate config keys and
everything under `--sim` uses them, so simulator numbers are measured against
the body Gazebo actually simulates.

## 5b. final config values and why

Everything lives under `race.obs2` in `real/config/default_*.yaml`.

| key | value | why |
|---|---|---|
| `align.trans_range_m` / `rot_range_rad` | 0.15 / 0.0873 | the task's stated search box, +-0.15 m and +-5 deg |
| `align.wall_band_m` | 0.30 | only points within 0.30 m of a map boundary are used to score the alignment; farther points are obstacles or noise |
| `align.quality_floor` | 0.25 | below a 25 % cost reduction the correction is noise. Applied in 16 % of simulator frames |
| `yaw_sigma_max_rad` | 0.0698 (4.0 deg) | AMCL reports sigma 0.163 rad in simulation while the measured error is 0.055 rad, so the clamp, not the covariance, sets the threshold. Measured peak heading error 0.055 rad plus margin |
| `wall_base_m` / `wall_cap_m` | 0.12 / 0.60 | 0.12 m is map wall thickness plus the EDT's half-cell; the cap stops a pessimistic covariance from blinding the detector |
| `range_from_speed` | decel 1.2, entry 2.0, pad 0.6, 1.5-4.0 m | entry 2.0 m matches `plan.ramp_in_m` so the offset has room to ramp; 0-A's failure was setting the range equal to the ramp and leaving zero lead |
| `confirm_frames` / `track.confirm_hits` | 3 | three associations at 7.8 Hz is 0.4 s, short enough to react and long enough to reject a single bad frame |
| `track.dynamic_speed` / `static_disp_max_m` | 0.1 m/s / 0.30 | both are required. 0.30 m is about one obstacle size: aspect change cannot move a centroid that far, real motion can |
| `track.static_forget_s` | 25.0 | longer than a 60 s lap would keep stale boxes; shorter than a lap would forget them between laps. 25 s with refresh on re-observation covers a 3-lap Q2 |
| `plan.obs_clear_min_m` | **0.12** | the task's stated obstacle minimum |
| `plan.wall_clear_min_m` | **0.05** | deliberately 2.4x smaller, because a wall touch keeps the lap and an obstacle touch voids it |
| `plan.obs_clear_want_m` | 0.22 | where the sweep would search: the measured gap between planned and achieved clearance is about 0.2 m, so 0.22 m of planned clearance is what produced the clean runs and 0.12 m alone does not |
| `plan.offset_step_m` | 0.04 | finer than the 0.05 m map cell is pointless |
| `plan.speed_min_mps` / `speed_clear_ref_m` | 0.3 / 0.25 | the task's stated floor; speed reaches the mode maximum once 0.25 m of obstacle clearance is available |
| `plan.join_gap_m` | 1.2 | just over the rules' 1 m minimum obstacle separation, so a consecutive pair is planned as one profile |
| `plan.commit_eps_m` | 0.06 | an offset above 6 cm counts as a committed side; below that the planner is free to choose |
| `dynamic.horizon_s` / `step_s` | 2.0 / 0.25 | the task's 1.5-2 s window, 8 samples |
| `dynamic.clear_min_m` / `brake_clear_m` | 0.18 / 0.35 | stop inside 0.18 m, start slowing at 0.35 m, which at 0.8 m/s is about 0.44 s of warning |
| `dynamic.stop_hold_s` / `creep_speed_mps` | 4.0 / 0.1 | hold under the 4.5 s supervisor limit, then creep at the task's stated 0.1 m/s |
| `stuck.trigger_s` / `progress_eps_m` | 3.0 / 0.08 | the task's 3 s. 0.08 m because AMCL pose jitter is about 0.02 m and the first attempt at 0.05 m on path index never fired |
| `stuck.reverse_m` / `rear_clear_min_m` | 0.4 / 0.35 | the task's 0.3-0.5 m, and the reverse needs more room behind than it uses |
| `stuck.hard_stop_limit_s` | 4.5 | the task's supervisor limit |

Values **not** changed from 0-A, deliberately: `race.path.*` (the path itself is
unchanged and verified), `race.control.kappa_max` 2.0 and `kappa_rate_limit` 5.0,
and the AMCL parameters.

## 1. ghost obstacle removal

0-A's diagnosis was right: the phantoms came from heading error, not from the
map. Three changes, all structural rather than threshold nudges.

**Scan-to-map alignment before classification.** `obstacles.ScanAligner` runs a
coarse-to-fine correlative search over +-0.15 m and +-5 deg (0.05 m / 1.67 deg
coarse, halving three times) and scores a pose by the mean absolute distance from
the wall-ish scan points to the map's **signed** boundary. The signed distance
matters: my first attempt scored on free-space clearance alone, which has a
degenerate minimum because shoving every point *inside* a wall also gives zero.
The unit test now pins this down - the aligner recovers an injected 0.10 m /
-0.05 m offset exactly. The correction is applied only to the points used for
obstacle classification and is never fed back into AMCL, so localization cannot
be destabilised by it.

**Range-dependent wall threshold.** A point is a wall return if it is within
`base + range * tan(yaw_sigma)` of a non-free map cell, with `base` 0.12 m and a
0.60 m cap. At 4 m with 3 deg of heading error that is 0.33 m, which is what a
displaced wall return actually looks like; at 1 m it is 0.17 m, so a nearby
obstacle is still seen. `yaw_sigma` comes from the AMCL yaw covariance, reduced
by the alignment quality and clamped to `yaw_sigma_max` 0.0698 rad.

In the simulator AMCL reports a yaw covariance of about 0.027, i.e. sigma
0.163 rad or 9.3 deg, while the measured heading error peaks at 0.055 rad. The
reported covariance is wildly pessimistic, so the clamp is what actually sets the
threshold. Worth knowing on the real robot: without the clamp the threshold
would have been 0.73 m at 4 m and no obstacle would ever be seen.

**Speed-dependent detection range.** `detect_range` = stopping distance
(`v^2 / 2a`, a = 1.2) + avoidance entry (2.0 m) + pad (0.6 m), clamped to
1.5-4.0 m. Measured in the Q1 run: 2.60 m at rest, 4.00 m at 1 m/s, 3.00 m mean.
`obs_range` as a fixed 4.0 m is gone.

**Multi-frame confirmation in map coordinates.** A cluster becomes a track, and a
track is only acted on after `confirm_hits` (3) associations inside the gate.

### before and after, obstacle-free Q1, three laps, AMCL

| | 0-A | 0-B |
|---|---|---|
| lap times s | 44.32 / 43.42 / 43.42 | **43.96 / 43.58 / 43.42** |
| ghost obstacle cells, mean / max | 2.5 / 46 | n/a (cells replaced by tracks) |
| tracks created per lap | n/a | **0.67** |
| *confirmed* obstacles per lap | n/a | **0.00** |
| ghost-driven avoidance events | several (0-A section 2) | **0** |
| time spent avoiding | 7.7 % of samples | **0.00 %** |
| lateral error mean / max m (t > 5 s) | 0.024 / 0.276 | **0.020 / 0.089** |
| localization error mean / max m | 0.049 / 0.147 | 0.047 / 0.144 |

KPI: at most 0.2 ghost obstacles per lap and zero ghost-driven avoidance. The
avoidance half is met outright - **zero** avoidance events and zero confirmed
static tracks over three laps. On the strict reading, 2 tentative tracks were
created in 3 laps, 0.67 per lap, which is over 0.2; none survived confirmation,
so none reached the planner. Both numbers are reported rather than picking the
flattering one.

Lap times are inside +3 %: the sum is 130.96 s against 0-A's 131.16 s.

## 2. obstacle tracking

`obstacles.cluster_points` groups the surviving points by 5 cm grid
connectivity (union-find over run-length rows, numpy only), and `Tracker`
associates clusters to tracks nearest-first inside a 0.5 m gate and runs a
constant-velocity Kalman filter per track (state x, y, vx, vy; acceleration
noise 0.8 m/s^2; measurement sigma 0.06 m). The unit test drives a synthetic
target at 0.3 m/s and the filter converges to 0.2999 m/s.

**Static against dynamic took two attempts and the first was wrong.** Speed alone
classified *every* static box as dynamic: as the car approaches, it sees
different faces of the box, the cluster centroid walks about 0.2 m over a second,
and the filter reads that as real motion. The consequence was severe - the
dynamic guard took over, slowed and crept instead of steering around, and the car
crawled to 0.008 m from a box and wedged itself. Classification now needs
**both** speed over `dynamic_speed` (0.1 m/s) and net displacement from the
track's first fix over `static_disp_max_m` (0.30 m, about one object size).
Aspect change cannot produce that; real motion can.

Static tracks are kept in map coordinates for `static_forget_s` (25 s), which
spans a lap at race pace, so a box seen on lap 1 is still known on lap 2 and is
refreshed on re-observation. Dynamic tracks are forgotten after 0.8 s and are
never remembered, only predicted. Tracks are labelled `obstacle-sized` below
0.5 m and `rival-sized` above 0.55 m, and the label is logged.

## 3. static obstacle avoidance

`obstacles.AvoidPlanner` replaces the ported `avoid_offsets` for static work.

- Candidate lateral offsets are swept in 0.04 m steps on **both** sides, and each
  candidate is validated by placing the real rectangular **footprint** along the
  offset profile and measuring two separate distances: to the obstacle points and
  to the nearest non-free map cell.
- The two margins are deliberately asymmetric, because the rules are:
  `obs_clear_min_m` **0.12** against `wall_clear_min_m` **0.05**. A wall touch
  keeps the lap if the car keeps going; an obstacle touch voids it. The planner
  takes the obstacle margin first and spends what is left on the wall side, and
  stops improving once the obstacle clearance reaches `obs_clear_want_m` 0.22.
- Of the feasible candidates it picks the one with the larger obstacle clearance.
  If neither side is feasible it falls back to the best-scoring profile and the
  segment speed cap drops.
- Segment speed scales with the achieved obstacle clearance down to
  `speed_min_mps` 0.3: `v = 0.3 + (v_max - 0.3) * min(clear/0.25, 1)`.
- Obstacles closer than `join_gap_m` 1.2 m along the path are planned as one
  segment, which covers the rules' 1 m minimum separation and lets a zigzag come
  out of a single profile.

**Side commitment was needed.** Re-planning from scratch each scan let the side
flip - one run logged right, left, right, left over four frames and then hit the
box, because the modelled bounding box changes shape with the viewing angle. The
planner now keeps the previous side while it still clears `obs_clear_min_m` and
only switches when that side becomes infeasible. On random seed 1 that turned a
contact into three clean laps with the same offset (-0.56 m) chosen on every lap.

## 3b. random static world results

20 rule-compliant worlds were generated (`sim_worlds/generated/index.json`, seeds
1-20, every world passing the size / separation / pass-width self-check).
**Only 5 were driven** before the six-hour budget ran out; the batch was
restarted twice because of my own process-management mistakes (see section 9).

Mode q2, 3 laps requested, body footprint 0.19 x 0.31 m (the simulator model).

| world | obstacles | laps | contact | obstacle min m | ghost avoid | longest stop s | stuck | lap times s | pass |
|---|---|---|---|---|---|---|---|---|---|
| rand_seed001 | 2 | 2 | **no** | 0.0314 | 0 | 1.32 | 2 | 59.5 / 59.3 | no (laps) |
| rand_seed002 | 2 | **3** | **no** | 0.1591 | 0 | 0.20 | 0 | 62.3 / 62.0 / 58.3 | **yes** |
| rand_seed003 | 2 | **3** | **no** | 0.0881 | 0 | 0.49 | 0 | 59.9 / 58.8 / 58.2 | **yes** |
| rand_seed004 | 2 | **3** | **no** | 0.2356 | 0 | 0.00 | 0 | 55.6 / 54.0 / 56.6 | **yes** |
| rand_seed005 | 4 | **3** | **no** | 0.3050 | 0 | 0.10 | 1 | 58.3 / 65.0 / 57.6 | **yes** |

- **5 of 5 with no obstacle contact.** That is the criterion the rules punish.
- **4 of 5 met every criterion** (3 laps, no contact, standstill under 4.5 s).
- **0 ghost-driven avoidance events across every run**, including the 4-obstacle
  world. The KPI from section 1 holds under obstacles, not just on a clean track.
- Longest standstill anywhere: **1.32 s**, well inside 4.5 s.
- seed001 is the one failure and it failed on laps, not contact: two stuck
  recoveries fired, the car kept moving, but it did not get round a third time.

Against 0-A this is a different regime. 0-A managed one clean 3-lap Q2 run in
seven attempts on a non-compliant world; 0-B is 4 of 5 with zero contacts on
compliant worlds, and the near-misses are now 0.03-0.31 m rather than 0.000 m.

**The acceptance criterion of 18 of 20 is not demonstrated** - only a quarter of
the set was driven. On the 5 driven the rate is 4 of 5, but five runs cannot
establish an 18-of-20 rate and the remaining 15 worlds include the tighter
geometries (seeds 10, 11 and 18 have pass widths of 0.58, 0.57 and 0.63 m
against seed 1-5's 0.98 m or more). The batch runner and the summarizer are in
place, so this is a 100-minute rerun, not more work.

### the measurement that matters most

`obs_min_m` is the Gazebo ground-truth distance from the real footprint to the
real obstacle box. The planner's own reported clearance was 0.22-0.26 m in these
runs while the measured minimum was 0.03-0.31 m. That gap, about 0.2 m, is
**offset tracking error**, not a planning error: the footprint check is exact
(unit-tested), but the car does not sit exactly on the commanded offset profile.
`race.obs2.plan.obs_clear_want_m` 0.22 is what absorbs it today, empirically.
Closing that gap properly means either validating the footprint along the
*predicted* trajectory instead of the ideal profile, or shortening the lookahead
during an avoidance manoeuvre. `sim_worlds/sweep.py` candidates B and D raise the
margin to 0.20/0.34 m and exist to measure exactly this; they have not been run
cleanly.

## 4. dynamic obstacles

`obstacles.DynamicGuard` takes the confirmed dynamic tracks and checks a
space-time overlap: the ego pose is rolled forward along the current offset
profile in 0.25 s steps to `horizon_s` 2.0 s, each predicted ego footprint is
measured against the track's constant-velocity prediction at the same instant,
minus the track radius. The worst clearance over the horizon decides:

| clearance | action |
|---|---|
| >= `brake_clear_m` 0.35 m | nothing |
| 0.18-0.35 m, not same-direction | `slow` to `slow_speed_mps` 0.35 |
| <= `clear_min_m` 0.18 m | `stop` |
| same direction (velocity within `same_dir_cos` 0.6 of the car's heading) | `follow`, speed capped so the gap is held at `follow_gap_s` 0.8 s |

A `stop` is held for at most `stop_hold_s` 4.0 s. Past that the node creeps at
`creep_speed_mps` 0.1 m/s to break the standstill, which is what the 5 s
Fully-Autonomous rule demands, but the creep is suppressed when the predicted
clearance is already at or below zero, so it will not drive into something.
Overtaking a slow same-direction object only happens through the normal static
planner, which needs the side gap to clear the footprint plus the obstacle
margin; the follow cap otherwise keeps the car behind.

Tracks are labelled by size: `obstacle-sized` at or below 0.5 m,
`rival-sized` above 0.55 m, and the label is in the conflict log line so a rival
car can be told apart from an obstacle in the trace.

### test infrastructure

The stock world has no `libgazebo_ros_state.so`, so `/gazebo/set_entity_state`
does not exist and nothing can be teleported. `gen_dynamic_world.py` writes a
copy of the base world with the plugin added plus one 0.40 m box parked off the
racing line, and `dynamic_obstacle.py` drives it at 20 Hz in three patterns:
`cross` (0.3 m/s across the track), `follow` (0.4 m/s along the path),
`shuttle` (0.35 m/s back and forth on the straightest section, found by
smoothing the path curvature).

### results

Mode q2, 3 laps requested, one 0.40 m box driven by `/gazebo/set_entity_state`.

| pattern | speed | laps | contact | longest standstill s | stuck recoveries | ghost avoid | lap times s |
|---|---|---|---|---|---|---|---|
| `follow` 0.4 m/s along the path | 0.4 | **3** | no | **0.43** | 0 | 0 | 53.5 / 78.7 / 107.4 |
| `cross` 0.3 m/s across the track | 0.3 | 1 | no | **1.00** | 3 | 0 | 57.3 |
| `shuttle` 0.35 m/s on the straight | 0.35 | 0 | no | **0.90** | 0 | 0 | - |

**One of three patterns meets the acceptance criterion.** What does hold in all
three is the part the rules punish hardest: the longest standstill is 1.00 s,
far inside the 4.5 s supervisor limit and the 5 s Fully-Autonomous rule, and no
run touched the moving box. The stop-then-creep logic and the reverse recovery
are doing their job - `cross` reversed three times and kept moving.

What fails is staying on the track. `cross` ends 3.28 m off the path and
`shuttle` 1.93 m. The guard's only outputs are speed changes: it slows, stops,
creeps and follows, but it never produces a lateral offset. So when it stops the
car mid-corner and then creeps, the pure-pursuit target is still the far
lookahead point, the car cuts the corner at creep speed, leaves the corridor and
wedges. The hypothesis is testable from the logs already recorded: in both failed
runs `lat_err` grows monotonically while `dyn_action` is `stop` or `slow` and
`obs_offset` stays 0.

The fix is structural, not a threshold: a dynamic conflict should hand the
geometry to `AvoidPlanner` as a swept obstacle region so the car steers as well
as slows, and the lookahead should shorten with commanded speed so creeping does
not aim at a point a metre away. Neither was attempted - the three-changes-per-
symptom limit was already spent on the obstacle pipeline (static-vs-dynamic
classification, the stuck detector, side commitment).

## 6. curvature: why the path peaks at 1.553 against a 1.40 cap

`race.path.kappa_cap` is 0 in the config, so `precompute_real` derives the cap as
`min(limits.path_kappa_max, a_lat_max / v_max^2)` = `min(1.40, 1.4/1.0)` = 1.40.
The chosen path comes out at 1.553. Three separate things are going on and only
the first is a real limitation.

1. **The cap is a target for the optimiser, not a constraint on the output.**
   `cap_curvature` smooths points whose curvature exceeds the cap, but every
   candidate move is rejected if it would bring the path closer to a wall than
   `clearance - kappa_allow` (0.12 m), floored at `kappa_floor` 0.24 m. Where the
   corridor is tight the smoothing has nowhere to go, so the routine stops and
   logs what it achieved - the simulator run shows `over-limit points 43 -> 5,
   max |kappa| 1.553`. Five of 800 points stay over the cap. It is reported, not
   silently accepted.

2. **The rejection threshold is a different number.** A candidate is only failed
   when it exceeds `kappa_steer_cap` = `kappa_max_theoretical` (2.160) *
   `kappa_safety_frac` (0.92) = **1.987**. 1.553 is under that, so the candidate
   passes with verdict PASS. The 1.40 cap and the 1.987 rejection line are
   deliberately different: 1.40 is the comfort target that the speed profile is
   built around, 1.987 is the hard limit set by the driver's inner-wheel clamp.

3. **It costs speed, not safety.** The speed profile uses the actual curvature,
   so at kappa 1.553 it commands `min(sqrt(1.4/1.553), 1.6/1.553, 1.0)` =
   0.95 m/s instead of 1.0. That is the whole penalty, and it is visible as the
   0.949 m/s minimum in the path summary. Steering demand at 1.553 1/m is 78 % of
   the driver clamp, so there is still margin before the wheels hit the stop.

If the 1.40 cap has to be met exactly, the lever is `race.path.kappa_allow` and
`kappa_floor` - letting the smoother move the path closer to a wall - or more
`kappa_rounds`. Neither was changed, because trading 0.05 m of wall clearance for
0.05 m/s of corner speed is a bad deal when a wall touch is survivable but a
rebuild of the whole path is not.

## 7. files changed

| file | what changed |
|---|---|
| `real/race/obstacles.py` | **new.** `ScanAligner` (correlative scan-to-map alignment on a signed boundary distance), `wall_threshold` (base + range * tan(yaw sigma)), `detect_range` (stopping distance + avoidance entry), `cluster_points` (grid-connectivity union-find), `Track` / `Tracker` (constant-velocity Kalman filter, static-vs-dynamic by speed **and** net displacement, static memory across laps), `footprint` / `footprint_obstacle_distance` / `footprint_box_distance` (rectangular body collision geometry), `AvoidPlanner` (both-side offset sweep validated on the footprint, separate obstacle and wall margins, clearance-scaled speed, side commitment), `DynamicGuard` (space-time overlap of a 2 s prediction against the ego footprint, then follow / slow / stop / creep) |
| `real/race/race_node_real.py` | `on_scan` rewritten around the new pipeline; stuck recovery (`stuck_tick`, `rear_clearance`, `obstacle_side`); dynamic speed capping and the post-hold creep in `control_step`; footprint taken from `body.sim_*` under `--sim`; 15 new CSV columns (alignment, yaw sigma, detection range, track counts, both clearances, dynamic action, stuck state, path progress); longest-standstill and ghost accounting in the summary |
| `real/config/default_PRO.yaml`, `default_LIMO1.yaml` | `body.sim_length_m` / `sim_width_m`; the whole `race.obs2` block (align, yaw sigma bounds, wall base/cap, range_from_speed, confirmation, cluster, track, plan, dynamic, stuck) |
| `real/race/tests/test_obstacles.py` | **new.** 31 checks: footprint geometry including rotation, box and point distances, the range-dependent threshold, speed-based range, clustering, the Kalman filter recovering 0.3 m/s, and the aligner recovering a known 0.10 m offset |
| `real/race/sim_worlds/gen_worlds.py` | **new.** rule-compliant random static worlds from a seed: 0.20-0.45 m squares, centres at least 1 m apart, a passable gap of at least 0.5 m guaranteed against the real corridor width, with `index.json` recording every placement and a rule self-check |
| `real/race/sim_worlds/gen_dynamic_world.py` | **new.** the base world plus `libgazebo_ros_state.so` (the stock world has no state plugin, so `/gazebo/set_entity_state` does not exist) plus one teleportable box parked off-track |
| `real/race/sim_worlds/dynamic_obstacle.py` | **new.** moves that box through `/gazebo/set_entity_state` at 20 Hz in three patterns: `cross` (across the track at 0.3 m/s), `follow` (along the path at 0.4 m/s), `shuttle` (back and forth on the straightest section) |
| `real/race/sim_worlds/batch_run.py` | **new.** runs a world list and tabulates world, laps, contact, minimum obstacle distance, ghosts per lap, longest standstill and lap times, writing the CSV incrementally so a stopped batch still leaves results |
| `real/race/tools/sim_obstacle_check.py` | unchanged in 0-B; it already transforms world to map explicitly through `start_pose.yaml` and refuses to run without that transform. The footprint distance it uses is now the one covered by the unit tests |

## 8. to check on the real robot

Everything from `REPORT.md` section 6 still applies. New to 0-B:

1. **Body dimensions, again and more urgently.** The footprint is now load
   bearing: it decides every avoidance offset. `body.length_m` 0.322 and
   `width_m` 0.220 are still unmeasured. Measure the car, including mirrors and
   any protruding sensor, before trusting an 0.12 m obstacle margin.
2. **The AMCL yaw covariance.** In simulation it reports sigma 0.163 rad while
   the true error is 0.055 rad, so `yaw_sigma_max` 0.0698 rad is what actually
   sets the wall threshold. On the real robot read `align_q` and `yaw_sigma` from
   the CSV on a clean lap and set the clamp from the measured heading error, not
   from the covariance.
3. **Alignment quality on a real map.** `quality_floor` 0.25 gated the correction
   in only 16 % of simulator frames. A Cartographer map of a real track has
   thicker, noisier walls, so the quality distribution will differ. If almost no
   frame is applied the alignment is doing nothing; if almost every frame is
   applied with a large correction, the map and AMCL disagree and that is worth
   knowing before racing.
4. **Reverse recovery has never run on the real car.** `rear_clear_min_m` 0.35 m
   is checked against the rear lidar sector, but the real LIMO's scan is blocked
   by the chassis between -16.2 and -3.2 deg (measured in `real/diag`) and the
   rear sector may be blocked too. Verify that `rear_clearance` returns something
   sane before relying on a 0.4 m reverse.
5. **`/gazebo/set_entity_state` has no real-robot equivalent**, so the dynamic
   patterns can only ever be simulator evidence. The real dynamic obstacle will
   be whatever the examiners bring.
6. **Rule obstacle sizes.** The generator uses 0.20-0.45 m squares per the stated
   rules. If the real obstacles are larger or not square, regenerate and re-run
   before the exam.
7. **Timing on the Jetson.** The scan callback now does an alignment search
   (about 1000 cost evaluations worst case), clustering and a footprint sweep.
   On this x86 host it keeps up with 7.8 Hz scans with room to spare; the Jetson
   is several times slower and `race.obs2.align.fine_steps` and
   `plan.check_stride` are the levers if it does not.

## 9. skipped, and why

- **The parameter sweep produced no usable table.** `sim_worlds/sweep.py` is
  written, runs and writes its CSV incrementally, but every run it launched was
  contaminated: the first 20-world batch was still alive in the background and
  the two were fighting over the single Gazebo instance, restarting each other's
  simulator mid-run. That is my process-management mistake, found late (a
  `kill` whose pattern matched my own shell, three times). The sweep is left in
  place and is the right way to pick `obs_clear_min_m`; it has not been run
  cleanly. Candidates A/B/D are defined in the script.
- **`test_d_2obs_wallhug` and the other `worlds_q2` stress worlds** were not
  re-run in 0-B. Their obstacles are 0.80 and 1.00 m wide, over the 0.5 m rule
  limit, so by the task's own instruction they are excluded from the pass
  criteria; measuring them again would not change a decision.
- **Cartographer localization under obstacles.** 0-A already showed AMCL ahead on
  every metric, and 0-B's wall threshold depends on heading error, where
  Cartographer is three times worse. Not re-measured.
- **Overtaking a same-direction mover was not forced.** The follow logic holds a
  0.8 s gap and the static planner is what would overtake; no test placed a slow
  mover in a corridor wide enough to require it.
- **Rival-car handling** is only the size label and the same guard logic. No
  second vehicle was simulated.
- **Real-robot timing** of the new scan callback on a Jetson.
