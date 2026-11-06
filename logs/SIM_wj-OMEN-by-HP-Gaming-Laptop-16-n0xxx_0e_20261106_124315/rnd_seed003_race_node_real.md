# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q2

- date: 2026-11-06T12:37:51
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 0.80 m/s, a_lat <= 1.20 m/s2
- obstacle avoidance: on
- run time 166.83 s, laps **3** of 3 requested
- ended because: **completed 3 laps**

## self check

- ok: /scan 7.6 Hz, 720 beams, 240.0 deg span
- ok: /odom 789 messages
- ok: map -> base_link fresh (0.000 s), pose (-0.00, -0.01, 0.00 rad)
- ok: map -> odom: 32 messages, single publisher
- ok: odom -> base_link: 789 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx -0.0000 yy -0.0000 aa 0.0000
- ok: wall clearance at the start pose 0.602 m
- ok: 0.423 m from the global path

## laps

| lap | time s | max abs lateral error m | mean abs lateral error m |
|---|---|---|---|
| 1 | 56.03 | 0.5208 | 0.0475 |
| 2 | 55.22 | 0.3475 | 0.0362 |
| 3 | 55.42 | 0.3705 | 0.0360 |

- whole run: max |lateral error| 0.5208 m, mean 0.0400 m

## localization error against ground truth

- 1665 samples from `/odom`
- position error mean **0.0497 m**, max **0.1821 m**
- heading error mean 0.0132 rad (0.76 deg), max 0.0662 rad (3.79 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 1302 frames, applied 16% of them, mean quality 0.151
  - correction magnitude: mean |dx| 0.0517 m, |dy| 0.0241 m, |dyaw| 0.02714 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06971 rad (3.99 deg)
- tracks created: 11; ghost-driven avoidance events: 4
- longest standstill 0.11 s, stuck recovery attempts 0
- rejoin recoveries: 2 triggered, 2 cleared, 0 handed over to reverse; departures past 0.6 m: 0
- reverse: allowed True, 0 manoeuvres, nearest obstacle at a reverse start n/a m
- scan callback max 173.1 ms, plan() max 99.8 ms, plan slowdown x1
- control timer: max period 0.146 s, p99 0.128 s, 1674 of 1698 ticks late; plan age max 0.192 s; tf age max 0.092 s
- simulator: worst real-time factor 0.951, slowest /amcl_pose interval 3408 ms, scan callback overruns 24
- /scan 7.8 Hz, 1327 messages
- `/odom` 42107 messages
- /limo_status 0 messages
- `map -> odom`: 1256 messages, 0 stamp regressions
- `odom -> base_link`: 39605 messages, 0 stamp regressions
- lidar mount x 0.1236 m, y 0.0000 m, from /tf_static

## global path

- created: `2026-11-05T19:32:49`
- map_name: `sim_track`
- seed: `traj`
- points: `800`
- kappa_cap: `1.4000`
- verdict: `PASS`
- map_sha256: `3fdcd48b2dd7f081e9ab8cc951b525cd4c411102bbaf5984bd3344c3f769711c`
- build_seconds: `3.49`
- fast: `0`

## events

-    0.00 s  lidar frame "laser_link" at base_link + (0.1236, 0.0000) m from /tf_static
-    1.51 s  rejoin recovery armed: first join at 0.104 m
-    9.71 s  static tracks 1 (nearest 2.82 m), dynamic 0, align q 0.16
-   11.75 s  static tracks 1 (nearest 1.39 m), dynamic 0, align q 0.06
-   40.57 s  static tracks 1 (nearest 2.93 m), dynamic 0, align q 0.27
-   40.62 s  obstacle idx 655-662: pass left offset +0.32 m, obstacle clearance 0.341 m (plan 0.354 m), wall clearance 0.250 m, feasible=True [rollout], speed cap 0.80
-   42.62 s  static tracks 1 (nearest 1.29 m), dynamic 0, align q 0.05
-   43.73 s  REJOIN: lateral error 0.354 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   44.02 s  obstacle passed, back to the global path
-   44.02 s  dynamic track 3 (obstacle-sized): clearance -0.148 m at t+2.00 s -> follow
-   44.61 s  obstacle idx 655-663: pass left offset +0.32 m, obstacle clearance 0.365 m (plan 0.353 m), wall clearance 0.250 m, feasible=True [rollout], speed cap 0.80
-   44.67 s  obstacle passed, back to the global path
-   45.04 s  dynamic track 3 (obstacle-sized): clearance -0.154 m at t+1.75 s -> follow
-   45.41 s  obstacle idx 656-665: pass left offset +0.44 m, obstacle clearance 0.041 m (plan 0.325 m), wall clearance 0.141 m, feasible=False [rollout], speed cap 0.36
-   46.04 s  REJOIN: back on the path at 0.116 m after 2.3 s
-   46.13 s  dynamic track 3 (obstacle-sized): clearance 0.323 m at t+0.00 s -> slow
-   46.19 s  obstacle passed, back to the global path
-   47.10 s  dynamic track 3 (obstacle-sized): clearance 0.265 m at t+0.00 s -> slow
-   56.03 s  lap 1: 56.03 s, max |lateral error| 0.521 m
-   65.54 s  static tracks 1 (nearest 2.80 m), dynamic 0, align q 0.10
-   67.58 s  static tracks 1 (nearest 1.35 m), dynamic 0, align q 0.06
-   96.41 s  static tracks 1 (nearest 2.80 m), dynamic 0, align q 0.15
-   96.47 s  obstacle idx 652-660: pass left offset +0.16 m, obstacle clearance 0.308 m (plan 0.328 m), wall clearance 0.335 m, feasible=True [rollout], speed cap 0.75
-   98.44 s  static tracks 1 (nearest 1.27 m), dynamic 0, align q 0.03
-   99.73 s  obstacle passed, back to the global path
-   99.73 s  dynamic track 7 (obstacle-sized): clearance -0.123 m at t+0.50 s -> follow
-  100.75 s  dynamic track 7 (obstacle-sized): clearance -0.132 m at t+0.00 s -> follow
-  100.95 s  obstacle idx 658-666: pass left offset +0.44 m, obstacle clearance 0.080 m (plan 0.333 m), wall clearance 0.150 m, feasible=False [rollout], speed cap 0.42
-  101.82 s  obstacle passed, back to the global path
-  101.83 s  dynamic track 7 (obstacle-sized): clearance -0.040 m at t+0.00 s -> follow
-  111.26 s  lap 2: 55.22 s, max |lateral error| 0.347 m
-  120.73 s  static tracks 1 (nearest 2.80 m), dynamic 0, align q 0.12
-  122.77 s  static tracks 1 (nearest 1.38 m), dynamic 0, align q 0.06
-  151.59 s  static tracks 1 (nearest 2.80 m), dynamic 0, align q 0.09
-  151.64 s  obstacle idx 654-661: pass left offset +0.32 m, obstacle clearance 0.309 m (plan 0.324 m), wall clearance 0.250 m, feasible=True [rollout], speed cap 0.75
-  153.64 s  static tracks 1 (nearest 1.22 m), dynamic 0, align q 0.05
-  154.79 s  REJOIN: lateral error 0.361 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-  155.55 s  obstacle passed, back to the global path
-  155.55 s  dynamic track 11 (obstacle-sized): clearance -0.149 m at t+1.50 s -> follow
-  156.28 s  obstacle idx 659-667: pass left offset +0.44 m, obstacle clearance 0.059 m (plan 0.324 m), wall clearance 0.150 m, feasible=False [rollout], speed cap 0.39
-  156.62 s  static tracks 1 (nearest 0.49 m), dynamic 0, align q 0.16
-  156.87 s  REJOIN: back on the path at 0.146 m after 2.1 s
-  157.11 s  obstacle passed, back to the global path
-  157.12 s  dynamic track 11 (obstacle-sized): clearance -0.111 m at t+0.00 s -> follow
-  158.14 s  dynamic track 11 (obstacle-sized): clearance 0.346 m at t+0.00 s -> slow
-  166.68 s  lap 3: 55.42 s, max |lateral error| 0.370 m

Raw samples: `race_raw.csv` (1665 rows).
