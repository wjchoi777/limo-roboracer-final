# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q2

- date: 2026-11-06T10:53:06
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 0.80 m/s, a_lat <= 1.20 m/s2
- obstacle avoidance: on
- run time 151.00 s, laps **1** of 3 requested
- ended because: **stalled: no movement for 60 s**

## self check

- ok: /scan 7.7 Hz, 720 beams, 240.0 deg span
- ok: /odom 764 messages
- ok: map -> base_link fresh (0.000 s), pose (-0.00, -0.01, 0.00 rad)
- ok: map -> odom: 32 messages, single publisher
- ok: odom -> base_link: 764 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx -0.0000 yy -0.0000 aa 0.0000
- ok: wall clearance at the start pose 0.602 m
- ok: 0.423 m from the global path

## laps

| lap | time s | max abs lateral error m | mean abs lateral error m |
|---|---|---|---|
| 1 | 68.34 | 0.5758 | 0.1148 |

- whole run: max |lateral error| 2.3613 m, mean 0.8234 m

## localization error against ground truth

- 1484 samples from `/odom`
- position error mean **1.2047 m**, max **10.4201 m**
- heading error mean 0.2044 rad (11.71 deg), max 0.9981 rad (57.18 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 1162 frames, applied 61% of them, mean quality 0.290
  - correction magnitude: mean |dx| 0.0507 m, |dy| 0.0656 m, |dyaw| 0.05811 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06971 rad (3.99 deg)
- tracks created: 50; ghost-driven avoidance events: 1
- longest standstill 0.30 s, stuck recovery attempts 3
- rejoin recoveries: 7 triggered, 6 cleared; departures past 0.6 m: 1
- reverse: allowed True, 3 manoeuvres, nearest obstacle at a reverse start 0.002 m
- scan callback max 228.3 ms, plan() max 190.3 ms
  -   17.96 s  {'t': 17.96411657333374, 'event': 'reverse_start', 'held_s': 3.053598165512085, 'attempt': 1, 'rear_clear_m': 1.1553344536338748, 'source': 'trail'}
  -   20.81 s  {'t': 20.80932092666626, 'event': 'reverse_done', 'distance_m': 0.5079687478691014, 'attempt': 1}
  -   71.94 s  {'t': 71.93708515167236, 'event': 'reverse_start', 'held_s': 3.001573324203491, 'attempt': 2, 'rear_clear_m': 1.1050000000000004, 'source': 'map'}
  -   75.06 s  {'t': 75.06340980529785, 'event': 'reverse_done', 'distance_m': 0.34836516420072083, 'attempt': 2}
  -   83.76 s  {'t': 83.76213073730469, 'event': 'reverse_start', 'held_s': 3.021683692932129, 'attempt': 3, 'rear_clear_m': 1.1050000000000004, 'source': 'map'}
  -   85.84 s  {'t': 85.84257411956787, 'event': 'reverse_done', 'distance_m': 0.6501236529797557, 'attempt': 3}
- /scan 7.8 Hz, 1202 messages
- `/odom` 34757 messages
- /limo_status 0 messages
- `map -> odom`: 221 messages, 0 stamp regressions
- `odom -> base_link`: 33303 messages, 0 stamp regressions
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
-    0.10 s  REJOIN: lateral error 0.422 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-    2.90 s  REJOIN: back on the path at 0.148 m after 2.8 s
-    8.59 s  static tracks 1 (nearest 2.75 m), dynamic 0, align q 0.08
-    8.61 s  obstacle idx 142-145: pass right offset -0.96 m, obstacle clearance 0.784 m (plan 0.636 m), wall clearance 0.150 m, feasible=True [rollout], speed cap 0.80
-   10.53 s  REJOIN: lateral error -0.365 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   10.64 s  static tracks 1 (nearest 1.41 m), dynamic 0, align q 0.46
-   12.68 s  static tracks 1 (nearest 0.95 m), dynamic 0, align q 0.40
-   13.87 s  REJOIN: back on the path at -0.124 m after 3.3 s
-   14.74 s  static tracks 1 (nearest 0.36 m), dynamic 0, align q 0.40
-   15.13 s  obstacle passed, back to the global path
-   15.13 s  dynamic track 1 (obstacle-sized): clearance 0.094 m at t+0.00 s -> follow
-   16.06 s  obstacle idx 145-152: pass right offset -0.96 m, obstacle clearance 0.002 m (plan 0.638 m), wall clearance 0.224 m, feasible=False [rollout], speed cap 0.30
-   16.79 s  static tracks 1 (nearest 0.27 m), dynamic 0, align q 0.35
-   17.96 s  STUCK: no progress for 3.1 s, reversing 0.50 m steering right (attempt 1/3, 1.16 m clear behind from the trail)
-   18.84 s  static tracks 1 (nearest 0.33 m), dynamic 0, align q 0.46
-   20.81 s  reverse finished after 0.51 m, re-planning and restarting
-   20.88 s  static tracks 2 (nearest 0.63 m), dynamic 0, align q 0.30
-   22.06 s  REJOIN: lateral error -0.379 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   22.93 s  static tracks 2 (nearest 0.52 m), dynamic 0, align q 0.42
-   24.98 s  static tracks 2 (nearest 0.20 m), dynamic 0, align q 0.41
-   26.04 s  REJOIN: back on the path at -0.141 m after 4.0 s
-   26.91 s  obstacle passed, back to the global path
-   27.03 s  static tracks 2 (nearest 0.55 m), dynamic 0, align q 0.14
-   29.08 s  static tracks 2 (nearest 2.03 m), dynamic 0, align q 0.09
-   31.13 s  static tracks 2 (nearest 2.42 m), dynamic 0, align q 0.10
-   33.18 s  static tracks 2 (nearest 2.50 m), dynamic 0, align q 0.29
-   35.23 s  static tracks 2 (nearest 3.11 m), dynamic 0, align q 0.25
-   37.28 s  static tracks 2 (nearest 4.47 m), dynamic 0, align q 0.24
-   39.33 s  static tracks 2 (nearest 5.63 m), dynamic 0, align q 0.14
-   41.37 s  static tracks 2 (nearest 6.87 m), dynamic 0, align q 0.31
-   43.42 s  static tracks 2 (nearest 8.00 m), dynamic 0, align q 0.05
-   45.47 s  static tracks 1 (nearest 9.37 m), dynamic 0, align q 0.08
-   47.52 s  static tracks 1 (nearest 10.68 m), dynamic 0, align q 0.12
-   49.57 s  static tracks 1 (nearest 12.07 m), dynamic 0, align q 0.05
-   51.62 s  static tracks 1 (nearest 13.49 m), dynamic 0, align q 0.12
-   61.48 s  static tracks 1 (nearest 2.70 m), dynamic 0, align q 0.06
-   61.50 s  obstacle idx 735-737: pass left offset +0.28 m, obstacle clearance 0.334 m (plan 0.336 m), wall clearance 0.510 m, feasible=True [rollout], speed cap 0.79
-   63.53 s  static tracks 1 (nearest 1.28 m), dynamic 0, align q 0.04
-   64.19 s  REJOIN: lateral error 0.362 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   65.57 s  obstacle passed, back to the global path
-   65.57 s  dynamic track 4 (obstacle-sized): clearance -0.185 m at t+0.75 s -> follow
-   66.54 s  REJOIN: back on the path at 0.131 m after 2.3 s
-   66.60 s  dynamic track 4 (obstacle-sized): clearance 0.022 m at t+0.75 s -> follow
-   66.85 s  static tracks 1 (nearest 0.61 m), dynamic 1, align q 0.78
-   66.87 s  obstacle idx 739-748: pass left offset +0.28 m, obstacle clearance 0.006 m (plan 0.357 m), wall clearance 0.550 m, feasible=False [rollout], speed cap 0.31
-   67.51 s  obstacle passed, back to the global path
-   67.65 s  REJOIN: lateral error -0.392 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   68.28 s  REJOIN: back on the path at 0.014 m after 0.6 s
-   68.34 s  lap 1: 68.34 s, max |lateral error| 0.576 m
-   68.34 s  REJOIN: lateral error 1.700 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   68.87 s  static tracks 2 (nearest 1.59 m), dynamic 1, align q 0.00
-   70.57 s  REJOIN: back on the path at 0.126 m after 2.2 s
-   70.64 s  REJOIN: lateral error 0.382 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   70.96 s  static tracks 3 (nearest 0.44 m), dynamic 0, align q 0.23
-   71.94 s  STUCK: no progress for 3.0 s, reversing 0.50 m steering right (attempt 2/3, 1.11 m clear behind from the map)
-   73.00 s  static tracks 4 (nearest 0.32 m), dynamic 0, align q 0.20
-   73.44 s  obstacle idx 740-740: pass left offset +0.75 m, obstacle clearance 0.447 m (plan 0.267 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   73.44 s  obstacle idx 5-8: pass left offset +0.00 m, obstacle clearance 0.340 m (plan 0.013 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   73.61 s  dynamic track 23 (rival-sized): clearance 0.231 m at t+0.25 s -> follow
-   74.47 s  map -> base_link is 0.59 s old, holding stop
-   74.76 s  dynamic track 23 (rival-sized): clearance 0.022 m at t+0.00 s -> stop
-   75.06 s  reverse finished after 0.35 m, re-planning and restarting
-   75.10 s  static tracks 5 (nearest 0.64 m), dynamic 3, align q 0.51
-   75.47 s  map -> base_link is 0.51 s old, holding stop
-   75.81 s  dynamic track 23 (rival-sized): clearance -0.132 m at t+0.00 s -> stop
-   76.57 s  map -> base_link is 0.51 s old, holding stop
-   76.74 s  obstacle passed, back to the global path
-   76.74 s  dynamic track 23 (rival-sized): clearance -0.811 m at t+0.50 s -> follow
-   77.13 s  obstacle idx 739-768: pass right offset -0.36 m, obstacle clearance 0.050 m (plan 0.027 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.37
-   77.13 s  obstacle idx 9-15: pass left offset +0.00 m, obstacle clearance 0.002 m (plan 0.015 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.30
-   77.17 s  static tracks 5 (nearest 0.93 m), dynamic 3, align q 0.17
-   78.00 s  dynamic track 23 (rival-sized): clearance -0.865 m at t+2.00 s -> follow
-   78.00 s  map -> base_link is 0.50 s old, holding stop
-   78.98 s  dynamic track 23 (rival-sized): clearance -0.294 m at t+0.00 s -> stop
-   79.15 s  map -> base_link is 0.68 s old, holding stop
-   79.28 s  static tracks 5 (nearest 2.09 m), dynamic 1, align q 0.37
-   79.86 s  obstacle passed, back to the global path
-   81.33 s  static tracks 8 (nearest 0.31 m), dynamic 1, align q 0.09
-   83.38 s  static tracks 8 (nearest 0.61 m), dynamic 1, align q 0.04
-   83.76 s  STUCK: no progress for 3.0 s, reversing 0.50 m steering right (attempt 3/3, 1.11 m clear behind from the map)
-   85.43 s  static tracks 10 (nearest 0.45 m), dynamic 0, align q 0.06
-   85.84 s  reverse finished after 0.65 m, re-planning and restarting
-   87.47 s  static tracks 8 (nearest 1.06 m), dynamic 2, align q 0.10
-   88.06 s  obstacle idx 739-763: pass right offset -0.76 m, obstacle clearance 0.055 m (plan 0.676 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.38
-   88.69 s  dynamic track 41 (rival-sized): clearance 0.009 m at t+2.00 s -> stop
-   89.53 s  static tracks 10 (nearest 0.58 m), dynamic 1, align q 0.18
-   90.87 s  obstacle passed, back to the global path
-   91.57 s  static tracks 9 (nearest 0.62 m), dynamic 2, align q 0.40
-   91.58 s  STUCK: no progress for 3.1 s and 3 recovery attempts already used, not reversing again
-   93.62 s  static tracks 8 (nearest 0.64 m), dynamic 0, align q 0.38
-   95.67 s  static tracks 8 (nearest 0.67 m), dynamic 0, align q 0.39
-   96.59 s  STUCK: no progress for 3.0 s and 3 recovery attempts already used, not reversing again
-   97.72 s  static tracks 8 (nearest 0.72 m), dynamic 0, align q 0.39
-   99.77 s  static tracks 7 (nearest 0.77 m), dynamic 0, align q 0.39
-  101.65 s  STUCK: no progress for 3.0 s and 3 recovery attempts already used, not reversing again
-  101.82 s  static tracks 5 (nearest 0.83 m), dynamic 1, align q 0.38
-  103.86 s  static tracks 5 (nearest 0.90 m), dynamic 0, align q 0.36
-  105.91 s  static tracks 2 (nearest 1.15 m), dynamic 0, align q 0.38
-  106.69 s  STUCK: no progress for 3.0 s and 3 recovery attempts already used, not reversing again
-  107.96 s  static tracks 1 (nearest 19.43 m), dynamic 1, align q 0.38
-  110.01 s  static tracks 2 (nearest 1.04 m), dynamic 0, align q 0.39
-  111.75 s  STUCK: no progress for 3.0 s and 3 recovery attempts already used, not reversing again
-  112.06 s  static tracks 2 (nearest 1.14 m), dynamic 0, align q 0.40
-  116.76 s  STUCK: no progress for 3.1 s and 3 recovery attempts already used, not reversing again
-  117.95 s  static tracks 1 (nearest 1.15 m), dynamic 0, align q 0.38
-  120.00 s  static tracks 1 (nearest 1.12 m), dynamic 0, align q 0.40
-  121.79 s  STUCK: no progress for 3.0 s and 3 recovery attempts already used, not reversing again
-  122.05 s  static tracks 1 (nearest 1.35 m), dynamic 0, align q 0.39
-  124.10 s  static tracks 1 (nearest 1.06 m), dynamic 0, align q 0.39
-  126.15 s  static tracks 1 (nearest 0.78 m), dynamic 0, align q 0.39
-  126.86 s  STUCK: no progress for 3.1 s and 3 recovery attempts already used, not reversing again
-  128.20 s  static tracks 1 (nearest 0.52 m), dynamic 0, align q 0.38
-  130.25 s  static tracks 2 (nearest 0.35 m), dynamic 0, align q 0.39
-  131.86 s  STUCK: no progress for 3.1 s and 3 recovery attempts already used, not reversing again
-  132.29 s  static tracks 3 (nearest 0.38 m), dynamic 0, align q 0.39
-  134.34 s  static tracks 3 (nearest 0.59 m), dynamic 0, align q 0.39
-  136.39 s  static tracks 3 (nearest 0.86 m), dynamic 0, align q 0.39
-  136.87 s  STUCK: no progress for 3.0 s and 3 recovery attempts already used, not reversing again
-  138.44 s  static tracks 3 (nearest 1.12 m), dynamic 0, align q 0.39
- ... 9 more

Raw samples: `race_raw.csv` (1484 rows).
