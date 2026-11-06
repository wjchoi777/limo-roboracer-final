# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q2

- date: 2026-11-06T11:52:48
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 0.80 m/s, a_lat <= 1.20 m/s2
- obstacle avoidance: on
- run time 147.55 s, laps **0** of 3 requested
- ended because: **stalled: no movement for 60 s**

## self check

- ok: /scan 7.7 Hz, 720 beams, 240.0 deg span
- ok: /odom 864 messages
- ok: map -> base_link fresh (0.000 s), pose (-0.00, -0.01, 0.00 rad)
- ok: map -> odom: 27 messages, single publisher
- ok: odom -> base_link: 864 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx -0.0000 yy -0.0000 aa 0.0000
- ok: wall clearance at the start pose 0.602 m
- ok: 0.423 m from the global path

## laps

- no lap completed

- whole run: max |lateral error| 1.7609 m, mean 0.6783 m

## localization error against ground truth

- 1473 samples from `/odom`
- position error mean **1.0968 m**, max **2.3859 m**
- heading error mean 1.4234 rad (81.56 deg), max 3.1278 rad (179.21 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 1138 frames, applied 31% of them, mean quality 0.239
  - correction magnitude: mean |dx| 0.0949 m, |dy| 0.0644 m, |dyaw| 0.05709 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06888 rad (3.95 deg)
- tracks created: 36; ghost-driven avoidance events: 0
- longest standstill 59.04 s, stuck recovery attempts 3
- rejoin recoveries: 6 triggered, 4 cleared, 39 handed over to reverse; departures past 0.6 m: 1
- reverse: allowed True, 3 manoeuvres, nearest obstacle at a reverse start 0.003 m
- scan callback max 369.7 ms, plan() max 314.4 ms, plan slowdown x1
- control loop: max period 3.015 s, 1450 cycles over twice the target; plan age max 0.266 s; tf age max 0.404 s
- simulator: worst real-time factor 0.938, slowest /amcl_pose interval 3231 ms, scan callback overruns 125
  -   16.51 s  {'t': 16.5104341506958, 'event': 'reverse_start', 'held_s': 3.0006191730499268, 'attempt': 1, 'rear_clear_m': 1.1050000000000004, 'source': 'map'}
  -   19.42 s  {'t': 19.422268867492676, 'event': 'reverse_done', 'distance_m': 0.5246150639000358, 'attempt': 1}
  -   68.73 s  {'t': 68.72659993171692, 'event': 'reverse_start', 'held_s': 3.001403570175171, 'attempt': 2, 'rear_clear_m': 1.0050000000000003, 'source': 'map'}
  -   71.43 s  {'t': 71.42807364463806, 'event': 'reverse_done', 'distance_m': 0.5221290014083821, 'attempt': 2}
  -   77.25 s  {'t': 77.25321865081787, 'event': 'reverse_start', 'held_s': 3.0251543521881104, 'attempt': 3, 'rear_clear_m': 1.1050000000000004, 'source': 'map'}
  -   79.25 s  {'t': 79.25114154815674, 'event': 'reverse_done', 'distance_m': 1.2167469340641692, 'attempt': 3}
- /scan 7.7 Hz, 1166 messages
- `/odom` 37107 messages
- /limo_status 0 messages
- `map -> odom`: 1081 messages, 0 stamp regressions
- `odom -> base_link`: 35541 messages, 0 stamp regressions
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
-    1.53 s  rejoin recovery armed: first join at 0.104 m
-    6.67 s  static tracks 1 (nearest 2.72 m), dynamic 0, align q 0.06
-    6.72 s  obstacle idx 142-145: pass right offset -1.04 m, obstacle clearance 0.836 m (plan 0.645 m), wall clearance 0.100 m, feasible=True [rollout], speed cap 0.80
-    8.50 s  REJOIN: lateral error -0.359 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-    8.71 s  static tracks 1 (nearest 1.39 m), dynamic 0, align q 0.19
-   10.74 s  static tracks 1 (nearest 0.93 m), dynamic 0, align q 0.40
-   11.61 s  REJOIN: back on the path at -0.139 m after 3.1 s
-   12.84 s  static tracks 2 (nearest 0.22 m), dynamic 0, align q 0.33
-   14.84 s  static tracks 2 (nearest 0.23 m), dynamic 0, align q 0.50
-   16.51 s  STUCK: no progress for 3.0 s, reversing 0.50 m steering right (attempt 1/3, 1.11 m clear behind from the map)
-   16.90 s  static tracks 2 (nearest 0.22 m), dynamic 0, align q 0.34
-   18.95 s  static tracks 2 (nearest 0.40 m), dynamic 0, align q 0.51
-   19.42 s  reverse finished after 0.52 m, re-planning and restarting
-   20.51 s  REJOIN: lateral error -0.380 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   21.06 s  static tracks 2 (nearest 0.51 m), dynamic 0, align q 0.20
-   23.08 s  static tracks 2 (nearest 0.50 m), dynamic 0, align q 0.38
-   23.56 s  obstacle passed, back to the global path
-   23.75 s  obstacle idx 151-151: pass right offset -0.72 m, obstacle clearance 0.220 m (plan 0.475 m), wall clearance 0.250 m, feasible=True [rollout], speed cap 0.62
-   23.83 s  obstacle passed, back to the global path
-   24.42 s  REJOIN: back on the path at -0.132 m after 3.9 s
-   25.10 s  static tracks 2 (nearest 0.87 m), dynamic 0, align q 0.18
-   27.14 s  static tracks 2 (nearest 1.92 m), dynamic 0, align q 0.21
-   29.20 s  static tracks 2 (nearest 1.93 m), dynamic 0, align q 0.12
-   31.25 s  static tracks 2 (nearest 1.86 m), dynamic 0, align q 0.06
-   33.29 s  static tracks 2 (nearest 2.46 m), dynamic 0, align q 0.23
-   35.34 s  static tracks 2 (nearest 3.22 m), dynamic 0, align q 0.42
-   37.39 s  static tracks 2 (nearest 4.45 m), dynamic 0, align q 0.35
-   39.43 s  static tracks 1 (nearest 5.10 m), dynamic 0, align q 0.23
-   41.49 s  static tracks 1 (nearest 5.77 m), dynamic 0, align q 0.12
-   43.56 s  static tracks 1 (nearest 6.73 m), dynamic 0, align q 0.15
-   45.60 s  static tracks 1 (nearest 7.82 m), dynamic 0, align q 0.04
-   47.64 s  static tracks 1 (nearest 8.78 m), dynamic 0, align q 0.10
-   49.68 s  static tracks 1 (nearest 9.97 m), dynamic 0, align q 0.13
-   52.76 s  static tracks 1 (nearest 0.39 m), dynamic 0, align q 0.24
-   54.81 s  static tracks 1 (nearest 1.51 m), dynamic 0, align q 0.09
-   56.86 s  static tracks 1 (nearest 2.92 m), dynamic 0, align q 0.08
-   58.91 s  static tracks 1 (nearest 4.24 m), dynamic 0, align q 0.12
-   59.73 s  obstacle idx 735-737: pass left offset +0.28 m, obstacle clearance 0.330 m (plan 0.331 m), wall clearance 0.510 m, feasible=True [rollout], speed cap 0.79
-   60.95 s  static tracks 3 (nearest 1.78 m), dynamic 0, align q 0.31
-   62.42 s  REJOIN: lateral error 0.357 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   63.00 s  static tracks 3 (nearest 0.73 m), dynamic 0, align q 0.11
-   64.10 s  dynamic track 4 (obstacle-sized): clearance 0.044 m at t+0.00 s -> follow
-   64.82 s  REJOIN: back on the path at 0.126 m after 2.4 s
-   65.04 s  static tracks 4 (nearest 0.34 m), dynamic 1, align q 0.71
-   65.11 s  dynamic track 4 (obstacle-sized): clearance 0.212 m at t+0.75 s -> follow
-   67.08 s  static tracks 4 (nearest 0.28 m), dynamic 0, align q 0.41
-   68.73 s  STUCK: no progress for 3.0 s, reversing 0.50 m steering left (attempt 2/3, 1.01 m clear behind from the map)
-   69.14 s  static tracks 4 (nearest 0.19 m), dynamic 0, align q 0.50
-   70.73 s  dynamic track 6 (obstacle-sized): clearance 0.025 m at t+2.00 s -> follow
-   71.42 s  static tracks 2 (nearest 1.58 m), dynamic 3, align q 0.50
-   71.43 s  reverse finished after 0.52 m, re-planning and restarting
-   71.43 s  REJOIN: lateral error 0.382 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   71.86 s  dynamic track 7 (obstacle-sized): clearance -0.132 m at t+1.00 s -> follow
-   72.83 s  REJOIN: back on the path at 0.145 m after 1.4 s
-   73.00 s  obstacle passed, back to the global path
-   73.20 s  obstacle idx 737-770: pass right offset -0.04 m, obstacle clearance 0.127 m (plan 0.139 m), wall clearance 0.650 m, feasible=False [rollout], speed cap 0.49
-   73.43 s  static tracks 4 (nearest 0.47 m), dynamic 3, align q 0.00
-   74.03 s  REJOIN: lateral error -0.352 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   74.71 s  dynamic track 7 (obstacle-sized): clearance 0.331 m at t+0.00 s -> follow
-   75.29 s  obstacle passed, back to the global path
-   75.51 s  static tracks 6 (nearest 0.36 m), dynamic 2, align q 0.06
-   77.25 s  STUCK: no progress for 3.0 s, reversing 0.50 m steering left (attempt 3/3, 1.11 m clear behind from the map)
-   77.53 s  static tracks 9 (nearest 0.38 m), dynamic 0, align q 0.08
-   79.25 s  reverse finished after 1.22 m, re-planning and restarting
-   79.25 s  REJOIN: lateral error -1.478 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   79.64 s  static tracks 10 (nearest 1.34 m), dynamic 1, align q 0.31
-   80.84 s  REJOIN: forward recovery blocked for 1.6 s (no reachable target), handing over to the reverse recovery
-   80.85 s  obstacle idx 738-748: pass left offset +0.64 m, obstacle clearance 0.464 m (plan 0.329 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   80.85 s  dynamic track 24 (obstacle-sized): clearance 0.213 m at t+1.75 s -> follow
-   80.93 s  STUCK: no progress for 3.0 s and 3 recovery attempts already used, not reversing again
-   81.70 s  static tracks 9 (nearest 1.19 m), dynamic 1, align q 0.10
-   82.27 s  obstacle passed, back to the global path
-   82.44 s  REJOIN: forward recovery blocked for 1.5 s (no reachable target), handing over to the reverse recovery
-   82.66 s  obstacle idx 736-736: pass left offset +0.16 m, obstacle clearance 0.511 m (plan 0.351 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   82.86 s  obstacle passed, back to the global path
-   83.51 s  obstacle idx 736-737: pass left offset +0.20 m, obstacle clearance 0.202 m (plan 0.327 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.60
-   83.51 s  obstacle idx 10-10: pass left offset +0.00 m, obstacle clearance 0.337 m (plan 0.128 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   83.67 s  obstacle passed, back to the global path
-   83.73 s  static tracks 9 (nearest 0.33 m), dynamic 1, align q 0.22
-   85.77 s  static tracks 11 (nearest 0.31 m), dynamic 1, align q 0.61
-   85.87 s  obstacle idx 775-787: pass right offset -0.04 m, obstacle clearance 0.415 m (plan 0.352 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   85.99 s  obstacle passed, back to the global path
-   86.75 s  obstacle idx 771-788: pass right offset -0.16 m, obstacle clearance 0.422 m (plan 0.292 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   86.81 s  obstacle passed, back to the global path
-   87.34 s  REJOIN: forward recovery blocked for 1.5 s (no reachable target), handing over to the reverse recovery
-   87.46 s  STUCK: no progress for 3.0 s and 3 recovery attempts already used, not reversing again
-   87.80 s  static tracks 11 (nearest 0.47 m), dynamic 0, align q 0.25
-   89.04 s  REJOIN: forward recovery blocked for 1.6 s (no reachable target), handing over to the reverse recovery
-   89.88 s  static tracks 11 (nearest 0.46 m), dynamic 0, align q 0.24
-   90.65 s  REJOIN: forward recovery blocked for 1.5 s (no reachable target), handing over to the reverse recovery
-   91.92 s  static tracks 11 (nearest 0.45 m), dynamic 0, align q 0.25
-   92.34 s  REJOIN: forward recovery blocked for 1.6 s (no reachable target), handing over to the reverse recovery
-   92.56 s  STUCK: no progress for 3.0 s and 3 recovery attempts already used, not reversing again
-   92.95 s  standstill has lasted 4.6 s, past the 4.5 s supervisor limit
-   93.46 s  WARNING: standing still for more than 5 s - a real run would be judged as not fully autonomous
-   93.95 s  REJOIN: forward recovery blocked for 1.5 s (no reachable target), handing over to the reverse recovery
-   93.98 s  static tracks 11 (nearest 0.47 m), dynamic 0, align q 0.25
-   95.54 s  REJOIN: forward recovery blocked for 1.5 s (no reachable target), handing over to the reverse recovery
-   96.03 s  static tracks 11 (nearest 0.44 m), dynamic 0, align q 0.24
-   97.17 s  REJOIN: forward recovery blocked for 1.5 s (no reachable target), handing over to the reverse recovery
-   97.64 s  STUCK: no progress for 3.0 s and 3 recovery attempts already used, not reversing again
-   98.06 s  standstill has lasted 9.7 s, past the 4.5 s supervisor limit
-   98.08 s  static tracks 9 (nearest 0.45 m), dynamic 0, align q 0.25
-   98.86 s  REJOIN: forward recovery blocked for 1.6 s (no reachable target), handing over to the reverse recovery
-  100.12 s  static tracks 8 (nearest 0.47 m), dynamic 0, align q 0.26
-  100.54 s  REJOIN: forward recovery blocked for 1.6 s (no reachable target), handing over to the reverse recovery
-  102.16 s  static tracks 7 (nearest 0.45 m), dynamic 0, align q 0.24
-  102.17 s  REJOIN: forward recovery blocked for 1.5 s (no reachable target), handing over to the reverse recovery
-  102.65 s  STUCK: no progress for 3.0 s and 3 recovery attempts already used, not reversing again
-  103.07 s  standstill has lasted 14.7 s, past the 4.5 s supervisor limit
-  103.75 s  REJOIN: forward recovery blocked for 1.5 s (no reachable target), handing over to the reverse recovery
-  104.22 s  static tracks 6 (nearest 0.45 m), dynamic 0, align q 0.23
-  105.37 s  REJOIN: forward recovery blocked for 1.5 s (no reachable target), handing over to the reverse recovery
-  106.27 s  static tracks 4 (nearest 0.44 m), dynamic 0, align q 0.25
-  107.05 s  REJOIN: forward recovery blocked for 1.6 s (no reachable target), handing over to the reverse recovery
-  107.68 s  STUCK: no progress for 3.0 s and 3 recovery attempts already used, not reversing again
-  108.15 s  standstill has lasted 19.8 s, past the 4.5 s supervisor limit
-  108.31 s  static tracks 3 (nearest 0.48 m), dynamic 0, align q 0.26
-  108.75 s  REJOIN: forward recovery blocked for 1.6 s (no reachable target), handing over to the reverse recovery
- ... 57 more

Raw samples: `race_raw.csv` (1473 rows).
