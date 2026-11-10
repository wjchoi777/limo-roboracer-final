# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q2

- date: 2026-11-06T12:24:32
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 0.80 m/s, a_lat <= 1.20 m/s2
- obstacle avoidance: on
- run time 233.21 s, laps **2** of 3 requested
- ended because: **stalled: no movement for 60 s**

## self check

- ok: /scan 7.7 Hz, 720 beams, 240.0 deg span
- ok: /odom 763 messages
- ok: map -> base_link fresh (0.000 s), pose (0.03, -0.02, -0.09 rad)
- ok: map -> odom: 29 messages, single publisher
- ok: odom -> base_link: 763 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx 0.0358 yy 0.0161 aa 0.0185
- ok: wall clearance at the start pose 0.566 m
- ok: 0.429 m from the global path

## laps

| lap | time s | max abs lateral error m | mean abs lateral error m |
|---|---|---|---|
| 1 | 87.97 | 3.7034 | 0.3281 |
| 2 | 74.56 | 0.4485 | 0.0802 |

- whole run: max |lateral error| 3.7034 m, mean 0.3781 m

## localization error against ground truth

- 2328 samples from `/odom`
- position error mean **0.4470 m**, max **5.3085 m**
- heading error mean 0.3375 rad (19.34 deg), max 3.1408 rad (179.96 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 1676 frames, applied 39% of them, mean quality 0.243
  - correction magnitude: mean |dx| 0.0909 m, |dy| 0.0587 m, |dyaw| 0.04062 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06963 rad (3.99 deg)
- tracks created: 235; ghost-driven avoidance events: 5
- longest standstill 14.41 s, stuck recovery attempts 3
- rejoin recoveries: 6 triggered, 4 cleared, 32 handed over to reverse; departures past 0.6 m: 2
- reverse: allowed True, 3 manoeuvres, nearest obstacle at a reverse start 0.002 m
- scan callback max 537.7 ms, plan() max 493.1 ms, plan slowdown x1
- control timer: max period 0.148 s, p99 0.130 s, 2334 of 2365 ticks late; plan age max 0.489 s; tf age max 0.328 s
- simulator: worst real-time factor 0.921, slowest /amcl_pose interval 15370 ms, scan callback overruns 483
  -    9.31 s  {'t': 9.307705879211426, 'event': 'reverse_start', 'held_s': 3.084459066390991, 'attempt': 1, 'rear_clear_m': 1.1050000000000004, 'source': 'map'}
  -   12.21 s  {'t': 12.205616474151611, 'event': 'reverse_done', 'distance_m': 0.5275236390642223, 'attempt': 1}
  -   34.05 s  {'t': 34.05483150482178, 'event': 'reverse_start', 'held_s': 3.0053603649139404, 'attempt': 2, 'rear_clear_m': 1.1050000000000004, 'source': 'map'}
  -   36.84 s  {'t': 36.83676266670227, 'event': 'reverse_done', 'distance_m': 4.098577383832117, 'attempt': 2}
  -   97.00 s  {'t': 97.00472927093506, 'event': 'reverse_start', 'held_s': 3.0106635093688965, 'attempt': 3, 'rear_clear_m': 1.1050000000000004, 'source': 'map'}
  -   98.58 s  {'t': 98.58176946640015, 'event': 'reverse_done', 'distance_m': 0.5169831202121261, 'attempt': 3}
- /scan 7.2 Hz, 1701 messages
- `/odom` 58003 messages
- /limo_status 0 messages
- `map -> odom`: 1689 messages, 0 stamp regressions
- `odom -> base_link`: 54899 messages, 0 stamp regressions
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
-    1.05 s  static tracks 1 (nearest 2.07 m), dynamic 0, align q 0.49
-    1.09 s  obstacle idx 47-52: pass right offset -0.64 m, obstacle clearance 0.324 m (plan 0.316 m), wall clearance 0.071 m, feasible=True [rollout], speed cap 0.78
-    1.42 s  rejoin recovery armed: first join at 0.131 m
-    1.70 s  obstacle passed, back to the global path
-    2.59 s  dynamic track 1 (obstacle-sized): clearance 0.160 m at t+2.00 s -> follow
-    3.74 s  dynamic track 1 (obstacle-sized): clearance 0.115 m at t+2.00 s -> follow
-    4.08 s  obstacle idx 63-65: pass left offset +0.57 m, obstacle clearance 0.154 m (plan 0.261 m), wall clearance 0.100 m, feasible=False [rollout], speed cap 0.53
-    5.03 s  dynamic track 1 (obstacle-sized): clearance 0.275 m at t+0.50 s -> slow
-    6.10 s  obstacle passed, back to the global path
-    6.11 s  dynamic track 1 (obstacle-sized): clearance -0.133 m at t+1.75 s -> follow
-    6.48 s  obstacle idx 51-61: pass left offset +0.57 m, obstacle clearance 0.002 m (plan 0.227 m), wall clearance 0.050 m, feasible=False [rollout], speed cap 0.30
-    7.34 s  dynamic track 1 (obstacle-sized): clearance 0.201 m at t+2.00 s -> slow
-    7.88 s  static tracks 1 (nearest 0.56 m), dynamic 0, align q 0.46
-    9.31 s  STUCK: no progress for 3.1 s, reversing 0.50 m steering right (attempt 1/3, 1.11 m clear behind from the map)
-    9.94 s  static tracks 2 (nearest 0.36 m), dynamic 2, align q 0.17
-   11.27 s  dynamic track 9 (obstacle-sized): clearance 0.037 m at t+1.00 s -> stop
-   11.60 s  obstacle passed, back to the global path
-   12.04 s  static tracks 5 (nearest 1.00 m), dynamic 1, align q 0.36
-   12.21 s  reverse finished after 0.53 m, re-planning and restarting
-   12.26 s  obstacle idx 53-61: pass right offset -0.64 m, obstacle clearance 0.196 m (plan 0.174 m), wall clearance 0.100 m, feasible=False [rollout], speed cap 0.59
-   12.32 s  REJOIN: lateral error 0.354 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   13.01 s  REJOIN: back on the path at 0.147 m after 0.7 s
-   14.06 s  static tracks 5 (nearest 1.66 m), dynamic 2, align q 0.18
-   14.32 s  obstacle passed, back to the global path
-   14.52 s  obstacle idx 67-91: pass left offset +0.56 m, obstacle clearance 0.019 m (plan 0.110 m), wall clearance 0.050 m, feasible=False [rollout], speed cap 0.33
-   14.52 s  dynamic track 7 (rival-sized): clearance 0.047 m at t+2.00 s -> follow
-   15.28 s  obstacle passed, back to the global path
-   15.49 s  obstacle idx 62-78: pass left offset +0.52 m, obstacle clearance 0.005 m (plan 0.026 m), wall clearance 0.150 m, feasible=False [rollout], speed cap 0.31
-   15.87 s  dynamic track 23 (rival-sized): clearance 0.070 m at t+0.50 s -> stop
-   16.15 s  static tracks 4 (nearest 2.17 m), dynamic 4, align q 0.53
-   16.34 s  obstacle passed, back to the global path
-   16.83 s  obstacle idx 45-70: pass right offset -0.60 m, obstacle clearance 0.009 m (plan 0.245 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.31
-   17.93 s  dynamic track 30 (obstacle-sized): clearance 0.196 m at t+0.00 s -> follow
-   18.15 s  static tracks 5 (nearest 0.64 m), dynamic 5, align q 0.04
-   18.24 s  obstacle passed, back to the global path
-   18.41 s  REJOIN: lateral error 0.404 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   18.74 s  obstacle idx 64-68: pass left offset +0.16 m, obstacle clearance 0.545 m (plan 0.357 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   18.88 s  obstacle passed, back to the global path
-   18.97 s  dynamic track 47 (rival-sized): clearance 0.202 m at t+0.00 s -> slow
-   19.81 s  obstacle idx 48-61: pass right offset -0.64 m, obstacle clearance 0.256 m (plan 0.639 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.68
-   20.41 s  static tracks 5 (nearest 1.53 m), dynamic 3, align q 0.16
-   20.66 s  obstacle passed, back to the global path
-   21.04 s  obstacle idx 44-58: pass right offset -0.04 m, obstacle clearance 1.271 m (plan 0.209 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   21.33 s  REJOIN: forward recovery blocked for 1.5 s (no reachable target), handing over to the reverse recovery
-   21.43 s  STUCK: no progress for 3.0 s but only 0.05 m behind the car (from the trail), under the 0.35 m needed to reverse
-   22.04 s  obstacle passed, back to the global path
-   22.54 s  static tracks 14 (nearest 0.52 m), dynamic 1, align q 0.10
-   23.04 s  obstacle idx 40-44: pass left offset +0.16 m, obstacle clearance 1.315 m (plan 0.183 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   23.05 s  dynamic track 66 (obstacle-sized): clearance 0.201 m at t+2.00 s -> follow
-   24.16 s  obstacle passed, back to the global path
-   24.16 s  dynamic track 79 (rival-sized): clearance -0.668 m at t+0.00 s -> stop
-   24.68 s  static tracks 12 (nearest 1.07 m), dynamic 1, align q 0.23
-   24.89 s  obstacle idx 794-22: pass right offset -0.28 m, obstacle clearance 0.004 m (plan 0.207 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.31
-   24.89 s  obstacle idx 58-62: pass left offset +0.00 m, obstacle clearance 0.013 m (plan 0.074 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.32
-   25.42 s  dynamic track 97 (rival-sized): clearance -0.044 m at t+0.00 s -> stop
-   26.53 s  REJOIN: back on the path at 0.127 m after 8.1 s
-   26.83 s  static tracks 11 (nearest 0.64 m), dynamic 5, align q 0.28
-   26.93 s  REJOIN: lateral error 0.412 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   27.85 s  dynamic track 78 (rival-sized): clearance 0.151 m at t+2.00 s -> stop
-   28.89 s  static tracks 11 (nearest 1.38 m), dynamic 3, align q 0.39
-   30.94 s  static tracks 13 (nearest 1.12 m), dynamic 0, align q 0.55
-   32.70 s  obstacle passed, back to the global path
-   32.99 s  static tracks 12 (nearest 2.04 m), dynamic 1, align q 0.46
-   34.05 s  STUCK: no progress for 3.0 s, reversing 0.50 m steering right (attempt 2/3, 1.11 m clear behind from the map)
-   35.00 s  static tracks 13 (nearest 0.36 m), dynamic 1, align q 0.42
-   36.84 s  reverse finished after 4.10 m, re-planning and restarting
-   36.84 s  REJOIN: lateral error -2.331 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   37.04 s  static tracks 13 (nearest 2.03 m), dynamic 1, align q 0.66
-   39.10 s  static tracks 11 (nearest 2.53 m), dynamic 0, align q 0.33
-   40.87 s  REJOIN: back on the path at 0.133 m after 4.0 s
-   41.16 s  static tracks 12 (nearest 1.27 m), dynamic 0, align q 0.19
-   43.20 s  static tracks 10 (nearest 3.54 m), dynamic 0, align q 0.02
-   45.26 s  static tracks 10 (nearest 5.90 m), dynamic 0, align q 0.37
-   47.32 s  static tracks 9 (nearest 6.74 m), dynamic 0, align q 0.22
-   49.36 s  static tracks 7 (nearest 6.60 m), dynamic 0, align q 0.07
-   51.40 s  static tracks 6 (nearest 5.10 m), dynamic 0, align q 0.17
-   53.45 s  static tracks 4 (nearest 3.58 m), dynamic 0, align q 0.28
-   55.50 s  static tracks 3 (nearest 2.38 m), dynamic 0, align q 0.19
-   57.56 s  static tracks 3 (nearest 2.84 m), dynamic 0, align q 0.20
-   59.62 s  static tracks 3 (nearest 3.32 m), dynamic 0, align q 0.07
-   61.64 s  static tracks 2 (nearest 4.06 m), dynamic 0, align q 0.28
-   63.69 s  static tracks 1 (nearest 3.42 m), dynamic 0, align q 0.22
-   65.79 s  static tracks 1 (nearest 3.36 m), dynamic 0, align q 0.01
-   87.97 s  lap 1: 87.97 s, max |lateral error| 3.703 m
-   88.29 s  static tracks 1 (nearest 2.65 m), dynamic 0, align q 0.07
-   88.37 s  obstacle idx 49-50: pass right offset -0.68 m, obstacle clearance 0.297 m (plan 0.284 m), wall clearance 0.050 m, feasible=True [rollout], speed cap 0.74
-   89.63 s  dynamic track 146 (obstacle-sized): clearance 0.242 m at t+1.25 s -> slow
-   91.16 s  obstacle passed, back to the global path
-   91.16 s  dynamic track 146 (obstacle-sized): clearance -0.177 m at t+2.00 s -> follow
-   92.27 s  dynamic track 146 (obstacle-sized): clearance -0.091 m at t+2.00 s -> follow
-   92.65 s  static tracks 1 (nearest 0.47 m), dynamic 0, align q 0.15
-   92.72 s  obstacle idx 52-54: pass left offset +0.57 m, obstacle clearance 0.011 m (plan 0.281 m), wall clearance 0.050 m, feasible=False [rollout], speed cap 0.32
-   93.24 s  obstacle passed, back to the global path
-   93.31 s  dynamic track 146 (obstacle-sized): clearance 0.112 m at t+0.25 s -> follow
-   94.32 s  dynamic track 146 (obstacle-sized): clearance -0.240 m at t+0.50 s -> follow
-   94.69 s  static tracks 1 (nearest 0.59 m), dynamic 1, align q 0.39
-   94.78 s  obstacle idx 70-73: pass right offset -0.68 m, obstacle clearance 0.009 m (plan 0.310 m), wall clearance 0.050 m, feasible=False [rollout], speed cap 0.31
-   95.79 s  dynamic track 146 (obstacle-sized): clearance 0.244 m at t+1.75 s -> follow
-   96.96 s  dynamic track 149 (rival-sized): clearance 0.091 m at t+1.25 s -> stop
-   97.00 s  STUCK: no progress for 3.0 s, reversing 0.50 m steering left (attempt 3/3, 1.11 m clear behind from the map)
-   98.01 s  dynamic track 146 (unknown): clearance 0.256 m at t+0.00 s -> slow
-   98.05 s  static tracks 2 (nearest 1.74 m), dynamic 2, align q 0.08
-   98.58 s  reverse finished after 0.52 m, re-planning and restarting
-   99.48 s  dynamic track 160 (obstacle-sized): clearance -0.151 m at t+0.50 s -> stop
-  100.27 s  static tracks 4 (nearest 0.78 m), dynamic 0, align q 0.26
-  100.98 s  dynamic track 163 (unknown): clearance -0.030 m at t+0.00 s -> follow
-  102.14 s  dynamic track 163 (obstacle-sized): clearance 0.162 m at t+1.75 s -> follow
-  102.41 s  static tracks 6 (nearest 0.30 m), dynamic 1, align q 0.30
-  102.96 s  obstacle passed, back to the global path
-  103.10 s  dynamic track 169 (obstacle-sized): clearance -0.089 m at t+0.50 s -> follow
-  103.36 s  obstacle idx 70-79: pass left offset +0.08 m, obstacle clearance 0.310 m (plan 0.324 m), wall clearance 0.350 m, feasible=True [rollout], speed cap 0.76
-  104.19 s  dynamic track 163 (obstacle-sized): clearance -0.032 m at t+0.50 s -> stop
-  104.49 s  static tracks 5 (nearest 1.26 m), dynamic 1, align q 0.19
-  104.82 s  obstacle passed, back to the global path
-  105.04 s  obstacle idx 68-100: pass left offset +0.44 m, obstacle clearance 0.016 m (plan 0.049 m), wall clearance 0.200 m, feasible=False [rollout], speed cap 0.32
-  105.18 s  REJOIN: lateral error 0.442 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-  105.60 s  dynamic track 176 (rival-sized): clearance -0.252 m at t+0.75 s -> stop
-  106.49 s  static tracks 5 (nearest 2.21 m), dynamic 2, align q 0.34
-  106.92 s  dynamic track 176 (rival-sized): clearance -0.374 m at t+0.25 s -> stop
- ... 178 more

Raw samples: `race_raw.csv` (2328 rows).
