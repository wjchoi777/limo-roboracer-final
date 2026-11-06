# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q2

- date: 2026-11-06T12:11:34
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 0.80 m/s, a_lat <= 1.20 m/s2
- obstacle avoidance: on
- run time 235.71 s, laps **2** of 3 requested
- ended because: **stalled: no movement for 60 s**

## self check

- ok: /scan 7.6 Hz, 720 beams, 240.0 deg span
- ok: /odom 839 messages
- ok: map -> base_link fresh (0.000 s), pose (-0.00, -0.01, 0.00 rad)
- ok: map -> odom: 26 messages, single publisher
- ok: odom -> base_link: 999 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx -0.0000 yy -0.0000 aa 0.0000
- ok: wall clearance at the start pose 0.602 m
- ok: 0.422 m from the global path

## laps

| lap | time s | max abs lateral error m | mean abs lateral error m |
|---|---|---|---|
| 1 | 56.84 | 0.5213 | 0.0445 |
| 2 | 87.67 | 2.5664 | 0.2223 |

- whole run: max |lateral error| 2.5664 m, mean 0.4360 m

## localization error against ground truth

- 2354 samples from `/odom`
- position error mean **1.0847 m**, max **5.6462 m**
- heading error mean 0.7242 rad (41.50 deg), max 2.4199 rad (138.65 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 1763 frames, applied 34% of them, mean quality 0.204
  - correction magnitude: mean |dx| 0.0791 m, |dy| 0.0680 m, |dyaw| 0.04500 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06970 rad (3.99 deg)
- tracks created: 257; ghost-driven avoidance events: 3
- longest standstill 42.73 s, stuck recovery attempts 3
- rejoin recoveries: 11 triggered, 7 cleared, 40 handed over to reverse; departures past 0.6 m: 4
- reverse: allowed True, 3 manoeuvres, nearest obstacle at a reverse start 0.122 m
- scan callback max 421.6 ms, plan() max 351.5 ms, plan slowdown x1
- control timer: max period 0.140 s, p99 0.130 s, 2367 of 2395 ticks late; plan age max 0.410 s; tf age max 0.340 s
- simulator: worst real-time factor 0.939, slowest /amcl_pose interval 43635 ms, scan callback overruns 311
  -   87.49 s  {'t': 87.49494099617004, 'event': 'reverse_start', 'held_s': 3.0316851139068604, 'attempt': 1, 'rear_clear_m': 1.2716777579975558, 'source': 'trail'}
  -   90.57 s  {'t': 90.56759905815125, 'event': 'reverse_done', 'distance_m': 0.43797334246170105, 'attempt': 1}
  -  165.92 s  {'t': 165.9161660671234, 'event': 'reverse_start', 'held_s': 3.101794719696045, 'attempt': 2, 'rear_clear_m': 1.1050000000000004, 'source': 'map'}
  -  167.35 s  {'t': 167.3483862876892, 'event': 'reverse_done', 'distance_m': 0.5338365703544627, 'attempt': 2}
  -  169.61 s  {'t': 169.61436891555786, 'event': 'reverse_start', 'held_s': 3.0, 'attempt': 3, 'rear_clear_m': 1.1050000000000004, 'source': 'map'}
  -  170.41 s  {'t': 170.4135386943817, 'event': 'reverse_done', 'distance_m': 0.5504689149889372, 'attempt': 3}
- /scan 7.5 Hz, 1790 messages
- `/odom` 58811 messages
- /limo_status 0 messages
- `map -> odom`: 1752 messages, 0 stamp regressions
- `odom -> base_link`: 56148 messages, 0 stamp regressions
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
-    1.40 s  rejoin recovery armed: first join at 0.147 m
-   15.19 s  static tracks 1 (nearest 2.73 m), dynamic 0, align q 0.06
-   15.26 s  obstacle idx 271-278: pass right offset -0.36 m, obstacle clearance 0.432 m (plan 0.423 m), wall clearance 0.050 m, feasible=False [rollout], speed cap 0.80
-   15.89 s  obstacle passed, back to the global path
-   16.77 s  dynamic track 1 (obstacle-sized): clearance 0.317 m at t+1.75 s -> follow
-   17.27 s  static tracks 1 (nearest 1.55 m), dynamic 1, align q 0.17
-   17.41 s  obstacle idx 273-283: pass right offset -0.32 m, obstacle clearance 0.000 m (plan 0.258 m), wall clearance 0.050 m, feasible=False [rollout], speed cap 0.30
-   17.74 s  obstacle passed, back to the global path
-   17.88 s  obstacle idx 274-283: pass right offset -0.32 m, obstacle clearance 0.013 m (plan 0.307 m), wall clearance 0.071 m, feasible=False [rollout], speed cap 0.32
-   18.73 s  obstacle passed, back to the global path
-   18.73 s  dynamic track 1 (obstacle-sized): clearance -0.177 m at t+1.25 s -> follow
-   19.11 s  obstacle idx 274-285: pass left offset +0.63 m, obstacle clearance 0.005 m (plan 0.257 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.31
-   19.29 s  static tracks 1 (nearest 1.28 m), dynamic 1, align q 0.15
-   21.11 s  dynamic track 4 (obstacle-sized): clearance 0.339 m at t+0.25 s -> slow
-   21.32 s  static tracks 1 (nearest 1.38 m), dynamic 2, align q 0.09
-   21.72 s  obstacle passed, back to the global path
-   22.15 s  dynamic track 1 (obstacle-sized): clearance 0.218 m at t+0.00 s -> follow
-   23.39 s  static tracks 1 (nearest 1.68 m), dynamic 0, align q 0.42
-   25.43 s  static tracks 1 (nearest 3.25 m), dynamic 0, align q 0.33
-   27.49 s  static tracks 1 (nearest 5.07 m), dynamic 0, align q 0.18
-   29.54 s  static tracks 1 (nearest 6.46 m), dynamic 0, align q 0.21
-   31.58 s  static tracks 1 (nearest 8.02 m), dynamic 0, align q 0.17
-   33.62 s  static tracks 1 (nearest 9.67 m), dynamic 0, align q 0.15
-   35.69 s  static tracks 1 (nearest 11.41 m), dynamic 0, align q 0.10
-   37.74 s  static tracks 1 (nearest 13.09 m), dynamic 0, align q 0.08
-   39.78 s  static tracks 1 (nearest 14.76 m), dynamic 0, align q 0.19
-   56.84 s  lap 1: 56.84 s, max |lateral error| 0.521 m
-   71.68 s  static tracks 1 (nearest 2.83 m), dynamic 0, align q 0.07
-   71.73 s  obstacle idx 273-278: pass right offset -0.37 m, obstacle clearance 0.278 m (plan 0.271 m), wall clearance 0.050 m, feasible=True [rollout], speed cap 0.71
-   74.84 s  obstacle passed, back to the global path
-   74.84 s  dynamic track 8 (obstacle-sized): clearance 0.253 m at t+0.50 s -> slow
-   75.73 s  obstacle idx 277-290: pass left offset +0.40 m, obstacle clearance 0.002 m (plan 0.356 m), wall clearance 0.283 m, feasible=False [rollout], speed cap 0.30
-   75.88 s  dynamic track 8 (obstacle-sized): clearance 0.204 m at t+2.00 s -> follow
-   76.53 s  obstacle passed, back to the global path
-   76.60 s  static tracks 1 (nearest 0.36 m), dynamic 1, align q 0.29
-   76.66 s  obstacle idx 277-279: pass left offset +0.36 m, obstacle clearance 0.077 m (plan 0.349 m), wall clearance 0.250 m, feasible=False [rollout], speed cap 0.41
-   76.88 s  dynamic track 8 (obstacle-sized): clearance -0.066 m at t+1.25 s -> follow
-   76.96 s  REJOIN: lateral error 0.365 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   78.00 s  dynamic track 8 (obstacle-sized): clearance 0.050 m at t+0.00 s -> follow
-   78.13 s  obstacle passed, back to the global path
-   78.38 s  obstacle idx 284-310: pass right offset -0.20 m, obstacle clearance 0.138 m (plan 0.013 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.50
-   78.64 s  static tracks 2 (nearest 2.04 m), dynamic 2, align q 0.03
-   79.18 s  dynamic track 12 (rival-sized): clearance -0.248 m at t+0.00 s -> stop
-   80.32 s  obstacle passed, back to the global path
-   80.69 s  static tracks 9 (nearest 0.15 m), dynamic 1, align q 0.29
-   80.75 s  obstacle idx 359-375: pass right offset -0.73 m, obstacle clearance 0.701 m (plan 0.521 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   80.86 s  dynamic track 31 (obstacle-sized): clearance 0.271 m at t+0.50 s -> follow
-   80.91 s  obstacle passed, back to the global path
-   81.86 s  REJOIN: back on the path at 0.052 m after 4.9 s
-   82.19 s  dynamic track 47 (obstacle-sized): clearance 0.197 m at t+0.00 s -> slow
-   82.36 s  REJOIN: lateral error 0.846 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   82.80 s  static tracks 7 (nearest 0.43 m), dynamic 4, align q 0.31
-   83.29 s  obstacle idx 347-360: pass right offset -0.95 m, obstacle clearance 0.817 m (plan 0.936 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   83.29 s  dynamic track 10 (obstacle-sized): clearance 0.015 m at t+0.00 s -> follow
-   83.41 s  obstacle passed, back to the global path
-   84.07 s  obstacle idx 311-320: pass right offset -0.04 m, obstacle clearance 1.044 m (plan 0.205 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   84.07 s  obstacle idx 362-366: pass left offset +0.00 m, obstacle clearance 1.044 m (plan 0.186 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   84.26 s  REJOIN: back on the path at 0.035 m after 1.9 s
-   84.46 s  REJOIN: lateral error -0.475 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   84.54 s  obstacle passed, back to the global path
-   84.78 s  REJOIN: back on the path at 0.098 m after 0.3 s
-   84.93 s  static tracks 5 (nearest 1.08 m), dynamic 2, align q 0.16
-   85.02 s  obstacle idx 395-409: pass left offset +0.40 m, obstacle clearance 0.009 m (plan 0.042 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.31
-   85.02 s  dynamic track 54 (rival-sized): clearance -0.160 m at t+0.25 s -> stop
-   85.26 s  REJOIN: lateral error -0.487 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   85.88 s  obstacle passed, back to the global path
-   86.02 s  obstacle idx 402-419: pass left offset +0.08 m, obstacle clearance 0.017 m (plan 0.157 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.33
-   87.06 s  static tracks 8 (nearest 0.34 m), dynamic 1, align q 0.23
-   87.29 s  obstacle passed, back to the global path
-   87.49 s  STUCK: no progress for 3.0 s, reversing 0.50 m steering left (attempt 1/3, 1.27 m clear behind from the trail)
-   88.02 s  obstacle idx 402-418: pass left offset +0.16 m, obstacle clearance 0.089 m (plan 0.335 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.43
-   89.13 s  static tracks 6 (nearest 0.48 m), dynamic 2, align q 0.05
-   89.63 s  obstacle passed, back to the global path
-   89.63 s  dynamic track 62 (obstacle-sized): clearance 0.346 m at t+0.00 s -> slow
-   90.57 s  reverse finished after 0.44 m, re-planning and restarting
-   90.67 s  REJOIN: lateral error 0.774 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   90.91 s  dynamic track 64 (obstacle-sized): clearance 0.074 m at t+0.00 s -> stop
-   91.23 s  static tracks 7 (nearest 4.00 m), dynamic 0, align q 0.27
-   93.33 s  static tracks 7 (nearest 3.76 m), dynamic 0, align q 0.40
-   93.87 s  REJOIN: back on the path at -0.139 m after 3.2 s
-   95.38 s  static tracks 7 (nearest 3.08 m), dynamic 0, align q 0.53
-   96.25 s  obstacle idx 414-425: pass right offset -0.08 m, obstacle clearance 3.740 m (plan 0.317 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   97.49 s  static tracks 7 (nearest 1.87 m), dynamic 0, align q 0.26
-   99.66 s  static tracks 7 (nearest 1.63 m), dynamic 0, align q 0.34
-  100.77 s  dynamic track 76 (rival-sized): clearance -0.561 m at t+0.75 s -> stop
-  101.75 s  static tracks 13 (nearest 0.84 m), dynamic 2, align q 0.26
-  101.88 s  dynamic track 76 (rival-sized): clearance 0.159 m at t+0.00 s -> follow
-  102.37 s  REJOIN: lateral error 0.371 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-  103.62 s  obstacle passed, back to the global path
-  103.83 s  obstacle idx 420-421: pass left offset +0.00 m, obstacle clearance 0.062 m (plan 0.012 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.39
-  103.83 s  obstacle idx 453-485: pass left offset +0.04 m, obstacle clearance 0.062 m (plan 0.026 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.39
-  103.87 s  static tracks 12 (nearest 0.27 m), dynamic 0, align q 0.42
-  104.26 s  dynamic track 91 (rival-sized): clearance -0.393 m at t+1.75 s -> stop
-  105.37 s  REJOIN: back on the path at 0.140 m after 3.0 s
-  105.85 s  dynamic track 91 (rival-sized): clearance -0.841 m at t+2.00 s -> stop
-  105.91 s  static tracks 12 (nearest 0.79 m), dynamic 3, align q 0.38
-  106.37 s  obstacle passed, back to the global path
-  106.99 s  obstacle idx 445-464: pass left offset +0.68 m, obstacle clearance 0.009 m (plan 0.160 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.31
-  107.19 s  dynamic track 106 (rival-sized): clearance -0.156 m at t+0.75 s -> stop
-  107.56 s  obstacle passed, back to the global path
-  107.75 s  obstacle idx 442-457: pass left offset +0.68 m, obstacle clearance 0.005 m (plan 0.019 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.31
-  107.95 s  static tracks 13 (nearest 1.29 m), dynamic 4, align q 0.23
-  109.18 s  REJOIN: lateral error 0.365 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-  109.36 s  dynamic track 113 (rival-sized): clearance -0.035 m at t+0.75 s -> stop
-  110.05 s  static tracks 14 (nearest 0.76 m), dynamic 4, align q 0.06
-  110.67 s  dynamic track 120 (rival-sized): clearance -0.474 m at t+0.75 s -> stop
-  112.17 s  static tracks 17 (nearest 0.92 m), dynamic 5, align q 0.41
-  112.88 s  REJOIN: back on the path at 0.140 m after 3.7 s
-  113.07 s  obstacle passed, back to the global path
-  113.34 s  obstacle idx 456-508: pass left offset +0.24 m, obstacle clearance 0.007 m (plan 0.006 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.31
-  113.34 s  dynamic track 123 (obstacle-sized): clearance -0.048 m at t+1.75 s -> stop
-  114.20 s  obstacle passed, back to the global path
-  114.25 s  static tracks 20 (nearest 0.47 m), dynamic 3, align q 0.33
-  114.42 s  obstacle idx 465-519: pass left offset +0.24 m, obstacle clearance 0.003 m (plan 0.030 m), wall clearance 0.100 m, feasible=False [rollout], speed cap 0.30
-  114.65 s  dynamic track 85 (obstacle-sized): clearance 0.282 m at t+0.00 s -> follow
-  116.22 s  dynamic track 137 (obstacle-sized): clearance 0.349 m at t+1.75 s -> slow
-  116.27 s  static tracks 18 (nearest 0.56 m), dynamic 2, align q 0.53
-  117.55 s  dynamic track 153 (rival-sized): clearance 0.345 m at t+1.00 s -> follow
-  118.43 s  obstacle passed, back to the global path
- ... 161 more

Raw samples: `race_raw.csv` (2354 rows).
