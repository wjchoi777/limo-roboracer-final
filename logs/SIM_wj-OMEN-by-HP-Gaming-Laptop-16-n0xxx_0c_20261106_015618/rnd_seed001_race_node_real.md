# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q2

- date: 2026-11-06T01:44:12
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 0.80 m/s, a_lat <= 1.20 m/s2
- obstacle avoidance: on
- run time 197.55 s, laps **3** of 3 requested
- ended because: **completed 3 laps**

## self check

- ok: /scan 7.8 Hz, 720 beams, 240.0 deg span
- ok: /odom 890 messages
- ok: map -> base_link fresh (0.004 s), pose (-0.00, -0.01, 0.00 rad)
- ok: map -> odom: 28 messages, single publisher
- ok: odom -> base_link: 890 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx -0.0000 yy -0.0000 aa 0.0000
- ok: wall clearance at the start pose 0.602 m
- ok: 0.423 m from the global path

## laps

| lap | time s | max abs lateral error m | mean abs lateral error m |
|---|---|---|---|
| 1 | 80.06 | 0.8675 | 0.1014 |
| 2 | 59.81 | 1.0138 | 0.0513 |
| 3 | 57.52 | 0.8308 | 0.0515 |

- whole run: max |lateral error| 1.0138 m, mean 0.0687 m

## localization error against ground truth

- 1676 samples from `/odom`
- position error mean **0.0790 m**, max **0.6446 m**
- heading error mean 0.0462 rad (2.65 deg), max 0.9944 rad (56.98 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 1320 frames, applied 23% of them, mean quality 0.178
  - correction magnitude: mean |dx| 0.0523 m, |dy| 0.0290 m, |dyaw| 0.02938 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06950 rad (3.98 deg)
- tracks created: 59; ghost-driven avoidance events: 0
- longest standstill 0.07 s, stuck recovery attempts 1
  -   49.62 s  {'t': 49.62243056297302, 'event': 'reverse_start', 'held_s': 3.1223747730255127, 'attempt': 1, 'rear_clear_m': 1.379753942916396}
  -   52.73 s  {'t': 52.7294282913208, 'event': 'reverse_done', 'distance_m': 0.6774558773894778, 'attempt': 1}
- /scan 7.8 Hz, 1569 messages
- `/odom` 37122 messages
- /limo_status 0 messages
- `map -> odom`: 236 messages, 0 stamp regressions
- `odom -> base_link`: 35247 messages, 0 stamp regressions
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
-   18.08 s  static tracks 1 (nearest 2.80 m), dynamic 0, align q 0.15
-   20.13 s  static tracks 1 (nearest 1.25 m), dynamic 0, align q 0.31
-   22.19 s  static tracks 1 (nearest 1.07 m), dynamic 0, align q 0.12
-   24.23 s  static tracks 1 (nearest 2.00 m), dynamic 0, align q 0.06
-   26.27 s  static tracks 1 (nearest 2.76 m), dynamic 0, align q 0.25
-   28.33 s  static tracks 1 (nearest 3.77 m), dynamic 0, align q 0.08
-   30.37 s  static tracks 1 (nearest 5.06 m), dynamic 0, align q 0.08
-   32.43 s  static tracks 1 (nearest 6.26 m), dynamic 0, align q 0.06
-   34.48 s  static tracks 1 (nearest 7.49 m), dynamic 0, align q 0.16
-   36.52 s  static tracks 1 (nearest 8.76 m), dynamic 0, align q 0.06
-   38.57 s  static tracks 1 (nearest 9.61 m), dynamic 0, align q 0.15
-   39.01 s  obstacle idx 627-638: pass right offset -0.72 m, obstacle clearance 0.354 m (plan 0.332 m), wall clearance 0.206 m, feasible=True [rollout], speed cap 0.80
-   39.83 s  map -> base_link is 0.66 s old, holding stop
-   40.66 s  static tracks 2 (nearest 2.01 m), dynamic 0, align q 0.50
-   40.86 s  map -> base_link is 0.51 s old, holding stop
-   42.24 s  map -> base_link is 0.78 s old, holding stop
-   42.85 s  dynamic track 4 (unknown): clearance -0.045 m at t+0.75 s -> stop
-   42.88 s  static tracks 3 (nearest 0.69 m), dynamic 0, align q 0.29
-   43.78 s  map -> base_link is 0.78 s old, holding stop
-   43.95 s  obstacle passed, back to the global path
-   43.95 s  dynamic track 9 (obstacle-sized): clearance -0.025 m at t+1.25 s -> stop
-   44.92 s  obstacle idx 627-641: pass right offset -0.64 m, obstacle clearance 0.001 m (plan 0.333 m), wall clearance 0.292 m, feasible=False [rollout], speed cap 0.30
-   44.97 s  static tracks 2 (nearest 2.10 m), dynamic 1, align q 0.17
-   45.81 s  map -> base_link is 0.67 s old, holding stop
-   47.14 s  static tracks 3 (nearest 0.28 m), dynamic 0, align q 0.47
-   48.07 s  map -> base_link is 0.70 s old, holding stop
-   49.10 s  map -> base_link is 0.53 s old, holding stop
-   49.21 s  static tracks 3 (nearest 0.50 m), dynamic 0, align q 0.40
-   49.62 s  STUCK: no progress for 3.1 s, reversing 0.40 m steering right (attempt 1/3, 1.38 m clear behind from the trail)
-   50.29 s  map -> base_link is 0.56 s old, holding stop
-   51.42 s  map -> base_link is 0.54 s old, holding stop
-   51.50 s  static tracks 5 (nearest 0.44 m), dynamic 0, align q 0.48
-   52.70 s  map -> base_link is 0.79 s old, holding stop
-   52.73 s  reverse finished after 0.68 m, re-planning and restarting
-   53.53 s  static tracks 5 (nearest 0.70 m), dynamic 0, align q 0.47
-   53.74 s  map -> base_link is 0.51 s old, holding stop
-   55.04 s  map -> base_link is 0.73 s old, holding stop
-   55.66 s  dynamic track 14 (obstacle-sized): clearance -0.102 m at t+1.00 s -> follow
-   55.70 s  static tracks 3 (nearest 1.64 m), dynamic 1, align q 0.31
-   56.38 s  map -> base_link is 0.68 s old, holding stop
-   57.07 s  dynamic track 14 (obstacle-sized): clearance 0.346 m at t+0.25 s -> slow
-   57.46 s  map -> base_link is 0.60 s old, holding stop
-   57.85 s  static tracks 4 (nearest 1.32 m), dynamic 1, align q 0.40
-   57.99 s  dynamic track 14 (obstacle-sized): clearance -0.108 m at t+0.00 s -> follow
-   58.83 s  map -> base_link is 0.62 s old, holding stop
-   59.89 s  dynamic track 14 (obstacle-sized): clearance 0.346 m at t+0.00 s -> slow
-   59.94 s  static tracks 4 (nearest 1.44 m), dynamic 1, align q 0.48
-   60.09 s  map -> base_link is 0.51 s old, holding stop
-   61.39 s  dynamic track 14 (obstacle-sized): clearance -0.013 m at t+0.00 s -> follow
-   61.98 s  static tracks 4 (nearest 1.16 m), dynamic 1, align q 0.33
-   62.80 s  map -> base_link is 0.53 s old, holding stop
-   63.95 s  map -> base_link is 0.65 s old, holding stop
-   63.98 s  static tracks 6 (nearest 0.67 m), dynamic 0, align q 0.47
-   65.93 s  map -> base_link is 0.50 s old, holding stop
-   66.10 s  static tracks 10 (nearest 0.58 m), dynamic 0, align q 0.38
-   67.75 s  map -> base_link is 0.90 s old, holding stop
-   68.22 s  static tracks 9 (nearest 0.48 m), dynamic 0, align q 0.13
-   69.40 s  map -> base_link is 0.58 s old, holding stop
-   70.54 s  static tracks 9 (nearest 0.42 m), dynamic 0, align q 0.20
-   70.81 s  map -> base_link is 0.74 s old, holding stop
-   72.12 s  map -> base_link is 0.50 s old, holding stop
-   72.80 s  static tracks 8 (nearest 0.37 m), dynamic 0, align q 0.45
-   73.30 s  map -> base_link is 0.55 s old, holding stop
-   73.41 s  obstacle passed, back to the global path
-   74.81 s  static tracks 8 (nearest 1.45 m), dynamic 0, align q 0.20
-   76.86 s  static tracks 7 (nearest 3.30 m), dynamic 0, align q 0.05
-   78.91 s  static tracks 7 (nearest 5.10 m), dynamic 0, align q 0.09
-   80.06 s  lap 1: 80.06 s, max |lateral error| 0.868 m
-   80.96 s  static tracks 7 (nearest 6.98 m), dynamic 0, align q 0.18
-   83.00 s  static tracks 6 (nearest 8.60 m), dynamic 0, align q 0.09
-   85.05 s  static tracks 6 (nearest 9.86 m), dynamic 0, align q 0.21
-   87.11 s  static tracks 6 (nearest 11.40 m), dynamic 0, align q 0.13
-   89.15 s  static tracks 4 (nearest 12.76 m), dynamic 0, align q 0.08
-   97.86 s  static tracks 1 (nearest 2.81 m), dynamic 0, align q 0.23
-   99.19 s  map -> base_link is 0.67 s old, holding stop
-   99.91 s  static tracks 1 (nearest 1.56 m), dynamic 0, align q 0.28
-  101.95 s  static tracks 1 (nearest 0.74 m), dynamic 0, align q 0.46
-  104.01 s  static tracks 1 (nearest 1.97 m), dynamic 0, align q 0.28
-  106.06 s  static tracks 1 (nearest 2.53 m), dynamic 0, align q 0.20
-  108.10 s  static tracks 1 (nearest 3.44 m), dynamic 0, align q 0.15
-  110.16 s  static tracks 1 (nearest 4.62 m), dynamic 0, align q 0.12
-  112.21 s  static tracks 1 (nearest 5.82 m), dynamic 0, align q 0.06
-  114.25 s  static tracks 1 (nearest 7.05 m), dynamic 0, align q 0.08
-  116.30 s  static tracks 1 (nearest 8.36 m), dynamic 0, align q 0.07
-  118.34 s  static tracks 1 (nearest 9.34 m), dynamic 0, align q 0.36
-  119.30 s  obstacle idx 628-640: pass right offset -0.64 m, obstacle clearance 0.358 m (plan 0.344 m), wall clearance 0.269 m, feasible=True [rollout], speed cap 0.80
-  120.15 s  map -> base_link is 0.60 s old, holding stop
-  120.49 s  static tracks 2 (nearest 2.09 m), dynamic 0, align q 0.14
-  122.42 s  map -> base_link is 0.73 s old, holding stop
-  122.58 s  static tracks 2 (nearest 1.15 m), dynamic 0, align q 0.02
-  123.85 s  map -> base_link is 0.65 s old, holding stop
-  124.92 s  static tracks 6 (nearest 0.49 m), dynamic 0, align q 0.35
-  125.15 s  map -> base_link is 0.74 s old, holding stop
-  126.29 s  map -> base_link is 0.56 s old, holding stop
-  126.97 s  static tracks 4 (nearest 1.04 m), dynamic 0, align q 0.33
-  127.42 s  map -> base_link is 0.61 s old, holding stop
-  128.55 s  map -> base_link is 0.56 s old, holding stop
-  129.18 s  static tracks 4 (nearest 0.89 m), dynamic 0, align q 0.62
-  129.59 s  map -> base_link is 0.50 s old, holding stop
-  129.75 s  obstacle passed, back to the global path
-  131.28 s  static tracks 5 (nearest 1.85 m), dynamic 0, align q 0.50
-  133.34 s  static tracks 5 (nearest 3.91 m), dynamic 0, align q 0.04
-  135.38 s  static tracks 5 (nearest 5.77 m), dynamic 0, align q 0.00
-  137.44 s  static tracks 5 (nearest 7.81 m), dynamic 0, align q 0.17
-  139.47 s  static tracks 5 (nearest 9.73 m), dynamic 0, align q 0.38
-  139.87 s  lap 2: 59.81 s, max |lateral error| 1.014 m
-  141.53 s  static tracks 5 (nearest 11.66 m), dynamic 0, align q 0.17
-  143.58 s  static tracks 5 (nearest 13.61 m), dynamic 0, align q 0.10
-  145.63 s  static tracks 5 (nearest 15.53 m), dynamic 0, align q 0.14
-  147.68 s  static tracks 5 (nearest 17.51 m), dynamic 0, align q 0.17
-  149.73 s  static tracks 2 (nearest 19.51 m), dynamic 0, align q 0.19
-  151.77 s  static tracks 2 (nearest 20.89 m), dynamic 0, align q 0.11
-  153.82 s  static tracks 2 (nearest 20.68 m), dynamic 0, align q 0.11
-  157.79 s  static tracks 1 (nearest 2.76 m), dynamic 0, align q 0.19
-  159.84 s  static tracks 1 (nearest 1.13 m), dynamic 0, align q 0.22
-  161.29 s  map -> base_link is 0.53 s old, holding stop
-  161.88 s  static tracks 1 (nearest 1.06 m), dynamic 0, align q 0.45
-  163.94 s  static tracks 1 (nearest 2.63 m), dynamic 0, align q 0.13
-  165.99 s  static tracks 1 (nearest 4.10 m), dynamic 0, align q 0.13
- ... 20 more

Raw samples: `race_raw.csv` (1676 rows).
