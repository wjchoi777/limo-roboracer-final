# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q2

- date: 2026-11-05T21:21:34
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 0.80 m/s, a_lat <= 1.20 m/s2
- obstacle avoidance: on
- run time 239.70 s, laps **3** of 3 requested
- ended because: **completed 3 laps**

## self check

- ok: /scan 7.5 Hz, 720 beams, 240.0 deg span
- ok: /odom 763 messages
- ok: map -> base_link fresh (0.004 s), pose (0.01, -0.01, 0.02 rad)
- ok: map -> odom: 28 messages, single publisher
- ok: odom -> base_link: 763 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx 0.0440 yy 0.0318 aa 0.0261
- ok: wall clearance at the start pose 0.602 m
- ok: 0.429 m from the global path

## laps

| lap | time s | max abs lateral error m | mean abs lateral error m |
|---|---|---|---|
| 1 | 53.48 | 0.5257 | 0.0287 |
| 2 | 78.72 | 0.6912 | 0.0560 |
| 3 | 107.39 | 1.0742 | 0.1112 |

- whole run: max |lateral error| 1.0742 m, mean 0.0731 m

## localization error against ground truth

- 2138 samples from `/odom`
- position error mean **0.0862 m**, max **0.6978 m**
- heading error mean 0.0393 rad (2.25 deg), max 0.8418 rad (48.23 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 1705 frames, applied 23% of them, mean quality 0.175
  - correction magnitude: mean |dx| 0.0626 m, |dy| 0.0327 m, |dyaw| 0.02936 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06968 rad (3.99 deg)
- tracks created: 138; ghost-driven avoidance events: 0
- longest standstill 0.43 s, stuck recovery attempts 0
- /scan 7.8 Hz, 1893 messages
- `/odom` 47339 messages
- /limo_status 0 messages
- `map -> odom`: 249 messages, 0 stamp regressions
- `odom -> base_link`: 44981 messages, 0 stamp regressions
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
-   53.48 s  lap 1: 53.48 s, max |lateral error| 0.526 m
-   74.48 s  static tracks 1 (nearest 2.86 m), dynamic 0, align q 0.26
-   74.59 s  obstacle idx 374-376: pass right offset -0.44 m, obstacle clearance 0.225 m, wall clearance 0.403 m, feasible=True, speed cap 0.75
-   75.43 s  dynamic track 9 (rival-sized): clearance 0.071 m at t+1.25 s -> stop
-   75.44 s  map -> base_link is 0.65 s old, holding stop
-   75.51 s  obstacle passed, back to the global path
-   76.53 s  static tracks 1 (nearest 0.91 m), dynamic 1, align q 0.23
-   78.58 s  static tracks 1 (nearest 2.02 m), dynamic 1, align q 0.12
-   79.21 s  obstacle idx 409-415: pass left offset +0.32 m, obstacle clearance 0.231 m, wall clearance 0.255 m, feasible=True, speed cap 0.76
-   79.90 s  map -> base_link is 0.54 s old, holding stop
-   80.12 s  obstacle passed, back to the global path
-   80.63 s  static tracks 1 (nearest 3.30 m), dynamic 2, align q 0.22
-   81.39 s  dynamic track 8 (obstacle-sized): clearance 0.335 m at t+2.00 s -> follow
-   82.68 s  static tracks 1 (nearest 4.49 m), dynamic 1, align q 0.11
-   82.68 s  dynamic track 8 (obstacle-sized): clearance -0.149 m at t+2.00 s -> follow
-   83.71 s  dynamic track 8 (obstacle-sized): clearance 0.075 m at t+2.00 s -> follow
-   84.73 s  static tracks 1 (nearest 5.75 m), dynamic 1, align q 0.15
-   84.73 s  dynamic track 8 (obstacle-sized): clearance 0.258 m at t+2.00 s -> follow
-   85.75 s  dynamic track 8 (obstacle-sized): clearance 0.239 m at t+1.25 s -> follow
-   86.78 s  static tracks 1 (nearest 6.91 m), dynamic 1, align q 0.09
-   86.78 s  dynamic track 8 (obstacle-sized): clearance -0.029 m at t+2.00 s -> follow
-   87.81 s  dynamic track 8 (obstacle-sized): clearance -0.188 m at t+1.75 s -> follow
-   88.83 s  static tracks 1 (nearest 8.18 m), dynamic 1, align q 0.05
-   88.84 s  dynamic track 8 (obstacle-sized): clearance -0.038 m at t+1.25 s -> follow
-   89.87 s  obstacle idx 491-499: pass right offset -0.52 m, obstacle clearance 0.244 m, wall clearance 0.071 m, feasible=True, speed cap 0.79
-   90.06 s  dynamic track 8 (obstacle-sized): clearance -0.094 m at t+2.00 s -> follow
-   90.74 s  map -> base_link is 0.52 s old, holding stop
-   90.88 s  static tracks 2 (nearest 0.37 m), dynamic 1, align q 0.03
-   91.26 s  obstacle passed, back to the global path
-   91.27 s  dynamic track 14 (obstacle-sized): clearance -0.078 m at t+0.50 s -> stop
-   91.54 s  obstacle idx 500-508: pass right offset -0.60 m, obstacle clearance 0.191 m, wall clearance 0.050 m, feasible=True, speed cap 0.68
-   92.59 s  dynamic track 14 (obstacle-sized): clearance -0.120 m at t+0.25 s -> stop
-   92.59 s  map -> base_link is 0.66 s old, holding stop
-   92.97 s  static tracks 2 (nearest 0.29 m), dynamic 1, align q 0.18
-   93.45 s  dynamic track 15 (obstacle-sized): clearance 0.305 m at t+2.00 s -> follow
-   93.66 s  obstacle passed, back to the global path
-   93.66 s  map -> base_link is 0.52 s old, holding stop
-   94.34 s  dynamic track 15 (obstacle-sized): clearance 0.161 m at t+2.00 s -> follow
-   94.98 s  static tracks 2 (nearest 1.26 m), dynamic 1, align q 0.06
-   95.36 s  dynamic track 15 (obstacle-sized): clearance 0.130 m at t+1.75 s -> follow
-   96.38 s  dynamic track 15 (obstacle-sized): clearance 0.026 m at t+2.00 s -> follow
-   97.02 s  static tracks 2 (nearest 2.41 m), dynamic 1, align q 0.09
-   97.41 s  dynamic track 15 (obstacle-sized): clearance -0.175 m at t+1.50 s -> follow
-   98.43 s  dynamic track 15 (obstacle-sized): clearance -0.183 m at t+2.00 s -> follow
-   99.08 s  static tracks 2 (nearest 3.52 m), dynamic 1, align q 0.06
-   99.33 s  obstacle idx 560-568: pass right offset -0.68 m, obstacle clearance 0.229 m, wall clearance 0.300 m, feasible=True, speed cap 0.76
-   99.70 s  obstacle passed, back to the global path
-   99.70 s  dynamic track 15 (obstacle-sized): clearance -0.073 m at t+1.25 s -> follow
-   99.85 s  obstacle idx 561-565: pass right offset -0.56 m, obstacle clearance 0.250 m, wall clearance 0.300 m, feasible=True, speed cap 0.80
-  100.04 s  obstacle passed, back to the global path
-  100.04 s  map -> base_link is 0.65 s old, holding stop
-  100.74 s  dynamic track 24 (obstacle-sized): clearance -0.177 m at t+1.25 s -> follow
-  101.13 s  static tracks 1 (nearest 4.54 m), dynamic 1, align q 0.21
-  101.77 s  dynamic track 24 (obstacle-sized): clearance 0.013 m at t+1.50 s -> follow
-  102.65 s  obstacle idx 582-591: pass right offset -0.60 m, obstacle clearance 0.225 m, wall clearance 0.412 m, feasible=True, speed cap 0.75
-  103.00 s  dynamic track 24 (obstacle-sized): clearance -0.064 m at t+2.00 s -> follow
-  103.20 s  static tracks 2 (nearest 0.40 m), dynamic 1, align q 0.22
-  103.65 s  map -> base_link is 0.69 s old, holding stop
-  104.05 s  dynamic track 26 (obstacle-sized): clearance -0.088 m at t+1.50 s -> follow
-  104.08 s  obstacle passed, back to the global path
-  104.97 s  dynamic track 25 (obstacle-sized): clearance -0.168 m at t+0.75 s -> follow
-  105.22 s  static tracks 1 (nearest 5.61 m), dynamic 1, align q 0.25
-  105.99 s  dynamic track 25 (obstacle-sized): clearance -0.173 m at t+1.50 s -> follow
-  107.02 s  dynamic track 25 (obstacle-sized): clearance -0.224 m at t+1.50 s -> follow
-  107.27 s  static tracks 1 (nearest 5.42 m), dynamic 1, align q 0.08
-  107.83 s  obstacle idx 626-634: pass right offset -0.68 m, obstacle clearance 0.233 m, wall clearance 0.250 m, feasible=True, speed cap 0.77
-  108.72 s  map -> base_link is 0.70 s old, holding stop
-  109.07 s  dynamic track 31 (obstacle-sized): clearance -0.188 m at t+1.00 s -> follow
-  109.28 s  static tracks 2 (nearest 0.06 m), dynamic 2, align q 0.49
-  110.78 s  map -> base_link is 1.02 s old, holding stop
-  111.42 s  dynamic track 34 (rival-sized): clearance -0.150 m at t+2.00 s -> stop
-  111.46 s  static tracks 3 (nearest 0.49 m), dynamic 0, align q 0.33
-  112.02 s  map -> base_link is 0.57 s old, holding stop
-  113.55 s  map -> base_link is 0.66 s old, holding stop
-  113.67 s  static tracks 3 (nearest 0.92 m), dynamic 1, align q 0.24
-  114.28 s  dynamic track 35 (obstacle-sized): clearance -0.123 m at t+1.50 s -> stop
-  114.70 s  map -> base_link is 0.68 s old, holding stop
-  115.32 s  dynamic track 35 (obstacle-sized): clearance 0.325 m at t+1.25 s -> slow
-  115.82 s  static tracks 4 (nearest 1.05 m), dynamic 0, align q 0.17
-  116.24 s  map -> base_link is 0.78 s old, holding stop
-  117.14 s  dynamic track 41 (obstacle-sized): clearance 0.239 m at t+2.00 s -> follow
-  117.34 s  map -> base_link is 0.60 s old, holding stop
-  117.91 s  static tracks 2 (nearest 1.06 m), dynamic 1, align q 0.43
-  118.27 s  dynamic track 41 (obstacle-sized): clearance 0.309 m at t+1.50 s -> slow
-  118.85 s  map -> base_link is 0.56 s old, holding stop
-  120.01 s  static tracks 3 (nearest 0.81 m), dynamic 1, align q 0.36
-  120.37 s  dynamic track 41 (obstacle-sized): clearance 0.255 m at t+2.00 s -> follow
-  120.76 s  map -> base_link is 0.64 s old, holding stop
-  122.20 s  static tracks 4 (nearest 0.86 m), dynamic 1, align q 0.18
-  122.37 s  map -> base_link is 0.60 s old, holding stop
-  123.17 s  dynamic track 53 (rival-sized): clearance 0.079 m at t+1.75 s -> follow
-  123.56 s  map -> base_link is 0.65 s old, holding stop
-  123.66 s  obstacle passed, back to the global path
-  124.12 s  obstacle idx 744-746: pass right offset -0.64 m, obstacle clearance 0.257 m, wall clearance 0.200 m, feasible=True, speed cap 0.80
-  124.36 s  dynamic track 53 (obstacle-sized): clearance 0.170 m at t+0.00 s -> stop
-  124.40 s  static tracks 5 (nearest 0.83 m), dynamic 0, align q 0.14
-  124.89 s  obstacle passed, back to the global path
-  124.90 s  map -> base_link is 0.52 s old, holding stop
-  125.33 s  dynamic track 59 (obstacle-sized): clearance -0.083 m at t+2.00 s -> follow
-  126.35 s  dynamic track 59 (obstacle-sized): clearance 0.254 m at t+2.00 s -> follow
-  126.48 s  static tracks 4 (nearest 1.31 m), dynamic 1, align q 0.05
-  127.51 s  dynamic track 59 (obstacle-sized): clearance 0.056 m at t+2.00 s -> follow
-  128.54 s  static tracks 4 (nearest 1.78 m), dynamic 1, align q 0.09
-  128.54 s  dynamic track 59 (obstacle-sized): clearance 0.290 m at t+2.00 s -> follow
-  129.56 s  dynamic track 59 (obstacle-sized): clearance 0.210 m at t+2.00 s -> follow
-  130.59 s  static tracks 4 (nearest 2.24 m), dynamic 1, align q 0.20
-  130.59 s  dynamic track 59 (obstacle-sized): clearance -0.072 m at t+2.00 s -> follow
-  131.61 s  dynamic track 59 (obstacle-sized): clearance -0.058 m at t+2.00 s -> follow
-  132.20 s  lap 2: 78.72 s, max |lateral error| 0.691 m
-  132.63 s  static tracks 4 (nearest 2.76 m), dynamic 1, align q 0.28
-  132.63 s  dynamic track 59 (obstacle-sized): clearance -0.134 m at t+1.25 s -> follow
-  133.53 s  obstacle idx 20-23: pass right offset -0.32 m, obstacle clearance 0.229 m, wall clearance 0.400 m, feasible=True, speed cap 0.76
-  133.89 s  dynamic track 59 (obstacle-sized): clearance 0.035 m at t+1.75 s -> follow
-  134.43 s  map -> base_link is 0.67 s old, holding stop
-  134.55 s  obstacle passed, back to the global path
-  134.68 s  static tracks 3 (nearest 3.02 m), dynamic 2, align q 0.22
-  134.81 s  dynamic track 59 (obstacle-sized): clearance -0.195 m at t+0.75 s -> follow
-  135.83 s  dynamic track 61 (obstacle-sized): clearance -0.107 m at t+2.00 s -> follow
-  136.74 s  static tracks 3 (nearest 3.34 m), dynamic 1, align q 0.23
- ... 197 more

Raw samples: `race_raw.csv` (2138 rows).
