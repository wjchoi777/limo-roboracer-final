# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q2

- date: 2026-11-05T21:35:12
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 0.80 m/s, a_lat <= 1.20 m/s2
- obstacle avoidance: on
- run time 182.84 s, laps **3** of 3 requested
- ended because: **completed 3 laps**

## self check

- ok: /scan 7.8 Hz, 720 beams, 240.0 deg span
- ok: /odom 840 messages
- ok: map -> base_link fresh (0.004 s), pose (-0.00, -0.01, 0.00 rad)
- ok: map -> odom: 27 messages, single publisher
- ok: odom -> base_link: 841 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx -0.0000 yy -0.0000 aa 0.0000
- ok: wall clearance at the start pose 0.602 m
- ok: 0.423 m from the global path

## laps

| lap | time s | max abs lateral error m | mean abs lateral error m |
|---|---|---|---|
| 1 | 62.33 | 0.9018 | 0.0857 |
| 2 | 62.04 | 0.8703 | 0.0882 |
| 3 | 58.32 | 0.3726 | 0.0429 |

- whole run: max |lateral error| 0.9018 m, mean 0.0730 m

## localization error against ground truth

- 1657 samples from `/odom`
- position error mean **0.0860 m**, max **0.5470 m**
- heading error mean 0.0267 rad (1.53 deg), max 0.7198 rad (41.24 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 1308 frames, applied 22% of them, mean quality 0.171
  - correction magnitude: mean |dx| 0.0558 m, |dy| 0.0272 m, |dyaw| 0.02753 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06942 rad (3.98 deg)
- tracks created: 24; ghost-driven avoidance events: 0
- longest standstill 0.20 s, stuck recovery attempts 0
- /scan 7.8 Hz, 1454 messages
- `/odom` 37093 messages
- /limo_status 0 messages
- `map -> odom`: 225 messages, 0 stamp regressions
- `odom -> base_link`: 35244 messages, 0 stamp regressions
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
-    6.55 s  static tracks 1 (nearest 2.75 m), dynamic 0, align q 0.02
-    6.68 s  obstacle idx 144-148: pass right offset -0.32 m, obstacle clearance 0.222 m, wall clearance 0.250 m, feasible=True, speed cap 0.74
-    7.35 s  map -> base_link is 0.58 s old, holding stop
-    8.39 s  map -> base_link is 0.62 s old, holding stop
-    8.60 s  static tracks 1 (nearest 1.62 m), dynamic 0, align q 0.11
-    9.73 s  map -> base_link is 0.64 s old, holding stop
-   10.77 s  static tracks 1 (nearest 0.88 m), dynamic 0, align q 0.27
-   10.92 s  map -> base_link is 0.69 s old, holding stop
-   12.04 s  map -> base_link is 0.51 s old, holding stop
-   12.85 s  static tracks 1 (nearest 0.67 m), dynamic 0, align q 0.25
-   13.19 s  map -> base_link is 0.59 s old, holding stop
-   14.42 s  map -> base_link is 0.64 s old, holding stop
-   14.87 s  static tracks 2 (nearest 0.30 m), dynamic 0, align q 0.23
-   15.58 s  map -> base_link is 0.56 s old, holding stop
-   15.77 s  obstacle passed, back to the global path
-   16.92 s  static tracks 2 (nearest 1.71 m), dynamic 0, align q 0.52
-   18.97 s  static tracks 2 (nearest 2.79 m), dynamic 0, align q 0.25
-   21.02 s  static tracks 2 (nearest 3.09 m), dynamic 0, align q 0.11
-   23.07 s  static tracks 2 (nearest 3.74 m), dynamic 0, align q 0.17
-   25.12 s  static tracks 2 (nearest 4.79 m), dynamic 0, align q 0.20
-   27.17 s  static tracks 2 (nearest 6.24 m), dynamic 0, align q 0.08
-   29.22 s  static tracks 2 (nearest 7.71 m), dynamic 0, align q 0.09
-   31.26 s  static tracks 2 (nearest 9.01 m), dynamic 0, align q 0.13
-   33.31 s  static tracks 2 (nearest 10.35 m), dynamic 0, align q 0.15
-   35.36 s  static tracks 2 (nearest 11.87 m), dynamic 0, align q 0.17
-   37.41 s  static tracks 2 (nearest 13.35 m), dynamic 0, align q 0.01
-   39.46 s  static tracks 1 (nearest 14.90 m), dynamic 0, align q 0.09
-   41.51 s  static tracks 1 (nearest 16.41 m), dynamic 0, align q 0.18
-   50.60 s  static tracks 1 (nearest 2.76 m), dynamic 0, align q 0.01
-   50.76 s  obstacle idx 735-737: pass left offset +0.20 m, obstacle clearance 0.231 m, wall clearance 0.600 m, feasible=True, speed cap 0.76
-   51.52 s  map -> base_link is 0.59 s old, holding stop
-   52.56 s  map -> base_link is 0.56 s old, holding stop
-   52.78 s  static tracks 1 (nearest 1.69 m), dynamic 0, align q 0.11
-   53.73 s  map -> base_link is 0.61 s old, holding stop
-   54.78 s  static tracks 1 (nearest 0.72 m), dynamic 0, align q 0.30
-   54.96 s  map -> base_link is 0.53 s old, holding stop
-   55.31 s  obstacle passed, back to the global path
-   55.31 s  dynamic track 6 (obstacle-sized): clearance 0.069 m at t+0.00 s -> follow
-   56.37 s  dynamic track 6 (obstacle-sized): clearance -0.189 m at t+1.25 s -> follow
-   57.39 s  dynamic track 6 (obstacle-sized): clearance -0.199 m at t+0.00 s -> follow
-   58.41 s  dynamic track 6 (obstacle-sized): clearance 0.123 m at t+0.00 s -> stop
-   62.33 s  lap 1: 62.33 s, max |lateral error| 0.902 m
-   68.79 s  static tracks 1 (nearest 2.68 m), dynamic 0, align q 0.09
-   68.92 s  obstacle idx 142-145: pass right offset -0.36 m, obstacle clearance 0.252 m, wall clearance 0.250 m, feasible=True, speed cap 0.80
-   69.74 s  map -> base_link is 0.61 s old, holding stop
-   70.91 s  static tracks 2 (nearest 1.75 m), dynamic 0, align q 0.43
-   71.06 s  map -> base_link is 0.63 s old, holding stop
-   72.18 s  map -> base_link is 0.58 s old, holding stop
-   73.08 s  static tracks 2 (nearest 0.95 m), dynamic 0, align q 0.44
-   73.29 s  map -> base_link is 0.53 s old, holding stop
-   73.97 s  obstacle passed, back to the global path
-   73.97 s  dynamic track 9 (obstacle-sized): clearance -0.058 m at t+0.25 s -> follow
-   74.26 s  obstacle idx 153-174: pass right offset -0.99 m, obstacle clearance 0.227 m, wall clearance 0.050 m, feasible=True, speed cap 0.75
-   74.49 s  map -> base_link is 0.70 s old, holding stop
-   74.90 s  obstacle passed, back to the global path
-   75.07 s  dynamic track 9 (obstacle-sized): clearance -0.115 m at t+0.25 s -> stop
-   75.19 s  static tracks 2 (nearest 0.56 m), dynamic 1, align q 0.40
-   76.10 s  obstacle idx 146-152: pass right offset -0.48 m, obstacle clearance 0.237 m, wall clearance 0.250 m, feasible=True, speed cap 0.77
-   76.83 s  map -> base_link is 0.69 s old, holding stop
-   77.17 s  obstacle passed, back to the global path
-   77.17 s  dynamic track 9 (obstacle-sized): clearance 0.007 m at t+0.50 s -> follow
-   77.24 s  static tracks 2 (nearest 0.60 m), dynamic 1, align q 0.50
-   78.40 s  dynamic track 9 (obstacle-sized): clearance 0.223 m at t+0.00 s -> follow
-   79.29 s  static tracks 2 (nearest 1.83 m), dynamic 1, align q 0.16
-   81.33 s  static tracks 2 (nearest 3.45 m), dynamic 0, align q 0.33
-   83.38 s  static tracks 2 (nearest 5.16 m), dynamic 0, align q 0.16
-   85.44 s  static tracks 2 (nearest 6.78 m), dynamic 0, align q 0.23
-   87.49 s  static tracks 2 (nearest 8.51 m), dynamic 0, align q 0.25
-   89.54 s  static tracks 2 (nearest 10.51 m), dynamic 0, align q 0.18
-   91.58 s  static tracks 2 (nearest 12.52 m), dynamic 0, align q 0.29
-   93.63 s  static tracks 2 (nearest 14.38 m), dynamic 0, align q 0.25
-   95.67 s  static tracks 1 (nearest 25.59 m), dynamic 0, align q 0.08
-   97.73 s  static tracks 1 (nearest 28.57 m), dynamic 0, align q 0.07
-  113.48 s  static tracks 1 (nearest 2.79 m), dynamic 0, align q 0.17
-  113.62 s  obstacle idx 733-735: pass left offset +0.12 m, obstacle clearance 0.239 m, wall clearance 0.700 m, feasible=True, speed cap 0.78
-  114.38 s  map -> base_link is 0.54 s old, holding stop
-  115.45 s  map -> base_link is 0.52 s old, holding stop
-  115.66 s  static tracks 1 (nearest 1.55 m), dynamic 0, align q 0.03
-  117.41 s  map -> base_link is 0.60 s old, holding stop
-  117.80 s  static tracks 1 (nearest 0.87 m), dynamic 0, align q 0.11
-  118.63 s  map -> base_link is 0.64 s old, holding stop
-  118.92 s  obstacle passed, back to the global path
-  118.92 s  dynamic track 13 (obstacle-sized): clearance -0.173 m at t+1.00 s -> follow
-  120.01 s  dynamic track 13 (obstacle-sized): clearance -0.085 m at t+0.00 s -> follow
-  121.04 s  dynamic track 13 (obstacle-sized): clearance 0.212 m at t+0.00 s -> slow
-  124.37 s  lap 2: 62.04 s, max |lateral error| 0.870 m
-  130.77 s  static tracks 1 (nearest 2.72 m), dynamic 0, align q 0.15
-  130.89 s  obstacle idx 144-148: pass right offset -0.28 m, obstacle clearance 0.230 m, wall clearance 0.250 m, feasible=True, speed cap 0.76
-  132.02 s  map -> base_link is 0.63 s old, holding stop
-  132.86 s  static tracks 1 (nearest 1.82 m), dynamic 0, align q 0.25
-  134.18 s  map -> base_link is 0.50 s old, holding stop
-  134.90 s  static tracks 1 (nearest 1.07 m), dynamic 0, align q 0.35
-  135.76 s  map -> base_link is 0.56 s old, holding stop
-  136.89 s  map -> base_link is 0.51 s old, holding stop
-  137.05 s  static tracks 1 (nearest 0.42 m), dynamic 0, align q 0.29
-  138.03 s  map -> base_link is 0.56 s old, holding stop
-  138.50 s  obstacle passed, back to the global path
-  139.09 s  static tracks 1 (nearest 0.82 m), dynamic 0, align q 0.34
-  141.14 s  static tracks 1 (nearest 2.21 m), dynamic 0, align q 0.15
-  143.19 s  static tracks 1 (nearest 2.91 m), dynamic 0, align q 0.13
-  145.24 s  static tracks 1 (nearest 3.55 m), dynamic 0, align q 0.23
-  147.29 s  static tracks 1 (nearest 4.57 m), dynamic 0, align q 0.29
-  149.34 s  static tracks 1 (nearest 6.17 m), dynamic 0, align q 0.21
-  151.39 s  static tracks 1 (nearest 7.63 m), dynamic 0, align q 0.33
-  153.43 s  static tracks 1 (nearest 9.10 m), dynamic 0, align q 0.20
-  155.48 s  static tracks 1 (nearest 10.47 m), dynamic 0, align q 0.11
-  157.53 s  static tracks 1 (nearest 12.04 m), dynamic 0, align q 0.06
-  159.58 s  static tracks 1 (nearest 13.57 m), dynamic 0, align q 0.12
-  161.63 s  static tracks 1 (nearest 15.29 m), dynamic 0, align q 0.05
-  173.55 s  static tracks 1 (nearest 2.75 m), dynamic 0, align q 0.11
-  173.71 s  obstacle idx 734-737: pass left offset +0.24 m, obstacle clearance 0.239 m, wall clearance 0.550 m, feasible=True, speed cap 0.78
-  174.46 s  map -> base_link is 0.51 s old, holding stop
-  175.50 s  map -> base_link is 0.58 s old, holding stop
-  175.72 s  static tracks 2 (nearest 1.13 m), dynamic 0, align q 0.12
-  176.51 s  map -> base_link is 0.52 s old, holding stop
-  177.76 s  map -> base_link is 0.61 s old, holding stop
-  177.90 s  static tracks 2 (nearest 0.60 m), dynamic 0, align q 0.05
-  179.01 s  map -> base_link is 0.66 s old, holding stop
-  179.39 s  obstacle passed, back to the global path
- ... 4 more

Raw samples: `race_raw.csv` (1657 rows).
