# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q2

- date: 2026-11-05T22:08:28
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 0.80 m/s, a_lat <= 1.20 m/s2
- obstacle avoidance: on
- run time 200.15 s, laps **3** of 3 requested
- ended because: **completed 3 laps**

## self check

- ok: /scan 7.7 Hz, 720 beams, 240.0 deg span
- ok: /odom 764 messages
- ok: map -> base_link fresh (0.004 s), pose (-0.00, -0.01, 0.00 rad)
- ok: map -> odom: 29 messages, single publisher
- ok: odom -> base_link: 764 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx -0.0000 yy -0.0000 aa 0.0000
- ok: wall clearance at the start pose 0.602 m
- ok: 0.423 m from the global path

## laps

| lap | time s | max abs lateral error m | mean abs lateral error m |
|---|---|---|---|
| 1 | 73.13 | 0.8813 | 0.0730 |
| 2 | 63.93 | 0.6921 | 0.0580 |
| 3 | 62.93 | 0.6681 | 0.0543 |

- whole run: max |lateral error| 0.8813 m, mean 0.0619 m

## localization error against ground truth

- 1699 samples from `/odom`
- position error mean **0.0760 m**, max **1.1014 m**
- heading error mean 0.0402 rad (2.30 deg), max 1.0464 rad (59.95 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 1329 frames, applied 21% of them, mean quality 0.170
  - correction magnitude: mean |dx| 0.0533 m, |dy| 0.0271 m, |dyaw| 0.02792 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06967 rad (3.99 deg)
- tracks created: 47; ghost-driven avoidance events: 0
- longest standstill 0.58 s, stuck recovery attempts 1
  -   54.05 s  {'t': 54.045697927474976, 'event': 'reverse_start', 'held_s': 3.409930944442749, 'attempt': 1, 'rear_clear_m': 0.9050000000000002}
  -   56.34 s  {'t': 56.337332248687744, 'event': 'reverse_done', 'distance_m': 0.4120325917754005, 'attempt': 1}
- /scan 7.8 Hz, 1584 messages
- `/odom` 37757 messages
- /limo_status 0 messages
- `map -> odom`: 224 messages, 0 stamp regressions
- `odom -> base_link`: 35857 messages, 0 stamp regressions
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
-   18.06 s  static tracks 1 (nearest 2.78 m), dynamic 0, align q 0.18
-   20.12 s  static tracks 1 (nearest 1.23 m), dynamic 0, align q 0.21
-   22.16 s  static tracks 1 (nearest 1.07 m), dynamic 0, align q 0.08
-   24.21 s  static tracks 1 (nearest 2.09 m), dynamic 0, align q 0.15
-   26.25 s  static tracks 1 (nearest 2.81 m), dynamic 0, align q 0.18
-   28.31 s  static tracks 1 (nearest 3.83 m), dynamic 0, align q 0.16
-   30.36 s  static tracks 1 (nearest 5.13 m), dynamic 0, align q 0.09
-   32.41 s  static tracks 1 (nearest 6.35 m), dynamic 0, align q 0.06
-   34.46 s  static tracks 1 (nearest 7.65 m), dynamic 0, align q 0.06
-   36.51 s  static tracks 1 (nearest 8.92 m), dynamic 0, align q 0.03
-   38.55 s  static tracks 1 (nearest 9.70 m), dynamic 0, align q 0.29
-   38.98 s  obstacle idx 626-638: pass right offset -0.60 m, obstacle clearance 0.244 m (plan 0.241 m), wall clearance 0.269 m, feasible=True [rollout], speed cap 0.79
-   39.79 s  map -> base_link is 0.58 s old, holding stop
-   40.58 s  static tracks 2 (nearest 2.09 m), dynamic 0, align q 0.38
-   41.16 s  map -> base_link is 0.62 s old, holding stop
-   42.59 s  map -> base_link is 0.62 s old, holding stop
-   42.79 s  static tracks 4 (nearest 0.81 m), dynamic 0, align q 0.19
-   44.02 s  map -> base_link is 0.61 s old, holding stop
-   44.84 s  static tracks 4 (nearest 0.56 m), dynamic 0, align q 0.44
-   45.28 s  map -> base_link is 0.70 s old, holding stop
-   46.61 s  map -> base_link is 0.52 s old, holding stop
-   47.18 s  static tracks 3 (nearest 0.12 m), dynamic 0, align q 0.04
-   47.87 s  map -> base_link is 0.64 s old, holding stop
-   49.31 s  map -> base_link is 0.53 s old, holding stop
-   49.45 s  static tracks 3 (nearest 0.38 m), dynamic 0, align q 0.17
-   50.58 s  map -> base_link is 0.75 s old, holding stop
-   51.57 s  static tracks 4 (nearest 0.38 m), dynamic 0, align q 0.27
-   52.10 s  map -> base_link is 0.74 s old, holding stop
-   53.35 s  map -> base_link is 0.51 s old, holding stop
-   53.81 s  static tracks 4 (nearest 0.38 m), dynamic 0, align q 0.35
-   54.05 s  STUCK: no progress for 3.4 s, reversing 0.40 m steering right (attempt 1/3, 0.91 m clear behind)
-   54.84 s  map -> base_link is 0.73 s old, holding stop
-   55.56 s  dynamic track 6 (obstacle-sized): clearance 0.299 m at t+0.25 s -> slow
-   55.85 s  static tracks 3 (nearest 0.57 m), dynamic 1, align q 0.41
-   56.32 s  map -> base_link is 0.69 s old, holding stop
-   56.34 s  reverse finished after 0.41 m, re-planning and restarting
-   56.72 s  dynamic track 6 (obstacle-sized): clearance 0.296 m at t+2.00 s -> follow
-   57.71 s  map -> base_link is 0.68 s old, holding stop
-   57.90 s  static tracks 4 (nearest 0.41 m), dynamic 0, align q 0.15
-   58.56 s  dynamic track 6 (obstacle-sized): clearance 0.247 m at t+0.25 s -> follow
-   58.85 s  map -> base_link is 0.50 s old, holding stop
-   59.59 s  dynamic track 6 (obstacle-sized): clearance 0.327 m at t+0.00 s -> follow
-   60.12 s  map -> base_link is 0.52 s old, holding stop
-   60.21 s  static tracks 3 (nearest 1.30 m), dynamic 1, align q 0.45
-   61.21 s  map -> base_link is 0.60 s old, holding stop
-   61.56 s  dynamic track 6 (obstacle-sized): clearance 0.297 m at t+0.00 s -> slow
-   62.37 s  map -> base_link is 0.55 s old, holding stop
-   62.50 s  static tracks 3 (nearest 2.12 m), dynamic 1, align q 0.06
-   62.71 s  dynamic track 6 (obstacle-sized): clearance 0.282 m at t+1.00 s -> follow
-   63.22 s  obstacle passed, back to the global path
-   64.55 s  static tracks 3 (nearest 2.77 m), dynamic 0, align q 0.19
-   66.60 s  static tracks 2 (nearest 3.97 m), dynamic 0, align q 0.09
-   68.65 s  static tracks 2 (nearest 5.31 m), dynamic 0, align q 0.00
-   70.70 s  static tracks 2 (nearest 6.77 m), dynamic 0, align q 0.09
-   72.74 s  static tracks 2 (nearest 8.12 m), dynamic 0, align q 0.35
-   73.13 s  lap 1: 73.13 s, max |lateral error| 0.881 m
-   74.79 s  static tracks 2 (nearest 9.87 m), dynamic 0, align q 0.23
-   76.84 s  static tracks 1 (nearest 11.35 m), dynamic 0, align q 0.02
-   78.90 s  static tracks 1 (nearest 12.88 m), dynamic 0, align q 0.07
-   91.06 s  static tracks 1 (nearest 2.75 m), dynamic 0, align q 0.06
-   93.11 s  static tracks 1 (nearest 1.15 m), dynamic 0, align q 0.17
-   95.15 s  static tracks 1 (nearest 1.04 m), dynamic 0, align q 0.21
-   97.20 s  static tracks 1 (nearest 1.98 m), dynamic 0, align q 0.16
-   99.25 s  static tracks 1 (nearest 2.48 m), dynamic 0, align q 0.10
-  101.30 s  static tracks 1 (nearest 3.44 m), dynamic 0, align q 0.17
-  103.35 s  static tracks 1 (nearest 4.57 m), dynamic 0, align q 0.11
-  105.40 s  static tracks 1 (nearest 5.74 m), dynamic 0, align q 0.16
-  107.45 s  static tracks 1 (nearest 6.74 m), dynamic 0, align q 0.09
-  109.50 s  static tracks 1 (nearest 7.96 m), dynamic 0, align q 0.17
-  111.55 s  static tracks 1 (nearest 8.51 m), dynamic 0, align q 0.06
-  111.84 s  obstacle idx 627-639: pass right offset -0.56 m, obstacle clearance 0.261 m (plan 0.256 m), wall clearance 0.269 m, feasible=True [rollout], speed cap 0.80
-  112.67 s  map -> base_link is 0.64 s old, holding stop
-  113.68 s  static tracks 2 (nearest 1.90 m), dynamic 0, align q 0.42
-  114.07 s  map -> base_link is 0.76 s old, holding stop
-  115.16 s  dynamic track 15 (unknown): clearance 0.120 m at t+1.25 s -> stop
-  115.43 s  map -> base_link is 0.78 s old, holding stop
-  115.81 s  static tracks 1 (nearest 7.51 m), dynamic 2, align q 0.23
-  116.37 s  dynamic track 19 (obstacle-sized): clearance 0.086 m at t+2.00 s -> stop
-  116.93 s  map -> base_link is 0.62 s old, holding stop
-  117.55 s  dynamic track 19 (obstacle-sized): clearance 0.200 m at t+2.00 s -> slow
-  117.83 s  static tracks 1 (nearest 6.96 m), dynamic 1, align q 0.37
-  118.29 s  map -> base_link is 0.64 s old, holding stop
-  118.76 s  dynamic track 19 (obstacle-sized): clearance 0.108 m at t+2.00 s -> follow
-  119.31 s  map -> base_link is 0.53 s old, holding stop
-  119.78 s  dynamic track 19 (obstacle-sized): clearance 0.212 m at t+2.00 s -> slow
-  120.63 s  map -> base_link is 0.64 s old, holding stop
-  121.00 s  dynamic track 19 (obstacle-sized): clearance 0.199 m at t+2.00 s -> follow
-  121.87 s  map -> base_link is 0.60 s old, holding stop
-  121.91 s  static tracks 1 (nearest 0.64 m), dynamic 0, align q 0.39
-  122.80 s  dynamic track 19 (obstacle-sized): clearance 0.146 m at t+2.00 s -> follow
-  123.33 s  map -> base_link is 0.54 s old, holding stop
-  123.85 s  dynamic track 19 (obstacle-sized): clearance 0.295 m at t+0.00 s -> slow
-  125.03 s  dynamic track 19 (obstacle-sized): clearance 0.300 m at t+0.00 s -> follow
-  125.04 s  map -> base_link is 0.66 s old, holding stop
-  126.12 s  dynamic track 19 (obstacle-sized): clearance 0.285 m at t+0.00 s -> follow
-  126.12 s  map -> base_link is 0.50 s old, holding stop
-  126.48 s  obstacle passed, back to the global path
-  126.92 s  dynamic track 19 (obstacle-sized): clearance 0.320 m at t+0.00 s -> slow
-  127.17 s  static tracks 1 (nearest 0.84 m), dynamic 0, align q 0.24
-  137.06 s  lap 2: 63.93 s, max |lateral error| 0.692 m
-  155.09 s  static tracks 1 (nearest 2.73 m), dynamic 0, align q 0.12
-  157.14 s  static tracks 1 (nearest 1.13 m), dynamic 0, align q 0.18
-  159.19 s  static tracks 1 (nearest 1.09 m), dynamic 0, align q 0.13
-  161.23 s  static tracks 1 (nearest 2.13 m), dynamic 0, align q 0.26
-  163.29 s  static tracks 1 (nearest 2.73 m), dynamic 0, align q 0.17
-  165.33 s  static tracks 1 (nearest 3.75 m), dynamic 0, align q 0.13
-  167.38 s  static tracks 1 (nearest 4.96 m), dynamic 0, align q 0.07
-  169.44 s  static tracks 1 (nearest 6.16 m), dynamic 0, align q 0.02
-  171.48 s  static tracks 1 (nearest 7.36 m), dynamic 0, align q 0.10
-  173.53 s  static tracks 1 (nearest 8.62 m), dynamic 0, align q 0.11
-  175.58 s  static tracks 1 (nearest 9.32 m), dynamic 0, align q 0.25
-  175.87 s  obstacle idx 628-639: pass right offset -0.52 m, obstacle clearance 0.224 m (plan 0.220 m), wall clearance 0.269 m, feasible=True [rollout], speed cap 0.75
-  177.63 s  map -> base_link is 0.94 s old, holding stop
-  177.76 s  static tracks 3 (nearest 1.16 m), dynamic 0, align q 0.13
-  178.66 s  map -> base_link is 0.60 s old, holding stop
-  178.87 s  obstacle passed, back to the global path
-  179.22 s  obstacle idx 622-638: pass right offset -0.64 m, obstacle clearance 0.440 m (plan 0.235 m), wall clearance 0.141 m, feasible=True [rollout], speed cap 0.80
-  179.98 s  dynamic track 39 (obstacle-sized): clearance -0.132 m at t+1.25 s -> stop
-  179.98 s  map -> base_link is 0.52 s old, holding stop
- ... 27 more

Raw samples: `race_raw.csv` (1699 rows).
