# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q2

- date: 2026-11-06T00:49:39
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 0.80 m/s, a_lat <= 1.20 m/s2
- obstacle avoidance: on
- run time 417.89 s, laps **1** of 3 requested
- ended because: **stalled: no movement for 60 s**

## self check

- ok: /scan 7.6 Hz, 720 beams, 240.0 deg span
- ok: /odom 764 messages
- ok: map -> base_link fresh (0.004 s), pose (-0.00, -0.01, 0.00 rad)
- ok: map -> odom: 31 messages, single publisher
- ok: odom -> base_link: 764 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx -0.0000 yy -0.0000 aa 0.0000
- ok: wall clearance at the start pose 0.602 m
- ok: 0.422 m from the global path

## laps

| lap | time s | max abs lateral error m | mean abs lateral error m |
|---|---|---|---|
| 1 | 64.15 | 0.6945 | 0.0581 |

- whole run: max |lateral error| 2.2039 m, mean 0.9947 m

## localization error against ground truth

- 3524 samples from `/odom`
- position error mean **3.3618 m**, max **5.0387 m**
- heading error mean 1.1496 rad (65.87 deg), max 3.1213 rad (178.84 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 2790 frames, applied 65% of them, mean quality 0.390
  - correction magnitude: mean |dx| 0.1050 m, |dy| 0.1022 m, |dyaw| 0.06174 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06975 rad (4.00 deg)
- tracks created: 202; ghost-driven avoidance events: 0
- longest standstill 1.42 s, stuck recovery attempts 3
  -  112.23 s  {'t': 112.23026156425476, 'event': 'reverse_start', 'held_s': 3.1591761112213135, 'attempt': 1, 'rear_clear_m': 0.9050000000000002}
  -  113.15 s  {'t': 113.14513111114502, 'event': 'reverse_done', 'distance_m': 0.6216443408507881, 'attempt': 1}
  -  127.29 s  {'t': 127.28683257102966, 'event': 'reverse_start', 'held_s': 3.003884792327881, 'attempt': 2, 'rear_clear_m': 0.9050000000000002}
  -  130.38 s  {'t': 130.38206791877747, 'event': 'reverse_done', 'distance_m': 0.0016004503153926708, 'attempt': 2}
  -  141.79 s  {'t': 141.78871154785156, 'event': 'reverse_start', 'held_s': 3.100965976715088, 'attempt': 3, 'rear_clear_m': 0.9050000000000002}
  -  144.22 s  {'t': 144.22417974472046, 'event': 'reverse_done', 'distance_m': 0.5282903674818054, 'attempt': 3}
- /scan 7.8 Hz, 3287 messages
- `/odom` 74130 messages
- /limo_status 0 messages
- `map -> odom`: 944 messages, 0 stamp regressions
- `odom -> base_link`: 71985 messages, 0 stamp regressions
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
-   15.19 s  static tracks 1 (nearest 2.75 m), dynamic 0, align q 0.06
-   15.33 s  obstacle idx 272-279: pass right offset -0.20 m, obstacle clearance 0.258 m (plan 0.248 m), wall clearance 0.206 m, feasible=True [rollout], speed cap 0.80
-   16.25 s  map -> base_link is 0.69 s old, holding stop
-   17.31 s  map -> base_link is 0.51 s old, holding stop
-   17.49 s  static tracks 3 (nearest 1.13 m), dynamic 1, align q 0.27
-   17.98 s  dynamic track 4 (obstacle-sized): clearance 0.194 m at t+1.75 s -> slow
-   18.72 s  map -> base_link is 0.56 s old, holding stop
-   19.23 s  dynamic track 1 (obstacle-sized): clearance 0.267 m at t+1.75 s -> slow
-   19.49 s  static tracks 2 (nearest 2.20 m), dynamic 1, align q 0.36
-   19.88 s  map -> base_link is 0.58 s old, holding stop
-   20.73 s  dynamic track 13 (obstacle-sized): clearance 0.324 m at t+0.25 s -> slow
-   20.89 s  map -> base_link is 0.52 s old, holding stop
-   21.48 s  obstacle passed, back to the global path
-   21.52 s  static tracks 2 (nearest 2.89 m), dynamic 1, align q 0.30
-   22.13 s  obstacle idx 265-294: pass right offset -0.08 m, obstacle clearance 0.163 m (plan 0.032 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.63
-   22.13 s  map -> base_link is 0.63 s old, holding stop
-   22.47 s  obstacle passed, back to the global path
-   22.47 s  dynamic track 13 (obstacle-sized): clearance 0.252 m at t+2.00 s -> follow
-   23.33 s  obstacle idx 273-288: pass left offset +0.16 m, obstacle clearance 0.004 m (plan 0.010 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.31
-   23.72 s  dynamic track 13 (obstacle-sized): clearance -0.138 m at t+2.00 s -> stop
-   23.72 s  map -> base_link is 0.82 s old, holding stop
-   23.90 s  static tracks 3 (nearest 1.13 m), dynamic 1, align q 0.56
-   24.61 s  dynamic track 13 (obstacle-sized): clearance 0.104 m at t+0.00 s -> stop
-   24.88 s  map -> base_link is 0.60 s old, holding stop
-   25.72 s  dynamic track 13 (obstacle-sized): clearance 0.113 m at t+2.00 s -> follow
-   26.22 s  map -> base_link is 0.53 s old, holding stop
-   26.46 s  static tracks 5 (nearest 0.85 m), dynamic 1, align q 0.10
-   27.19 s  dynamic track 26 (rival-sized): clearance -0.121 m at t+0.00 s -> stop
-   27.43 s  map -> base_link is 0.52 s old, holding stop
-   28.27 s  dynamic track 29 (obstacle-sized): clearance 0.345 m at t+2.00 s -> slow
-   28.60 s  static tracks 4 (nearest 0.48 m), dynamic 2, align q 0.19
-   28.88 s  map -> base_link is 0.52 s old, holding stop
-   29.95 s  map -> base_link is 0.56 s old, holding stop
-   30.81 s  static tracks 4 (nearest 0.19 m), dynamic 0, align q 0.39
-   30.97 s  obstacle passed, back to the global path
-   31.17 s  map -> base_link is 0.61 s old, holding stop
-   32.86 s  static tracks 4 (nearest 1.53 m), dynamic 0, align q 0.21
-   34.91 s  static tracks 4 (nearest 3.06 m), dynamic 0, align q 0.09
-   36.96 s  static tracks 4 (nearest 4.03 m), dynamic 0, align q 0.27
-   39.01 s  static tracks 4 (nearest 5.00 m), dynamic 0, align q 0.12
-   41.07 s  static tracks 4 (nearest 6.29 m), dynamic 0, align q 0.10
-   43.11 s  static tracks 2 (nearest 7.81 m), dynamic 0, align q 0.13
-   45.16 s  static tracks 2 (nearest 9.37 m), dynamic 0, align q 0.15
-   47.21 s  static tracks 2 (nearest 10.93 m), dynamic 0, align q 0.08
-   49.26 s  static tracks 2 (nearest 11.69 m), dynamic 0, align q 0.28
-   51.32 s  static tracks 2 (nearest 10.72 m), dynamic 0, align q 0.06
-   64.15 s  lap 1: 64.15 s, max |lateral error| 0.695 m
-   78.97 s  static tracks 1 (nearest 2.82 m), dynamic 0, align q 0.19
-   79.13 s  obstacle idx 271-278: pass right offset -0.36 m, obstacle clearance 0.253 m (plan 0.244 m), wall clearance 0.050 m, feasible=True [rollout], speed cap 0.80
-   79.90 s  map -> base_link is 0.54 s old, holding stop
-   81.02 s  static tracks 2 (nearest 1.05 m), dynamic 0, align q 0.15
-   82.00 s  map -> base_link is 0.60 s old, holding stop
-   83.35 s  dynamic track 45 (obstacle-sized): clearance -0.183 m at t+2.00 s -> stop
-   83.35 s  map -> base_link is 0.54 s old, holding stop
-   83.45 s  static tracks 2 (nearest 0.32 m), dynamic 1, align q 0.22
-   84.58 s  dynamic track 45 (obstacle-sized): clearance 0.350 m at t+0.00 s -> slow
-   84.58 s  map -> base_link is 0.54 s old, holding stop
-   85.65 s  static tracks 2 (nearest 1.03 m), dynamic 1, align q 0.15
-   85.85 s  map -> base_link is 0.56 s old, holding stop
-   86.23 s  obstacle passed, back to the global path
-   86.23 s  dynamic track 45 (obstacle-sized): clearance 0.176 m at t+0.00 s -> stop
-   86.90 s  obstacle idx 280-308: pass left offset +0.20 m, obstacle clearance 0.240 m (plan 0.244 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.78
-   87.25 s  dynamic track 45 (obstacle-sized): clearance 0.094 m at t+2.00 s -> stop
-   87.66 s  map -> base_link is 0.54 s old, holding stop
-   87.81 s  static tracks 2 (nearest 2.21 m), dynamic 1, align q 0.57
-   88.40 s  dynamic track 45 (obstacle-sized): clearance 0.099 m at t+2.00 s -> stop
-   88.84 s  map -> base_link is 0.61 s old, holding stop
-   89.90 s  dynamic track 45 (obstacle-sized): clearance 0.178 m at t+0.00 s -> stop
-   89.93 s  static tracks 4 (nearest 0.67 m), dynamic 0, align q 0.39
-   90.28 s  map -> base_link is 0.76 s old, holding stop
-   91.18 s  obstacle passed, back to the global path
-   92.02 s  static tracks 6 (nearest 0.32 m), dynamic 1, align q 0.61
-   92.39 s  obstacle idx 319-324: pass right offset -0.44 m, obstacle clearance 0.188 m (plan 0.250 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.68
-   93.51 s  map -> base_link is 0.73 s old, holding stop
-   94.25 s  static tracks 9 (nearest 0.30 m), dynamic 0, align q 0.62
-   94.78 s  STUCK: no progress for 3.0 s but only 0.01 m behind the car, under the 0.35 m needed to reverse
-   95.06 s  map -> base_link is 0.80 s old, holding stop
-   96.36 s  dynamic track 61 (obstacle-sized): clearance 0.279 m at t+0.00 s -> slow
-   96.39 s  static tracks 8 (nearest 0.28 m), dynamic 1, align q 0.75
-   96.67 s  map -> base_link is 0.86 s old, holding stop
-   97.54 s  dynamic track 61 (obstacle-sized): clearance 0.202 m at t+0.00 s -> slow
-   98.16 s  map -> base_link is 0.82 s old, holding stop
-   98.64 s  dynamic track 61 (obstacle-sized): clearance 0.236 m at t+1.00 s -> slow
-   98.67 s  static tracks 8 (nearest 0.27 m), dynamic 1, align q 0.73
-   99.28 s  map -> base_link is 0.59 s old, holding stop
-  100.10 s  dynamic track 61 (obstacle-sized): clearance 0.196 m at t+0.00 s -> slow
-  100.10 s  STUCK: no progress for 3.2 s but only 0.01 m behind the car, under the 0.35 m needed to reverse
-  100.78 s  map -> base_link is 0.76 s old, holding stop
-  100.99 s  static tracks 9 (nearest 0.28 m), dynamic 0, align q 0.75
-  102.11 s  map -> base_link is 0.50 s old, holding stop
-  103.26 s  dynamic track 61 (obstacle-sized): clearance 0.207 m at t+0.25 s -> follow
-  103.29 s  static tracks 8 (nearest 0.29 m), dynamic 1, align q 0.46
-  103.75 s  map -> base_link is 0.62 s old, holding stop
-  105.04 s  dynamic track 62 (obstacle-sized): clearance 0.293 m at t+2.00 s -> slow
-  105.05 s  map -> base_link is 0.71 s old, holding stop
-  105.55 s  static tracks 8 (nearest 0.17 m), dynamic 1, align q 0.47
-  106.18 s  dynamic track 62 (obstacle-sized): clearance -0.021 m at t+0.75 s -> stop
-  106.49 s  map -> base_link is 0.68 s old, holding stop
-  106.58 s  STUCK: no progress for 3.3 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-  107.49 s  map -> base_link is 0.57 s old, holding stop
-  107.66 s  static tracks 7 (nearest 0.17 m), dynamic 0, align q 0.48
-  108.99 s  obstacle passed, back to the global path
-  108.99 s  dynamic track 61 (obstacle-sized): clearance 0.153 m at t+2.00 s -> follow
-  108.99 s  map -> base_link is 0.64 s old, holding stop
-  109.77 s  static tracks 6 (nearest 0.21 m), dynamic 0, align q 0.58
-  110.12 s  map -> base_link is 0.54 s old, holding stop
-  111.30 s  map -> base_link is 0.58 s old, holding stop
-  111.66 s  obstacle idx 316-320: pass right offset -0.04 m, obstacle clearance 0.514 m (plan 0.242 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-  111.88 s  static tracks 7 (nearest 0.21 m), dynamic 0, align q 0.57
-  112.23 s  STUCK: no progress for 3.2 s, reversing 0.40 m steering right (attempt 1/3, 0.91 m clear behind)
-  112.62 s  map -> base_link is 0.60 s old, holding stop
-  113.15 s  reverse finished after 0.62 m, re-planning and restarting
-  113.40 s  obstacle passed, back to the global path
-  113.77 s  obstacle idx 321-334: pass right offset -0.56 m, obstacle clearance 0.007 m (plan 0.245 m), wall clearance 0.050 m, feasible=False [rollout], speed cap 0.31
-  114.01 s  map -> base_link is 0.62 s old, holding stop
-  114.19 s  static tracks 8 (nearest 0.24 m), dynamic 1, align q 0.57
-  115.34 s  map -> base_link is 0.62 s old, holding stop
-  116.38 s  STUCK: no progress for 3.0 s but only 0.06 m behind the car, under the 0.35 m needed to reverse
-  116.41 s  static tracks 5 (nearest 0.23 m), dynamic 0, align q 0.58
- ... 294 more

Raw samples: `race_raw.csv` (3524 rows).
