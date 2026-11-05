# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q2

- date: 2026-11-06T00:54:31
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 0.80 m/s, a_lat <= 1.20 m/s2
- obstacle avoidance: on
- run time 145.75 s, laps **1** of 3 requested
- ended because: **stalled: no movement for 60 s**

## self check

- ok: /scan 7.5 Hz, 720 beams, 240.0 deg span
- ok: /odom 763 messages
- ok: map -> base_link fresh (0.004 s), pose (0.00, -0.01, 0.01 rad)
- ok: map -> odom: 28 messages, single publisher
- ok: odom -> base_link: 763 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx 0.0443 yy 0.0317 aa 0.0257
- ok: wall clearance at the start pose 0.602 m
- ok: 0.426 m from the global path

## laps

| lap | time s | max abs lateral error m | mean abs lateral error m |
|---|---|---|---|
| 1 | 58.85 | 0.5391 | 0.0369 |

- whole run: max |lateral error| 5.0932 m, mean 0.4887 m

## localization error against ground truth

- 1187 samples from `/odom`
- position error mean **0.7366 m**, max **5.5817 m**
- heading error mean 0.5570 rad (31.91 deg), max 2.9350 rad (168.17 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 933 frames, applied 22% of them, mean quality 0.176
  - correction magnitude: mean |dx| 0.0648 m, |dy| 0.0468 m, |dyaw| 0.04038 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06979 rad (4.00 deg)
- tracks created: 52; ghost-driven avoidance events: 0
- longest standstill 1.23 s, stuck recovery attempts 1
  -  127.15 s  {'t': 127.15311884880066, 'event': 'reverse_start', 'held_s': 3.065007209777832, 'attempt': 1, 'rear_clear_m': 0.9050000000000002}
  -  127.39 s  {'t': 127.3894693851471, 'event': 'reverse_done', 'distance_m': 4.5137299528352015, 'attempt': 1}
- /scan 7.8 Hz, 1161 messages
- `/odom` 24657 messages
- /limo_status 0 messages
- `map -> odom`: 159 messages, 0 stamp regressions
- `odom -> base_link`: 23530 messages, 0 stamp regressions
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
-   15.17 s  static tracks 1 (nearest 2.75 m), dynamic 0, align q 0.10
-   15.34 s  obstacle idx 274-278: pass right offset -0.37 m, obstacle clearance 0.187 m (plan 0.179 m), wall clearance 0.050 m, feasible=True [rollout], speed cap 0.67
-   15.93 s  map -> base_link is 0.51 s old, holding stop
-   16.63 s  obstacle passed, back to the global path
-   16.83 s  obstacle idx 270-284: pass left offset +0.20 m, obstacle clearance 0.116 m (plan 0.122 m), wall clearance 0.304 m, feasible=False [rollout], speed cap 0.53
-   17.21 s  map -> base_link is 0.63 s old, holding stop
-   17.35 s  static tracks 3 (nearest 0.98 m), dynamic 1, align q 0.05
-   17.99 s  obstacle passed, back to the global path
-   18.22 s  map -> base_link is 0.52 s old, holding stop
-   18.53 s  dynamic track 6 (obstacle-sized): clearance 0.126 m at t+1.75 s -> stop
-   18.98 s  obstacle idx 268-281: pass right offset -0.24 m, obstacle clearance 0.009 m (plan 0.018 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.32
-   19.41 s  static tracks 2 (nearest 1.82 m), dynamic 1, align q 0.35
-   19.58 s  map -> base_link is 0.57 s old, holding stop
-   20.92 s  dynamic track 6 (obstacle-sized): clearance 0.089 m at t+1.50 s -> stop
-   20.92 s  map -> base_link is 0.73 s old, holding stop
-   21.56 s  static tracks 2 (nearest 2.80 m), dynamic 1, align q 0.25
-   22.09 s  map -> base_link is 0.51 s old, holding stop
-   22.59 s  obstacle passed, back to the global path
-   23.62 s  static tracks 3 (nearest 0.64 m), dynamic 0, align q 0.45
-   24.22 s  obstacle idx 279-284: pass left offset +0.20 m, obstacle clearance 0.182 m (plan 0.253 m), wall clearance 0.071 m, feasible=True [rollout], speed cap 0.66
-   24.88 s  obstacle passed, back to the global path
-   24.88 s  map -> base_link is 0.59 s old, holding stop
-   25.67 s  static tracks 3 (nearest 0.96 m), dynamic 0, align q 0.16
-   27.72 s  static tracks 3 (nearest 2.00 m), dynamic 0, align q 0.04
-   29.77 s  static tracks 3 (nearest 3.12 m), dynamic 0, align q 0.08
-   31.82 s  static tracks 3 (nearest 4.20 m), dynamic 0, align q 0.25
-   33.87 s  static tracks 3 (nearest 5.45 m), dynamic 0, align q 0.13
-   35.91 s  static tracks 3 (nearest 6.37 m), dynamic 0, align q 0.12
-   37.97 s  static tracks 3 (nearest 6.97 m), dynamic 0, align q 0.07
-   40.01 s  static tracks 3 (nearest 7.50 m), dynamic 0, align q 0.01
-   42.06 s  static tracks 1 (nearest 11.79 m), dynamic 0, align q 0.15
-   44.12 s  static tracks 1 (nearest 13.10 m), dynamic 0, align q 0.09
-   46.17 s  static tracks 1 (nearest 13.21 m), dynamic 0, align q 0.11
-   48.22 s  static tracks 1 (nearest 12.64 m), dynamic 0, align q 0.08
-   58.85 s  lap 1: 58.85 s, max |lateral error| 0.539 m
-   74.08 s  static tracks 1 (nearest 2.54 m), dynamic 0, align q 0.13
-   74.24 s  obstacle idx 273-276: pass left offset +0.60 m, obstacle clearance 0.233 m (plan 0.230 m), wall clearance 0.050 m, feasible=True [rollout], speed cap 0.77
-   74.92 s  map -> base_link is 0.54 s old, holding stop
-   75.89 s  dynamic track 14 (obstacle-sized): clearance 0.340 m at t+2.00 s -> slow
-   76.76 s  map -> base_link is 0.55 s old, holding stop
-   77.07 s  static tracks 1 (nearest 1.25 m), dynamic 0, align q 0.13
-   77.31 s  obstacle passed, back to the global path
-   77.46 s  dynamic track 14 (obstacle-sized): clearance 0.320 m at t+1.75 s -> slow
-   77.84 s  map -> base_link is 0.50 s old, holding stop
-   78.11 s  obstacle idx 273-276: pass left offset +0.52 m, obstacle clearance 0.003 m (plan 0.252 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.31
-   78.59 s  dynamic track 14 (obstacle-sized): clearance 0.072 m at t+2.00 s -> stop
-   79.28 s  static tracks 4 (nearest 0.71 m), dynamic 0, align q 0.16
-   79.43 s  map -> base_link is 0.66 s old, holding stop
-   80.64 s  dynamic track 14 (obstacle-sized): clearance 0.339 m at t+0.00 s -> slow
-   81.00 s  map -> base_link is 0.66 s old, holding stop
-   81.25 s  obstacle passed, back to the global path
-   81.29 s  static tracks 3 (nearest 1.28 m), dynamic 1, align q 0.06
-   81.54 s  dynamic track 14 (obstacle-sized): clearance 0.319 m at t+0.00 s -> slow
-   82.45 s  obstacle idx 272-278: pass right offset -0.28 m, obstacle clearance 0.004 m (plan 0.221 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.31
-   83.09 s  dynamic track 14 (obstacle-sized): clearance -0.079 m at t+2.00 s -> stop
-   83.32 s  map -> base_link is 0.65 s old, holding stop
-   83.42 s  static tracks 3 (nearest 1.14 m), dynamic 1, align q 0.43
-   84.13 s  dynamic track 14 (obstacle-sized): clearance 0.232 m at t+0.50 s -> follow
-   84.38 s  map -> base_link is 0.50 s old, holding stop
-   85.19 s  dynamic track 14 (obstacle-sized): clearance 0.220 m at t+0.00 s -> slow
-   85.39 s  map -> base_link is 0.52 s old, holding stop
-   85.60 s  static tracks 4 (nearest 0.53 m), dynamic 1, align q 0.16
-   86.77 s  dynamic track 14 (rival-sized): clearance -0.144 m at t+0.00 s -> stop
-   86.77 s  map -> base_link is 0.52 s old, holding stop
-   87.81 s  static tracks 5 (nearest 0.72 m), dynamic 1, align q 0.08
-   88.04 s  map -> base_link is 0.58 s old, holding stop
-   89.30 s  map -> base_link is 0.64 s old, holding stop
-   89.69 s  obstacle passed, back to the global path
-   89.83 s  static tracks 7 (nearest 0.47 m), dynamic 2, align q 0.03
-   91.88 s  static tracks 7 (nearest 0.38 m), dynamic 1, align q 0.03
-   93.92 s  static tracks 8 (nearest 0.49 m), dynamic 0, align q 0.10
-   94.87 s  STUCK: no progress for 3.1 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-   95.98 s  static tracks 8 (nearest 0.31 m), dynamic 0, align q 0.09
-   98.02 s  static tracks 7 (nearest 0.44 m), dynamic 1, align q 0.11
-  100.07 s  static tracks 7 (nearest 0.64 m), dynamic 0, align q 0.23
-  100.59 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-  102.12 s  static tracks 6 (nearest 0.74 m), dynamic 1, align q 0.13
-  103.51 s  obstacle idx 318-321: pass right offset -0.28 m, obstacle clearance 0.866 m (plan 0.257 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-  103.51 s  dynamic track 32 (obstacle-sized): clearance 0.244 m at t+2.00 s -> slow
-  104.20 s  static tracks 4 (nearest 0.49 m), dynamic 4, align q 0.08
-  104.48 s  map -> base_link is 0.53 s old, holding stop
-  104.96 s  dynamic track 32 (obstacle-sized): clearance 0.178 m at t+1.50 s -> stop
-  105.76 s  obstacle passed, back to the global path
-  105.77 s  map -> base_link is 0.52 s old, holding stop
-  105.88 s  STUCK: no progress for 3.1 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-  106.01 s  dynamic track 32 (obstacle-sized): clearance 0.328 m at t+0.25 s -> follow
-  106.22 s  static tracks 5 (nearest 0.51 m), dynamic 3, align q 0.04
-  107.29 s  dynamic track 32 (obstacle-sized): clearance 0.287 m at t+1.75 s -> slow
-  108.27 s  static tracks 5 (nearest 0.49 m), dynamic 3, align q 0.02
-  110.32 s  static tracks 7 (nearest 0.32 m), dynamic 0, align q 0.03
-  110.88 s  STUCK: no progress for 3.1 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-  112.38 s  static tracks 7 (nearest 0.60 m), dynamic 0, align q 0.02
-  114.42 s  static tracks 7 (nearest 0.54 m), dynamic 0, align q 0.01
-  115.88 s  STUCK: no progress for 3.1 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-  116.47 s  static tracks 6 (nearest 0.30 m), dynamic 1, align q 0.17
-  117.06 s  obstacle idx 303-310: pass right offset -0.12 m, obstacle clearance 0.564 m (plan 0.246 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-  117.39 s  dynamic track 42 (obstacle-sized): clearance 0.214 m at t+0.25 s -> slow
-  118.05 s  map -> base_link is 0.56 s old, holding stop
-  118.38 s  dynamic track 42 (obstacle-sized): clearance 0.171 m at t+0.00 s -> follow
-  118.70 s  static tracks 8 (nearest 0.26 m), dynamic 0, align q 0.06
-  119.13 s  map -> base_link is 0.61 s old, holding stop
-  120.43 s  map -> base_link is 0.66 s old, holding stop
-  120.80 s  static tracks 9 (nearest 0.45 m), dynamic 0, align q 0.44
-  121.70 s  map -> base_link is 0.55 s old, holding stop
-  122.74 s  map -> base_link is 0.67 s old, holding stop
-  122.87 s  static tracks 8 (nearest 0.41 m), dynamic 0, align q 0.66
-  123.53 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-  124.00 s  map -> base_link is 0.68 s old, holding stop
-  125.10 s  static tracks 8 (nearest 0.33 m), dynamic 0, align q 0.60
-  125.30 s  map -> base_link is 0.57 s old, holding stop
-  126.57 s  map -> base_link is 0.59 s old, holding stop
-  127.15 s  STUCK: no progress for 3.1 s, reversing 0.40 m steering right (attempt 1/3, 0.91 m clear behind)
-  127.18 s  static tracks 8 (nearest 0.29 m), dynamic 0, align q 0.61
-  127.39 s  reverse finished after 4.51 m, re-planning and restarting
-  127.81 s  map -> base_link is 0.61 s old, holding stop
-  129.16 s  map -> base_link is 0.63 s old, holding stop
-  129.28 s  static tracks 7 (nearest 0.77 m), dynamic 0, align q 0.53
-  130.43 s  map -> base_link is 0.55 s old, holding stop
-  131.01 s  STUCK: no progress for 3.1 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
- ... 21 more

Raw samples: `race_raw.csv` (1187 rows).
