# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q2

- date: 2026-11-06T00:39:30
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 0.80 m/s, a_lat <= 1.20 m/s2
- obstacle avoidance: on
- run time 94.29 s, laps **0** of 3 requested
- ended because: **stalled: no movement for 60 s**

## self check

- ok: /scan 7.6 Hz, 720 beams, 240.0 deg span
- ok: /odom 864 messages
- ok: map -> base_link fresh (0.004 s), pose (0.00, 0.00, 0.01 rad)
- ok: map -> odom: 27 messages, single publisher
- ok: odom -> base_link: 863 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx 0.0475 yy 0.0352 aa 0.0255
- ok: wall clearance at the start pose 0.602 m
- ok: 0.438 m from the global path

## laps

- no lap completed

- whole run: max |lateral error| 1.6540 m, mean 0.8811 m

## localization error against ground truth

- 785 samples from `/odom`
- position error mean **1.6502 m**, max **2.7758 m**
- heading error mean 0.1357 rad (7.78 deg), max 2.1331 rad (122.22 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 616 frames, applied 89% of them, mean quality 0.435
  - correction magnitude: mean |dx| 0.0764 m, |dy| 0.1293 m, |dyaw| 0.03401 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06980 rad (4.00 deg)
- tracks created: 46; ghost-driven avoidance events: 0
- longest standstill 1.81 s, stuck recovery attempts 2
  -   18.72 s  {'t': 18.716118097305298, 'event': 'reverse_start', 'held_s': 3.080266237258911, 'attempt': 1, 'rear_clear_m': 0.9050000000000002}
  -   20.61 s  {'t': 20.613048791885376, 'event': 'reverse_done', 'distance_m': 0.44542726986118164, 'attempt': 1}
  -   28.22 s  {'t': 28.218294382095337, 'event': 'reverse_start', 'held_s': 3.0072579383850098, 'attempt': 2, 'rear_clear_m': 0.9050000000000002}
  -   31.49 s  {'t': 31.492849826812744, 'event': 'reverse_done', 'distance_m': 2.741450634363219, 'attempt': 2}
- /scan 7.8 Hz, 759 messages
- `/odom` 18557 messages
- /limo_status 0 messages
- `map -> odom`: 93 messages, 0 stamp regressions
- `odom -> base_link`: 17755 messages, 0 stamp regressions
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
-    3.25 s  static tracks 1 (nearest 2.74 m), dynamic 0, align q 0.12
-    3.45 s  obstacle idx 96-98: pass right offset -0.73 m, obstacle clearance 0.200 m (plan 0.207 m), wall clearance 0.050 m, feasible=True [rollout], speed cap 0.70
-    4.21 s  map -> base_link is 0.52 s old, holding stop
-    5.43 s  map -> base_link is 0.66 s old, holding stop
-    5.55 s  static tracks 1 (nearest 1.49 m), dynamic 1, align q 0.50
-    6.45 s  dynamic track 4 (rival-sized): clearance 0.281 m at t+2.00 s -> slow
-    6.98 s  map -> base_link is 0.71 s old, holding stop
-    7.55 s  dynamic track 4 (rival-sized): clearance 0.310 m at t+0.00 s -> follow
-    8.32 s  map -> base_link is 0.60 s old, holding stop
-    8.75 s  dynamic track 4 (rival-sized): clearance 0.164 m at t+0.25 s -> follow
-    9.34 s  static tracks 1 (nearest 0.49 m), dynamic 0, align q 0.40
-    9.77 s  map -> base_link is 0.74 s old, holding stop
-   10.57 s  dynamic track 4 (rival-sized): clearance 0.185 m at t+0.00 s -> follow
-   11.33 s  map -> base_link is 0.76 s old, holding stop
-   11.65 s  dynamic track 4 (rival-sized): clearance 0.247 m at t+0.00 s -> slow
-   12.38 s  map -> base_link is 0.55 s old, holding stop
-   12.59 s  dynamic track 4 (obstacle-sized): clearance 0.251 m at t+0.00 s -> slow
-   12.66 s  obstacle passed, back to the global path
-   12.73 s  static tracks 2 (nearest 0.56 m), dynamic 1, align q 0.07
-   13.66 s  dynamic track 4 (obstacle-sized): clearance 0.299 m at t+2.00 s -> slow
-   14.07 s  obstacle idx 91-100: pass right offset -0.16 m, obstacle clearance 0.219 m (plan 0.240 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.74
-   14.76 s  map -> base_link is 0.62 s old, holding stop
-   14.91 s  static tracks 5 (nearest 0.71 m), dynamic 1, align q 0.05
-   15.86 s  map -> base_link is 0.57 s old, holding stop
-   17.07 s  static tracks 7 (nearest 0.37 m), dynamic 1, align q 0.17
-   17.29 s  map -> base_link is 0.69 s old, holding stop
-   18.69 s  map -> base_link is 0.68 s old, holding stop
-   18.72 s  STUCK: no progress for 3.1 s, reversing 0.40 m steering right (attempt 1/3, 0.91 m clear behind)
-   19.14 s  static tracks 8 (nearest 0.25 m), dynamic 1, align q 0.20
-   20.51 s  map -> base_link is 0.87 s old, holding stop
-   20.61 s  reverse finished after 0.45 m, re-planning and restarting
-   21.58 s  static tracks 7 (nearest 0.64 m), dynamic 2, align q 0.37
-   22.05 s  dynamic track 11 (rival-sized): clearance 0.158 m at t+1.25 s -> stop
-   22.05 s  map -> base_link is 0.71 s old, holding stop
-   23.17 s  dynamic track 12 (rival-sized): clearance 0.117 m at t+1.75 s -> stop
-   23.44 s  map -> base_link is 0.77 s old, holding stop
-   23.62 s  static tracks 7 (nearest 0.83 m), dynamic 1, align q 0.06
-   24.61 s  dynamic track 12 (rival-sized): clearance 0.234 m at t+2.00 s -> slow
-   25.18 s  map -> base_link is 0.74 s old, holding stop
-   25.84 s  static tracks 5 (nearest 1.64 m), dynamic 0, align q 0.26
-   25.84 s  obstacle passed, back to the global path
-   27.61 s  dynamic track 26 (obstacle-sized): clearance 0.320 m at t+2.00 s -> follow
-   27.83 s  static tracks 8 (nearest 0.05 m), dynamic 2, align q 0.40
-   28.22 s  STUCK: no progress for 3.0 s, reversing 0.40 m steering left (attempt 2/3, 0.91 m clear behind)
-   29.40 s  obstacle idx 93-98: pass left offset +0.04 m, obstacle clearance 0.345 m (plan 0.252 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   29.41 s  dynamic track 32 (obstacle-sized): clearance 0.323 m at t+1.50 s -> slow
-   29.61 s  obstacle passed, back to the global path
-   29.83 s  obstacle idx 93-99: pass left offset +0.20 m, obstacle clearance 0.329 m (plan 0.240 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   29.87 s  static tracks 10 (nearest 0.31 m), dynamic 1, align q 0.40
-   30.33 s  map -> base_link is 0.63 s old, holding stop
-   30.97 s  dynamic track 32 (rival-sized): clearance 0.204 m at t+0.00 s -> slow
-   31.49 s  reverse finished after 2.74 m, re-planning and restarting
-   32.62 s  map -> base_link is 0.75 s old, holding stop
-   32.83 s  static tracks 10 (nearest 0.80 m), dynamic 0, align q 0.36
-   32.83 s  obstacle passed, back to the global path
-   34.89 s  static tracks 13 (nearest 0.21 m), dynamic 1, align q 0.48
-   36.94 s  static tracks 13 (nearest 0.23 m), dynamic 0, align q 0.48
-   37.45 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-   38.98 s  static tracks 12 (nearest 0.23 m), dynamic 0, align q 0.49
-   41.03 s  static tracks 11 (nearest 0.23 m), dynamic 0, align q 0.48
-   42.52 s  STUCK: no progress for 3.1 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-   43.08 s  static tracks 11 (nearest 0.22 m), dynamic 0, align q 0.48
-   45.13 s  static tracks 11 (nearest 0.23 m), dynamic 0, align q 0.49
-   47.18 s  static tracks 11 (nearest 0.23 m), dynamic 0, align q 0.49
-   47.53 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-   49.23 s  static tracks 10 (nearest 0.23 m), dynamic 0, align q 0.49
-   51.27 s  static tracks 9 (nearest 0.22 m), dynamic 0, align q 0.47
-   52.56 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-   53.32 s  static tracks 9 (nearest 0.24 m), dynamic 0, align q 0.48
-   55.38 s  static tracks 4 (nearest 0.23 m), dynamic 0, align q 0.49
-   57.42 s  static tracks 5 (nearest 0.21 m), dynamic 0, align q 0.48
-   57.63 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-   59.47 s  static tracks 2 (nearest 0.23 m), dynamic 0, align q 0.48
-   61.52 s  static tracks 2 (nearest 0.24 m), dynamic 0, align q 0.48
-   62.63 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-   63.57 s  static tracks 2 (nearest 0.23 m), dynamic 0, align q 0.48
-   65.62 s  static tracks 2 (nearest 0.22 m), dynamic 0, align q 0.48
-   67.67 s  static tracks 2 (nearest 0.23 m), dynamic 0, align q 0.48
-   67.67 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-   69.72 s  static tracks 2 (nearest 0.23 m), dynamic 0, align q 0.48
-   71.76 s  static tracks 2 (nearest 0.22 m), dynamic 0, align q 0.49
-   72.73 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-   73.82 s  static tracks 2 (nearest 0.22 m), dynamic 0, align q 0.48
-   75.86 s  static tracks 2 (nearest 0.23 m), dynamic 0, align q 0.48
-   77.74 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-   77.91 s  static tracks 2 (nearest 0.23 m), dynamic 0, align q 0.48
-   79.95 s  static tracks 2 (nearest 0.23 m), dynamic 0, align q 0.49
-   82.01 s  static tracks 2 (nearest 0.24 m), dynamic 0, align q 0.49
-   82.74 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-   84.06 s  static tracks 1 (nearest 0.23 m), dynamic 0, align q 0.48
-   86.11 s  static tracks 1 (nearest 0.23 m), dynamic 0, align q 0.48
-   87.78 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-   88.16 s  static tracks 1 (nearest 0.23 m), dynamic 0, align q 0.48
-   90.21 s  static tracks 1 (nearest 0.23 m), dynamic 0, align q 0.49
-   92.26 s  static tracks 1 (nearest 0.24 m), dynamic 0, align q 0.49
-   92.85 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-   94.18 s  stalled: no movement for 60 s

Raw samples: `race_raw.csv` (785 rows).
