# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q2

- date: 2026-11-06T10:46:03
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 0.80 m/s, a_lat <= 1.20 m/s2
- obstacle avoidance: on
- run time 102.29 s, laps **0** of 3 requested
- ended because: **stalled: no movement for 60 s**

## self check

- ok: /scan 7.5 Hz, 720 beams, 240.0 deg span
- ok: /odom 790 messages
- ok: map -> base_link fresh (0.004 s), pose (-0.00, -0.01, 0.00 rad)
- ok: map -> odom: 24 messages, single publisher
- ok: odom -> base_link: 789 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx -0.0000 yy -0.0000 aa 0.0000
- ok: wall clearance at the start pose 0.602 m
- ok: 0.423 m from the global path

## laps

- no lap completed

- whole run: max |lateral error| 2.1136 m, mean 1.1426 m

## localization error against ground truth

- 702 samples from `/odom`
- position error mean **5.4497 m**, max **7.2118 m**
- heading error mean 0.2475 rad (14.18 deg), max 1.4526 rad (83.23 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 548 frames, applied 80% of them, mean quality 0.430
  - correction magnitude: mean |dx| 0.1061 m, |dy| 0.1221 m, |dyaw| 0.02384 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06960 rad (3.99 deg)
- tracks created: 43; ghost-driven avoidance events: 0
- longest standstill 1.63 s, stuck recovery attempts 3
  -   26.71 s  {'t': 26.714789867401123, 'event': 'reverse_start', 'held_s': 4.30921483039856, 'attempt': 1, 'rear_clear_m': 1.1050000000000004}
  -   28.31 s  {'t': 28.31454062461853, 'event': 'reverse_done', 'distance_m': 4.588298946330924, 'attempt': 1}
  -   32.39 s  {'t': 32.393261671066284, 'event': 'reverse_start', 'held_s': 3.0828609466552734, 'attempt': 2, 'rear_clear_m': 1.1050000000000004}
  -   33.67 s  {'t': 33.6715292930603, 'event': 'reverse_done', 'distance_m': 0.49595740633337954, 'attempt': 2}
  -   37.55 s  {'t': 37.54765558242798, 'event': 'reverse_start', 'held_s': 3.0341906547546387, 'attempt': 3, 'rear_clear_m': 1.1050000000000004}
  -   40.58 s  {'t': 40.580589294433594, 'event': 'reverse_done', 'distance_m': 0.3107384391738071, 'attempt': 3}
- /scan 7.6 Hz, 806 messages
- `/odom` 14618 messages
- /limo_status 0 messages
- `map -> odom`: 200 messages, 0 stamp regressions
- `odom -> base_link`: 14261 messages, 0 stamp regressions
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
-    6.59 s  static tracks 1 (nearest 2.81 m), dynamic 0, align q 0.13
-    6.73 s  obstacle idx 142-146: pass right offset -0.40 m, obstacle clearance 0.309 m (plan 0.324 m), wall clearance 0.250 m, feasible=True [rollout], speed cap 0.75
-    7.73 s  map -> base_link is 0.78 s old, holding stop
-    7.87 s  obstacle passed, back to the global path
-    8.38 s  dynamic track 1 (obstacle-sized): clearance 0.241 m at t+2.00 s -> follow
-    8.66 s  obstacle idx 141-148: pass right offset -0.52 m, obstacle clearance 0.364 m (plan 0.354 m), wall clearance 0.250 m, feasible=True [rollout], speed cap 0.80
-    8.70 s  static tracks 1 (nearest 1.63 m), dynamic 0, align q 0.19
-    9.43 s  map -> base_link is 0.56 s old, holding stop
-   10.36 s  obstacle passed, back to the global path
-   10.83 s  obstacle idx 136-178: pass right offset -0.92 m, obstacle clearance 0.028 m (plan 0.068 m), wall clearance 0.100 m, feasible=False [rollout], speed cap 0.34
-   10.84 s  map -> base_link is 0.51 s old, holding stop
-   11.07 s  static tracks 5 (nearest 0.20 m), dynamic 2, align q 0.06
-   12.71 s  map -> base_link is 0.90 s old, holding stop
-   13.44 s  static tracks 6 (nearest 0.75 m), dynamic 0, align q 0.10
-   14.54 s  map -> base_link is 0.91 s old, holding stop
-   15.61 s  static tracks 8 (nearest 0.95 m), dynamic 0, align q 0.22
-   15.89 s  map -> base_link is 0.72 s old, holding stop
-   16.55 s  dynamic track 14 (obstacle-sized): clearance 0.271 m at t+1.50 s -> slow
-   17.32 s  map -> base_link is 0.61 s old, holding stop
-   17.73 s  static tracks 10 (nearest 0.11 m), dynamic 1, align q 0.39
-   18.48 s  map -> base_link is 0.57 s old, holding stop
-   19.86 s  map -> base_link is 0.62 s old, holding stop
-   20.03 s  static tracks 8 (nearest 1.01 m), dynamic 3, align q 0.37
-   21.21 s  dynamic track 18 (obstacle-sized): clearance 0.182 m at t+0.00 s -> slow
-   22.31 s  map -> base_link is 1.04 s old, holding stop
-   22.46 s  static tracks 8 (nearest 1.14 m), dynamic 2, align q 0.24
-   25.01 s  map -> base_link is 1.31 s old, holding stop
-   25.15 s  static tracks 9 (nearest 1.39 m), dynamic 1, align q 0.23
-   26.66 s  map -> base_link is 0.62 s old, holding stop
-   26.71 s  STUCK: no progress for 4.3 s, reversing 0.40 m steering right (attempt 1/3, 1.11 m clear behind from the map)
-   27.61 s  static tracks 10 (nearest 1.64 m), dynamic 0, align q 0.20
-   28.29 s  obstacle passed, back to the global path
-   28.29 s  map -> base_link is 1.13 s old, holding stop
-   28.31 s  reverse finished after 4.59 m, re-planning and restarting
-   28.81 s  obstacle idx 107-116: pass left offset +0.00 m, obstacle clearance 3.195 m (plan 0.216 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   28.81 s  obstacle idx 146-148: pass left offset +0.12 m, obstacle clearance 3.195 m (plan 0.335 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   29.11 s  obstacle passed, back to the global path
-   29.51 s  obstacle idx 44-61: pass right offset -0.20 m, obstacle clearance 0.833 m (plan 0.324 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   29.74 s  static tracks 10 (nearest 1.80 m), dynamic 2, align q 0.48
-   30.75 s  map -> base_link is 0.77 s old, holding stop
-   31.83 s  static tracks 12 (nearest 1.66 m), dynamic 0, align q 0.47
-   31.97 s  map -> base_link is 0.54 s old, holding stop
-   32.39 s  STUCK: no progress for 3.1 s, reversing 0.40 m steering right (attempt 2/3, 1.11 m clear behind from the map)
-   33.12 s  map -> base_link is 0.58 s old, holding stop
-   33.67 s  reverse finished after 0.50 m, re-planning and restarting
-   33.89 s  static tracks 13 (nearest 1.74 m), dynamic 0, align q 0.16
-   34.45 s  map -> base_link is 0.60 s old, holding stop
-   35.72 s  map -> base_link is 0.62 s old, holding stop
-   35.91 s  static tracks 9 (nearest 1.25 m), dynamic 0, align q 0.20
-   37.07 s  map -> base_link is 0.64 s old, holding stop
-   37.55 s  STUCK: no progress for 3.0 s, reversing 0.40 m steering right (attempt 3/3, 1.11 m clear behind from the map)
-   38.00 s  static tracks 8 (nearest 0.74 m), dynamic 0, align q 0.18
-   38.38 s  map -> base_link is 0.66 s old, holding stop
-   39.52 s  map -> base_link is 0.61 s old, holding stop
-   40.18 s  static tracks 11 (nearest 0.99 m), dynamic 1, align q 0.12
-   40.58 s  reverse finished after 0.31 m, re-planning and restarting
-   40.81 s  map -> base_link is 0.50 s old, holding stop
-   42.01 s  map -> base_link is 0.68 s old, holding stop
-   42.40 s  static tracks 9 (nearest 1.23 m), dynamic 1, align q 0.49
-   43.29 s  map -> base_link is 0.57 s old, holding stop
-   44.45 s  static tracks 11 (nearest 0.85 m), dynamic 0, align q 0.48
-   44.66 s  map -> base_link is 0.69 s old, holding stop
-   46.05 s  map -> base_link is 0.58 s old, holding stop
-   46.52 s  static tracks 10 (nearest 0.83 m), dynamic 0, align q 0.51
-   46.73 s  STUCK: no progress for 3.3 s and 3 recovery attempts already used, not reversing again
-   47.46 s  map -> base_link is 0.68 s old, holding stop
-   48.62 s  map -> base_link is 0.60 s old, holding stop
-   48.84 s  static tracks 10 (nearest 0.84 m), dynamic 0, align q 0.50
-   50.07 s  map -> base_link is 0.72 s old, holding stop
-   51.11 s  static tracks 10 (nearest 0.82 m), dynamic 0, align q 0.49
-   51.50 s  map -> base_link is 0.64 s old, holding stop
-   52.50 s  STUCK: no progress for 3.8 s and 3 recovery attempts already used, not reversing again
-   52.93 s  map -> base_link is 0.63 s old, holding stop
-   53.49 s  static tracks 9 (nearest 0.83 m), dynamic 0, align q 0.49
-   54.32 s  map -> base_link is 0.62 s old, holding stop
-   55.74 s  map -> base_link is 0.68 s old, holding stop
-   55.88 s  static tracks 9 (nearest 0.82 m), dynamic 0, align q 0.49
-   57.14 s  map -> base_link is 0.68 s old, holding stop
-   58.11 s  STUCK: no progress for 3.7 s and 3 recovery attempts already used, not reversing again
-   58.15 s  static tracks 7 (nearest 0.82 m), dynamic 0, align q 0.49
-   58.28 s  map -> base_link is 0.67 s old, holding stop
-   59.39 s  map -> base_link is 0.56 s old, holding stop
-   60.29 s  static tracks 6 (nearest 0.83 m), dynamic 0, align q 0.49
-   60.59 s  map -> base_link is 0.59 s old, holding stop
-   60.75 s  obstacle passed, back to the global path
-   62.41 s  static tracks 5 (nearest 0.83 m), dynamic 0, align q 0.49
-   63.13 s  STUCK: no progress for 3.0 s and 3 recovery attempts already used, not reversing again
-   64.46 s  static tracks 4 (nearest 0.82 m), dynamic 0, align q 0.49
-   66.51 s  static tracks 3 (nearest 0.83 m), dynamic 0, align q 0.49
-   68.13 s  STUCK: no progress for 3.0 s and 3 recovery attempts already used, not reversing again
-   68.56 s  static tracks 2 (nearest 0.82 m), dynamic 0, align q 0.49
-   70.61 s  static tracks 2 (nearest 0.84 m), dynamic 0, align q 0.49
-   72.65 s  static tracks 2 (nearest 0.82 m), dynamic 0, align q 0.49
-   73.13 s  STUCK: no progress for 3.1 s and 3 recovery attempts already used, not reversing again
-   74.71 s  static tracks 2 (nearest 0.83 m), dynamic 0, align q 0.49
-   76.75 s  static tracks 2 (nearest 0.83 m), dynamic 0, align q 0.50
-   78.17 s  STUCK: no progress for 3.0 s and 3 recovery attempts already used, not reversing again
-   78.80 s  static tracks 2 (nearest 0.83 m), dynamic 0, align q 0.50
-   80.85 s  static tracks 2 (nearest 0.84 m), dynamic 0, align q 0.50
-   82.90 s  static tracks 2 (nearest 0.84 m), dynamic 0, align q 0.51
-   83.24 s  STUCK: no progress for 3.0 s and 3 recovery attempts already used, not reversing again
-   84.95 s  static tracks 2 (nearest 0.85 m), dynamic 0, align q 0.50
-   86.99 s  static tracks 2 (nearest 0.85 m), dynamic 0, align q 0.52
-   88.34 s  STUCK: no progress for 3.0 s and 3 recovery attempts already used, not reversing again
-   89.04 s  static tracks 2 (nearest 0.85 m), dynamic 0, align q 0.52
-   91.09 s  static tracks 2 (nearest 0.86 m), dynamic 0, align q 0.51
-   93.14 s  static tracks 2 (nearest 0.86 m), dynamic 0, align q 0.53
-   93.34 s  STUCK: no progress for 3.0 s and 3 recovery attempts already used, not reversing again
-   95.19 s  static tracks 2 (nearest 0.86 m), dynamic 0, align q 0.55
-   97.24 s  static tracks 2 (nearest 0.87 m), dynamic 0, align q 0.56
-   98.34 s  STUCK: no progress for 3.0 s and 3 recovery attempts already used, not reversing again
-   99.29 s  static tracks 2 (nearest 0.87 m), dynamic 0, align q 0.57
-  101.34 s  static tracks 2 (nearest 0.88 m), dynamic 0, align q 0.57
-  102.15 s  stalled: no movement for 60 s

Raw samples: `race_raw.csv` (702 rows).
