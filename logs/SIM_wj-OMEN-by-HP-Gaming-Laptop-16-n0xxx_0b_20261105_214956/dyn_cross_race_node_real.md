# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q2

- date: 2026-11-05T21:15:08
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 0.80 m/s, a_lat <= 1.20 m/s2
- obstacle avoidance: on
- run time 141.72 s, laps **1** of 3 requested
- ended because: **stalled: no movement for 60 s**

## self check

- ok: /scan 7.7 Hz, 720 beams, 240.0 deg span
- ok: /odom 761 messages
- ok: map -> base_link fresh (0.004 s), pose (-0.00, -0.01, 0.00 rad)
- ok: map -> odom: 32 messages, single publisher
- ok: odom -> base_link: 761 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx -0.0000 yy -0.0000 aa 0.0000
- ok: wall clearance at the start pose 0.602 m
- ok: 0.422 m from the global path

## laps

| lap | time s | max abs lateral error m | mean abs lateral error m |
|---|---|---|---|
| 1 | 57.25 | 0.5234 | 0.0395 |

- whole run: max |lateral error| 3.2798 m, mean 0.5489 m

## localization error against ground truth

- 1333 samples from `/odom`
- position error mean **1.6177 m**, max **5.1848 m**
- heading error mean 0.2102 rad (12.04 deg), max 2.8545 rad (163.55 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 1052 frames, applied 30% of them, mean quality 0.199
  - correction magnitude: mean |dx| 0.0741 m, |dy| 0.0404 m, |dyaw| 0.04207 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06966 rad (3.99 deg)
- tracks created: 58; ghost-driven avoidance events: 0
- longest standstill 1.00 s, stuck recovery attempts 3
  -   85.04 s  {'t': 85.04371070861816, 'event': 'reverse_start', 'held_s': 3.000998020172119, 'attempt': 1, 'rear_clear_m': 0.7550000000000002}
  -   88.05 s  {'t': 88.04596948623657, 'event': 'reverse_done', 'distance_m': 0.006791882857084109, 'attempt': 1}
  -   91.18 s  {'t': 91.18320989608765, 'event': 'reverse_start', 'held_s': 3.0375826358795166, 'attempt': 2, 'rear_clear_m': 0.8050000000000003}
  -   94.58 s  {'t': 94.58114767074585, 'event': 'reverse_done', 'distance_m': 0.017056892207785255, 'attempt': 2}
  -   98.36 s  {'t': 98.35876870155334, 'event': 'reverse_start', 'held_s': 3.0045223236083984, 'attempt': 3, 'rear_clear_m': 0.9050000000000002}
  -  101.46 s  {'t': 101.45546746253967, 'event': 'reverse_done', 'distance_m': 0.00014164889640192886, 'attempt': 3}
- /scan 7.8 Hz, 1130 messages
- `/odom` 30801 messages
- /limo_status 0 messages
- `map -> odom`: 146 messages, 0 stamp regressions
- `odom -> base_link`: 29388 messages, 0 stamp regressions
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
-   15.12 s  static tracks 1 (nearest 2.79 m), dynamic 0, align q 0.07
-   15.27 s  obstacle idx 273-278: pass right offset -0.32 m, obstacle clearance 0.256 m, wall clearance 0.100 m, feasible=True, speed cap 0.80
-   15.89 s  obstacle passed, back to the global path
-   15.89 s  dynamic track 1 (obstacle-sized): clearance 0.168 m at t+2.00 s -> stop
-   15.90 s  map -> base_link is 0.56 s old, holding stop
-   17.42 s  dynamic track 1 (obstacle-sized): clearance 0.342 m at t+1.25 s -> slow
-   18.44 s  dynamic track 1 (obstacle-sized): clearance 0.291 m at t+1.75 s -> slow
-   18.83 s  static tracks 1 (nearest 0.82 m), dynamic 0, align q 0.15
-   18.97 s  obstacle idx 274-283: pass right offset -0.34 m, obstacle clearance 0.225 m, wall clearance 0.050 m, feasible=True, speed cap 0.75
-   19.88 s  map -> base_link is 0.55 s old, holding stop
-   20.52 s  obstacle passed, back to the global path
-   20.52 s  dynamic track 1 (obstacle-sized): clearance -0.261 m at t+0.25 s -> stop
-   20.87 s  obstacle idx 279-289: pass left offset +0.52 m, obstacle clearance 0.232 m, wall clearance 0.180 m, feasible=True, speed cap 0.76
-   20.92 s  static tracks 1 (nearest 0.50 m), dynamic 1, align q 0.09
-   21.64 s  map -> base_link is 0.50 s old, holding stop
-   22.03 s  obstacle passed, back to the global path
-   22.03 s  dynamic track 2 (obstacle-sized): clearance 0.254 m at t+0.00 s -> slow
-   22.92 s  static tracks 1 (nearest 0.82 m), dynamic 1, align q 0.47
-   24.98 s  static tracks 1 (nearest 3.06 m), dynamic 0, align q 0.18
-   27.02 s  static tracks 1 (nearest 4.81 m), dynamic 0, align q 0.31
-   29.07 s  static tracks 1 (nearest 7.23 m), dynamic 0, align q 0.13
-   31.12 s  static tracks 1 (nearest 9.61 m), dynamic 0, align q 0.14
-   33.17 s  static tracks 1 (nearest 12.04 m), dynamic 0, align q 0.25
-   35.22 s  static tracks 1 (nearest 14.33 m), dynamic 0, align q 0.06
-   37.27 s  static tracks 1 (nearest 16.58 m), dynamic 0, align q 0.06
-   39.32 s  static tracks 1 (nearest 18.82 m), dynamic 0, align q 0.09
-   41.37 s  static tracks 1 (nearest 21.29 m), dynamic 0, align q 0.21
-   43.42 s  static tracks 1 (nearest 22.79 m), dynamic 0, align q 0.09
-   45.47 s  static tracks 1 (nearest 22.94 m), dynamic 0, align q 0.10
-   57.25 s  lap 1: 57.25 s, max |lateral error| 0.523 m
-   72.10 s  static tracks 1 (nearest 2.76 m), dynamic 0, align q 0.07
-   72.23 s  obstacle idx 273-276: pass right offset -0.12 m, obstacle clearance 0.246 m, wall clearance 0.292 m, feasible=True, speed cap 0.79
-   72.96 s  map -> base_link is 0.50 s old, holding stop
-   74.08 s  map -> base_link is 0.58 s old, holding stop
-   74.28 s  obstacle passed, back to the global path
-   75.05 s  dynamic track 4 (obstacle-sized): clearance 0.277 m at t+1.00 s -> slow
-   76.20 s  dynamic track 4 (obstacle-sized): clearance 0.214 m at t+0.50 s -> slow
-   77.23 s  dynamic track 4 (obstacle-sized): clearance 0.095 m at t+0.00 s -> follow
-   77.36 s  static tracks 1 (nearest 0.28 m), dynamic 1, align q 0.03
-   77.46 s  obstacle idx 276-277: pass left offset +0.20 m, obstacle clearance 0.231 m, wall clearance 0.400 m, feasible=True, speed cap 0.76
-   78.26 s  map -> base_link is 0.56 s old, holding stop
-   78.61 s  dynamic track 4 (obstacle-sized): clearance -0.090 m at t+1.25 s -> stop
-   79.38 s  static tracks 10 (nearest 0.41 m), dynamic 0, align q 0.15
-   79.71 s  map -> base_link is 0.70 s old, holding stop
-   79.78 s  obstacle passed, back to the global path
-   80.43 s  dynamic track 20 (rival-sized): clearance -0.128 m at t+0.00 s -> stop
-   81.31 s  obstacle idx 316-323: pass right offset -0.28 m, obstacle clearance 0.247 m, wall clearance 0.250 m, feasible=True, speed cap 0.79
-   81.50 s  static tracks 10 (nearest 1.30 m), dynamic 1, align q 0.00
-   81.50 s  obstacle passed, back to the global path
-   81.50 s  dynamic track 33 (rival-sized): clearance -0.633 m at t+0.75 s -> stop
-   83.63 s  static tracks 11 (nearest 0.39 m), dynamic 1, align q 0.09
-   85.04 s  STUCK: no progress for 3.0 s, reversing 0.40 m steering right (attempt 1/3, 0.76 m clear behind)
-   85.68 s  static tracks 12 (nearest 0.53 m), dynamic 0, align q 0.07
-   87.73 s  static tracks 12 (nearest 0.70 m), dynamic 0, align q 0.08
-   88.05 s  reverse finished after 0.01 m, re-planning and restarting
-   89.78 s  static tracks 12 (nearest 0.79 m), dynamic 0, align q 0.09
-   91.18 s  STUCK: no progress for 3.0 s, reversing 0.40 m steering right (attempt 2/3, 0.81 m clear behind)
-   91.83 s  static tracks 14 (nearest 0.33 m), dynamic 0, align q 0.08
-   93.88 s  static tracks 14 (nearest 0.37 m), dynamic 0, align q 0.09
-   94.39 s  obstacle idx 317-317: pass right offset -0.28 m, obstacle clearance 0.231 m, wall clearance 0.292 m, feasible=True, speed cap 0.76
-   94.58 s  reverse finished after 0.02 m, re-planning and restarting
-   94.94 s  map -> base_link is 0.50 s old, holding stop
-   95.92 s  static tracks 13 (nearest 0.27 m), dynamic 1, align q 0.33
-   96.06 s  map -> base_link is 0.56 s old, holding stop
-   96.32 s  obstacle passed, back to the global path
-   97.97 s  static tracks 14 (nearest 0.43 m), dynamic 0, align q 0.32
-   98.36 s  STUCK: no progress for 3.0 s, reversing 0.40 m steering right (attempt 3/3, 0.91 m clear behind)
-  100.02 s  static tracks 13 (nearest 0.45 m), dynamic 1, align q 0.32
-  101.46 s  reverse finished after 0.00 m, re-planning and restarting
-  102.07 s  static tracks 14 (nearest 0.32 m), dynamic 0, align q 0.25
-  102.53 s  obstacle idx 386-387: pass right offset -0.04 m, obstacle clearance 0.254 m, wall clearance 0.354 m, feasible=True, speed cap 0.80
-  103.81 s  map -> base_link is 0.58 s old, holding stop
-  104.15 s  static tracks 6 (nearest 0.37 m), dynamic 0, align q 0.08
-  104.60 s  STUCK: no progress for 3.0 s and 3 recovery attempts already used, not reversing again
-  104.96 s  map -> base_link is 0.50 s old, holding stop
-  106.26 s  map -> base_link is 0.65 s old, holding stop
-  106.42 s  static tracks 4 (nearest 0.48 m), dynamic 0, align q 0.34
-  107.43 s  obstacle passed, back to the global path
-  107.43 s  map -> base_link is 0.67 s old, holding stop
-  108.47 s  static tracks 4 (nearest 0.75 m), dynamic 0, align q 0.56
-  110.52 s  static tracks 4 (nearest 0.88 m), dynamic 0, align q 0.56
-  110.96 s  STUCK: no progress for 3.1 s and 3 recovery attempts already used, not reversing again
-  112.57 s  static tracks 3 (nearest 1.05 m), dynamic 2, align q 0.30
-  114.61 s  static tracks 4 (nearest 0.53 m), dynamic 1, align q 0.35
-  115.96 s  STUCK: no progress for 3.0 s and 3 recovery attempts already used, not reversing again
-  116.67 s  static tracks 5 (nearest 1.00 m), dynamic 0, align q 0.56
-  117.64 s  obstacle idx 354-360: pass right offset -0.04 m, obstacle clearance 0.255 m, wall clearance 0.350 m, feasible=True, speed cap 0.80
-  118.77 s  map -> base_link is 0.61 s old, holding stop
-  118.98 s  static tracks 4 (nearest 0.98 m), dynamic 0, align q 0.57
-  120.05 s  map -> base_link is 0.53 s old, holding stop
-  121.06 s  STUCK: no progress for 3.1 s and 3 recovery attempts already used, not reversing again
-  121.10 s  static tracks 4 (nearest 0.96 m), dynamic 0, align q 0.57
-  121.89 s  map -> base_link is 0.64 s old, holding stop
-  123.02 s  map -> base_link is 0.56 s old, holding stop
-  123.19 s  static tracks 5 (nearest 0.40 m), dynamic 1, align q 0.29
-  123.21 s  obstacle passed, back to the global path
-  125.24 s  static tracks 5 (nearest 0.21 m), dynamic 1, align q 0.26
-  126.87 s  STUCK: no progress for 3.0 s and 3 recovery attempts already used, not reversing again
-  127.29 s  static tracks 6 (nearest 0.12 m), dynamic 0, align q 0.21
-  129.34 s  static tracks 7 (nearest 0.25 m), dynamic 0, align q 0.22
-  131.39 s  static tracks 7 (nearest 0.44 m), dynamic 0, align q 0.21
-  131.87 s  STUCK: no progress for 3.0 s and 3 recovery attempts already used, not reversing again
-  133.45 s  static tracks 7 (nearest 0.37 m), dynamic 0, align q 0.23
-  135.50 s  static tracks 7 (nearest 0.33 m), dynamic 0, align q 0.23
-  136.90 s  STUCK: no progress for 3.0 s and 3 recovery attempts already used, not reversing again
-  137.54 s  static tracks 6 (nearest 0.48 m), dynamic 1, align q 0.24
-  139.59 s  static tracks 6 (nearest 0.63 m), dynamic 1, align q 0.26
-  141.58 s  stalled: no movement for 60 s
-  141.67 s  static tracks 5 (nearest 0.78 m), dynamic 0, align q 0.26

Raw samples: `race_raw.csv` (1333 rows).
