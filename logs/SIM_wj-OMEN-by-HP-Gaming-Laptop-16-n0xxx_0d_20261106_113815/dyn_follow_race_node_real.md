# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q2

- date: 2026-11-06T11:15:43
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 0.80 m/s, a_lat <= 1.20 m/s2
- obstacle avoidance: on
- run time 165.08 s, laps **1** of 3 requested
- ended because: **stalled: no movement for 60 s**

## self check

- ok: /scan 7.8 Hz, 720 beams, 240.0 deg span
- ok: /odom 865 messages
- ok: map -> base_link fresh (0.004 s), pose (-0.00, -0.01, 0.00 rad)
- ok: map -> odom: 27 messages, single publisher
- ok: odom -> base_link: 865 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx -0.0000 yy -0.0000 aa 0.0000
- ok: wall clearance at the start pose 0.602 m
- ok: 0.422 m from the global path

## laps

| lap | time s | max abs lateral error m | mean abs lateral error m |
|---|---|---|---|
| 1 | 60.15 | 0.5718 | 0.0654 |

- whole run: max |lateral error| 1.8429 m, mean 0.7282 m

## localization error against ground truth

- 1637 samples from `/odom`
- position error mean **1.3999 m**, max **3.3562 m**
- heading error mean 0.1913 rad (10.96 deg), max 2.9961 rad (171.66 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 1286 frames, applied 22% of them, mean quality 0.187
  - correction magnitude: mean |dx| 0.0995 m, |dy| 0.0557 m, |dyaw| 0.05257 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06966 rad (3.99 deg)
- tracks created: 32; ghost-driven avoidance events: 2
- longest standstill 0.70 s, stuck recovery attempts 0
- rejoin recoveries: 3 triggered, 2 cleared; departures past 0.6 m: 2
- reverse: allowed True, 0 manoeuvres, nearest obstacle at a reverse start n/a m
- scan callback max 155.0 ms, plan() max 119.1 ms
- /scan 7.8 Hz, 1315 messages
- `/odom` 38974 messages
- /limo_status 0 messages
- `map -> odom`: 176 messages, 0 stamp regressions
- `odom -> base_link`: 37265 messages, 0 stamp regressions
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
-    1.50 s  rejoin recovery armed: first join at 0.109 m
-   15.78 s  static tracks 1 (nearest 2.32 m), dynamic 0, align q 0.15
-   15.81 s  obstacle idx 272-280: pass right offset -0.08 m, obstacle clearance 0.361 m (plan 0.349 m), wall clearance 0.292 m, feasible=True [rollout], speed cap 0.80
-   17.78 s  dynamic track 2 (obstacle-sized): clearance 0.239 m at t+2.00 s -> slow
-   17.83 s  static tracks 1 (nearest 0.81 m), dynamic 1, align q 0.19
-   19.87 s  static tracks 1 (nearest 0.61 m), dynamic 1, align q 0.14
-   20.43 s  obstacle passed, back to the global path
-   20.43 s  dynamic track 2 (obstacle-sized): clearance 0.320 m at t+0.25 s -> follow
-   21.45 s  obstacle idx 279-287: pass left offset +0.44 m, obstacle clearance 0.209 m (plan 0.345 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.61
-   21.45 s  dynamic track 2 (obstacle-sized): clearance 0.177 m at t+2.00 s -> stop
-   21.93 s  static tracks 1 (nearest 1.73 m), dynamic 1, align q 0.29
-   22.51 s  dynamic track 2 (obstacle-sized): clearance -0.054 m at t+2.00 s -> stop
-   23.37 s  REJOIN: lateral error 0.390 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   23.71 s  obstacle passed, back to the global path
-   23.71 s  dynamic track 2 (obstacle-sized): clearance -0.083 m at t+0.00 s -> stop
-   23.93 s  obstacle idx 285-308: pass left offset +0.48 m, obstacle clearance 0.004 m (plan 0.019 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.31
-   23.97 s  static tracks 2 (nearest 1.09 m), dynamic 1, align q 0.06
-   24.80 s  map -> base_link is 0.52 s old, holding stop
-   24.97 s  dynamic track 2 (obstacle-sized): clearance 0.245 m at t+0.75 s -> slow
-   25.25 s  obstacle passed, back to the global path
-   25.32 s  obstacle idx 291-309: pass left offset +0.24 m, obstacle clearance 0.251 m (plan 0.339 m), wall clearance 0.350 m, feasible=True [rollout], speed cap 0.67
-   25.93 s  obstacle passed, back to the global path
-   26.02 s  static tracks 3 (nearest 0.79 m), dynamic 0, align q 0.50
-   26.06 s  REJOIN: back on the path at 0.127 m after 2.7 s
-   28.08 s  static tracks 3 (nearest 1.57 m), dynamic 0, align q 0.46
-   30.13 s  static tracks 3 (nearest 2.58 m), dynamic 0, align q 0.33
-   32.18 s  static tracks 3 (nearest 4.54 m), dynamic 0, align q 0.17
-   34.23 s  static tracks 3 (nearest 6.44 m), dynamic 0, align q 0.07
-   36.28 s  static tracks 3 (nearest 8.45 m), dynamic 0, align q 0.26
-   38.32 s  static tracks 3 (nearest 10.19 m), dynamic 0, align q 0.06
-   40.38 s  static tracks 3 (nearest 11.81 m), dynamic 0, align q 0.14
-   42.42 s  static tracks 2 (nearest 13.67 m), dynamic 0, align q 0.10
-   44.46 s  static tracks 2 (nearest 15.53 m), dynamic 0, align q 0.51
-   46.52 s  static tracks 2 (nearest 16.65 m), dynamic 0, align q 0.15
-   48.57 s  static tracks 2 (nearest 16.44 m), dynamic 0, align q 0.09
-   60.15 s  lap 1: 60.15 s, max |lateral error| 0.572 m
-   75.35 s  static tracks 1 (nearest 2.65 m), dynamic 0, align q 0.12
-   75.37 s  obstacle idx 275-278: pass left offset +0.52 m, obstacle clearance 0.346 m (plan 0.349 m), wall clearance 0.158 m, feasible=True [rollout], speed cap 0.80
-   76.57 s  dynamic track 9 (obstacle-sized): clearance -0.137 m at t+2.00 s -> stop
-   78.32 s  obstacle passed, back to the global path
-   78.45 s  dynamic track 9 (obstacle-sized): clearance 0.309 m at t+1.00 s -> slow
-   79.45 s  dynamic track 9 (obstacle-sized): clearance 0.220 m at t+0.75 s -> follow
-   79.61 s  obstacle idx 276-285: pass right offset -0.12 m, obstacle clearance 0.029 m (plan 0.244 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.34
-   80.54 s  dynamic track 9 (obstacle-sized): clearance -0.003 m at t+0.00 s -> stop
-   81.36 s  static tracks 1 (nearest 0.45 m), dynamic 1, align q 0.23
-   81.59 s  dynamic track 9 (obstacle-sized): clearance 0.156 m at t+0.00 s -> stop
-   82.18 s  obstacle passed, back to the global path
-   82.19 s  map -> base_link is 0.54 s old, holding stop
-   82.28 s  REJOIN: lateral error 0.748 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   82.55 s  obstacle idx 284-296: pass left offset +0.32 m, obstacle clearance 0.942 m (plan 0.346 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   82.55 s  dynamic track 11 (obstacle-sized): clearance -0.176 m at t+0.00 s -> stop
-   82.92 s  obstacle passed, back to the global path
-   82.92 s  REJOIN: back on the path at 0.008 m after 0.6 s
-   82.98 s  REJOIN: lateral error 1.350 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   83.06 s  obstacle idx 299-326: pass left offset +0.80 m, obstacle clearance 1.296 m (plan 0.331 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   83.41 s  static tracks 1 (nearest 0.84 m), dynamic 1, align q 0.02
-   83.80 s  obstacle passed, back to the global path
-   85.46 s  static tracks 2 (nearest 0.88 m), dynamic 0, align q 0.43
-   87.39 s  STUCK: no progress for 3.0 s but only 0.11 m behind the car (from the trail), under the 0.35 m needed to reverse
-   87.51 s  static tracks 3 (nearest 0.48 m), dynamic 0, align q 0.27
-   89.56 s  static tracks 3 (nearest 0.38 m), dynamic 0, align q 0.27
-   91.61 s  static tracks 3 (nearest 0.36 m), dynamic 0, align q 0.28
-   92.40 s  STUCK: no progress for 3.0 s but only 0.07 m behind the car (from the trail), under the 0.35 m needed to reverse
-   93.66 s  static tracks 2 (nearest 1.66 m), dynamic 0, align q 0.26
-   95.71 s  static tracks 2 (nearest 2.04 m), dynamic 1, align q 0.26
-   97.75 s  static tracks 3 (nearest 0.35 m), dynamic 0, align q 0.38
-   97.79 s  STUCK: no progress for 3.1 s but only 0.06 m behind the car (from the trail), under the 0.35 m needed to reverse
-   99.81 s  static tracks 3 (nearest 0.35 m), dynamic 0, align q 0.38
-  101.86 s  static tracks 3 (nearest 0.35 m), dynamic 0, align q 0.37
-  102.52 s  obstacle idx 370-378: pass right offset -0.12 m, obstacle clearance 2.321 m (plan 0.303 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-  102.79 s  STUCK: no progress for 3.1 s but only 0.05 m behind the car (from the trail), under the 0.35 m needed to reverse
-  103.91 s  static tracks 3 (nearest 0.35 m), dynamic 0, align q 0.38
-  105.97 s  static tracks 3 (nearest 0.34 m), dynamic 0, align q 0.18
-  107.79 s  obstacle passed, back to the global path
-  108.01 s  static tracks 3 (nearest 0.34 m), dynamic 0, align q 0.19
-  108.10 s  STUCK: no progress for 3.0 s but only 0.03 m behind the car (from the trail), under the 0.35 m needed to reverse
-  110.06 s  static tracks 2 (nearest 0.34 m), dynamic 0, align q 0.20
-  112.11 s  static tracks 1 (nearest 0.34 m), dynamic 0, align q 0.19
-  113.11 s  STUCK: no progress for 3.0 s but only 0.04 m behind the car (from the trail), under the 0.35 m needed to reverse
-  114.16 s  static tracks 1 (nearest 0.34 m), dynamic 0, align q 0.22
-  116.22 s  static tracks 1 (nearest 0.34 m), dynamic 0, align q 0.20
-  118.15 s  STUCK: no progress for 3.0 s but only 0.03 m behind the car (from the trail), under the 0.35 m needed to reverse
-  118.26 s  static tracks 1 (nearest 0.34 m), dynamic 0, align q 0.20
-  120.32 s  static tracks 1 (nearest 0.34 m), dynamic 0, align q 0.20
-  122.37 s  static tracks 1 (nearest 0.34 m), dynamic 0, align q 0.21
-  123.21 s  STUCK: no progress for 3.1 s but only 0.03 m behind the car (from the trail), under the 0.35 m needed to reverse
-  124.41 s  static tracks 1 (nearest 0.34 m), dynamic 0, align q 0.21
-  126.46 s  static tracks 1 (nearest 0.34 m), dynamic 0, align q 0.21
-  128.21 s  STUCK: no progress for 3.0 s but only 0.03 m behind the car (from the trail), under the 0.35 m needed to reverse
-  128.51 s  static tracks 1 (nearest 0.35 m), dynamic 0, align q 0.19
-  130.57 s  static tracks 1 (nearest 0.36 m), dynamic 0, align q 0.12
-  132.60 s  static tracks 1 (nearest 0.36 m), dynamic 0, align q 0.12
-  133.25 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car (from the map), under the 0.35 m needed to reverse
-  134.66 s  static tracks 1 (nearest 0.35 m), dynamic 0, align q 0.18
-  136.70 s  static tracks 1 (nearest 0.34 m), dynamic 0, align q 0.19
-  138.32 s  STUCK: no progress for 3.1 s but only 0.00 m behind the car (from the map), under the 0.35 m needed to reverse
-  138.75 s  static tracks 1 (nearest 0.35 m), dynamic 0, align q 0.14
-  140.80 s  static tracks 1 (nearest 0.35 m), dynamic 0, align q 0.14
-  142.85 s  static tracks 1 (nearest 0.35 m), dynamic 0, align q 0.15
-  143.32 s  STUCK: no progress for 3.1 s but only 0.00 m behind the car (from the map), under the 0.35 m needed to reverse
-  144.91 s  static tracks 1 (nearest 0.35 m), dynamic 0, align q 0.12
-  146.95 s  static tracks 1 (nearest 0.35 m), dynamic 0, align q 0.11
-  149.00 s  static tracks 1 (nearest 0.35 m), dynamic 0, align q 0.17
-  150.02 s  STUCK: no progress for 3.0 s but only 0.04 m behind the car (from the trail), under the 0.35 m needed to reverse
-  151.05 s  static tracks 1 (nearest 0.35 m), dynamic 0, align q 0.16
-  153.09 s  static tracks 1 (nearest 0.35 m), dynamic 0, align q 0.17
-  155.03 s  STUCK: no progress for 3.0 s but only 0.04 m behind the car (from the trail), under the 0.35 m needed to reverse
-  155.15 s  static tracks 1 (nearest 0.35 m), dynamic 0, align q 0.15
-  157.19 s  static tracks 1 (nearest 0.33 m), dynamic 0, align q 0.24
-  159.24 s  static tracks 1 (nearest 0.34 m), dynamic 0, align q 0.24
-  160.03 s  STUCK: no progress for 3.0 s but only 0.04 m behind the car (from the trail), under the 0.35 m needed to reverse
-  161.29 s  static tracks 1 (nearest 0.34 m), dynamic 0, align q 0.25
-  163.34 s  static tracks 1 (nearest 0.34 m), dynamic 0, align q 0.25
-  164.93 s  stalled: no movement for 60 s

Raw samples: `race_raw.csv` (1637 rows).
