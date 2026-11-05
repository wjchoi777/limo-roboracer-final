# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q2

- date: 2026-11-06T00:59:43
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 0.80 m/s, a_lat <= 1.20 m/s2
- obstacle avoidance: on
- run time 164.99 s, laps **1** of 3 requested
- ended because: **stalled: no movement for 60 s**

## self check

- ok: /scan 7.5 Hz, 720 beams, 240.0 deg span
- ok: /odom 839 messages
- ok: map -> base_link fresh (0.004 s), pose (0.01, -0.01, -0.08 rad)
- ok: map -> odom: 26 messages, single publisher
- ok: odom -> base_link: 839 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx 0.0008 yy 0.0000 aa 0.0006
- ok: wall clearance at the start pose 0.602 m
- ok: 0.429 m from the global path

## laps

| lap | time s | max abs lateral error m | mean abs lateral error m |
|---|---|---|---|
| 1 | 64.77 | 0.6255 | 0.0459 |

- whole run: max |lateral error| 1.8129 m, mean 0.7465 m

## localization error against ground truth

- 1479 samples from `/odom`
- position error mean **1.6046 m**, max **3.7349 m**
- heading error mean 1.3304 rad (76.23 deg), max 3.1243 rad (179.01 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 1157 frames, applied 56% of them, mean quality 0.278
  - correction magnitude: mean |dx| 0.0990 m, |dy| 0.0820 m, |dyaw| 0.05495 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06970 rad (3.99 deg)
- tracks created: 59; ghost-driven avoidance events: 0
- longest standstill 0.12 s, stuck recovery attempts 0
- /scan 7.8 Hz, 1314 messages
- `/odom` 35247 messages
- /limo_status 0 messages
- `map -> odom`: 618 messages, 0 stamp regressions
- `odom -> base_link`: 34205 messages, 0 stamp regressions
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
-    0.43 s  static tracks 1 (nearest 2.58 m), dynamic 0, align q 0.31
-    0.61 s  obstacle idx 47-52: pass right offset -0.60 m, obstacle clearance 0.239 m (plan 0.228 m), wall clearance 0.100 m, feasible=True [rollout], speed cap 0.78
-    1.75 s  map -> base_link is 0.64 s old, holding stop
-    2.47 s  static tracks 1 (nearest 0.66 m), dynamic 1, align q 0.49
-    3.00 s  map -> base_link is 0.62 s old, holding stop
-    4.44 s  map -> base_link is 0.65 s old, holding stop
-    4.66 s  static tracks 1 (nearest 1.05 m), dynamic 1, align q 0.19
-    5.40 s  dynamic track 1 (obstacle-sized): clearance 0.322 m at t+1.00 s -> slow
-    5.94 s  map -> base_link is 0.69 s old, holding stop
-    6.74 s  static tracks 2 (nearest 0.28 m), dynamic 0, align q 0.05
-    7.36 s  map -> base_link is 0.78 s old, holding stop
-    8.55 s  map -> base_link is 0.70 s old, holding stop
-    8.77 s  static tracks 3 (nearest 0.35 m), dynamic 0, align q 0.24
-   10.09 s  map -> base_link is 0.66 s old, holding stop
-   10.40 s  dynamic track 5 (obstacle-sized): clearance 0.237 m at t+0.00 s -> follow
-   11.00 s  static tracks 2 (nearest 2.21 m), dynamic 1, align q 0.49
-   11.24 s  map -> base_link is 0.61 s old, holding stop
-   11.70 s  dynamic track 5 (obstacle-sized): clearance 0.204 m at t+0.00 s -> follow
-   12.55 s  map -> base_link is 0.50 s old, holding stop
-   12.94 s  dynamic track 5 (obstacle-sized): clearance 0.198 m at t+0.25 s -> slow
-   13.21 s  static tracks 2 (nearest 3.48 m), dynamic 1, align q 0.30
-   14.12 s  map -> base_link is 0.75 s old, holding stop
-   14.51 s  dynamic track 5 (obstacle-sized): clearance 0.244 m at t+0.00 s -> slow
-   15.34 s  map -> base_link is 0.62 s old, holding stop
-   15.56 s  static tracks 3 (nearest 0.85 m), dynamic 1, align q 0.20
-   15.56 s  obstacle passed, back to the global path
-   17.60 s  static tracks 3 (nearest 4.57 m), dynamic 0, align q 0.17
-   19.65 s  static tracks 3 (nearest 8.26 m), dynamic 0, align q 0.33
-   21.71 s  static tracks 3 (nearest 10.66 m), dynamic 0, align q 0.20
-   23.75 s  static tracks 3 (nearest 12.36 m), dynamic 0, align q 0.21
-   25.80 s  static tracks 3 (nearest 12.15 m), dynamic 0, align q 0.06
-   27.85 s  static tracks 2 (nearest 12.55 m), dynamic 0, align q 0.19
-   29.90 s  static tracks 2 (nearest 11.87 m), dynamic 0, align q 0.23
-   31.95 s  static tracks 1 (nearest 17.13 m), dynamic 0, align q 0.35
-   34.00 s  static tracks 1 (nearest 17.84 m), dynamic 0, align q 0.24
-   36.05 s  static tracks 1 (nearest 18.72 m), dynamic 0, align q 0.23
-   38.10 s  static tracks 1 (nearest 19.89 m), dynamic 0, align q 0.21
-   63.74 s  static tracks 1 (nearest 2.79 m), dynamic 0, align q 0.13
-   63.93 s  obstacle idx 43-45: pass left offset +0.53 m, obstacle clearance 0.233 m (plan 0.234 m), wall clearance 0.050 m, feasible=True [rollout], speed cap 0.77
-   64.76 s  map -> base_link is 0.61 s old, holding stop
-   64.77 s  lap 1: 64.77 s, max |lateral error| 0.626 m
-   65.88 s  map -> base_link is 0.56 s old, holding stop
-   67.10 s  map -> base_link is 0.60 s old, holding stop
-   68.32 s  map -> base_link is 0.52 s old, holding stop
-   68.70 s  dynamic track 9 (obstacle-sized): clearance 0.263 m at t+0.75 s -> slow
-   69.47 s  map -> base_link is 0.57 s old, holding stop
-   69.82 s  dynamic track 9 (obstacle-sized): clearance 0.154 m at t+0.00 s -> stop
-   71.02 s  dynamic track 9 (obstacle-sized): clearance 0.258 m at t+0.00 s -> follow
-   71.02 s  map -> base_link is 0.66 s old, holding stop
-   71.16 s  static tracks 1 (nearest 0.69 m), dynamic 1, align q 0.38
-   71.42 s  obstacle passed, back to the global path
-   98.19 s  static tracks 2 (nearest 0.88 m), dynamic 0, align q 0.28
-   99.06 s  obstacle idx 324-349: pass left offset +0.76 m, obstacle clearance 0.014 m (plan 0.080 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.33
-   99.06 s  dynamic track 43 (rival-sized): clearance -0.257 m at t+2.00 s -> stop
-   99.94 s  dynamic track 45 (rival-sized): clearance 0.127 m at t+1.75 s -> stop
-   99.94 s  map -> base_link is 0.82 s old, holding stop
-  100.47 s  obstacle passed, back to the global path
-  100.52 s  static tracks 2 (nearest 2.02 m), dynamic 1, align q 0.11
-  100.84 s  obstacle idx 361-391: pass right offset -0.56 m, obstacle clearance 0.396 m (plan 0.012 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-  101.27 s  map -> base_link is 0.55 s old, holding stop
-  101.87 s  dynamic track 50 (rival-sized): clearance 0.036 m at t+0.00 s -> follow
-  102.88 s  dynamic track 50 (rival-sized): clearance 0.133 m at t+2.00 s -> stop
-  102.88 s  map -> base_link is 0.77 s old, holding stop
-  103.06 s  static tracks 5 (nearest 1.45 m), dynamic 0, align q 0.25
-  104.18 s  map -> base_link is 0.68 s old, holding stop
-  104.46 s  obstacle passed, back to the global path
-  105.11 s  static tracks 4 (nearest 1.67 m), dynamic 1, align q 0.46
-  107.15 s  static tracks 4 (nearest 1.88 m), dynamic 0, align q 0.40
-  108.11 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-  109.20 s  static tracks 4 (nearest 2.23 m), dynamic 0, align q 0.39
-  111.25 s  static tracks 4 (nearest 2.69 m), dynamic 0, align q 0.38
-  113.11 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-  113.30 s  static tracks 4 (nearest 3.22 m), dynamic 0, align q 0.40
-  115.35 s  static tracks 4 (nearest 3.78 m), dynamic 0, align q 0.39
-  117.40 s  static tracks 4 (nearest 4.37 m), dynamic 0, align q 0.40
-  118.12 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-  119.45 s  static tracks 4 (nearest 4.98 m), dynamic 0, align q 0.39
-  121.50 s  static tracks 4 (nearest 5.59 m), dynamic 0, align q 0.40
-  123.12 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-  123.55 s  static tracks 4 (nearest 6.22 m), dynamic 0, align q 0.40
-  125.59 s  static tracks 3 (nearest 6.84 m), dynamic 0, align q 0.40
-  128.12 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-  133.13 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-  138.15 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-  143.23 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-  148.23 s  STUCK: no progress for 3.1 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-  153.26 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-  158.34 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-  163.35 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-  164.85 s  stalled: no movement for 60 s

Raw samples: `race_raw.csv` (1479 rows).
