# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q2

- date: 2026-11-05T21:25:07
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 0.80 m/s, a_lat <= 1.20 m/s2
- obstacle avoidance: on
- run time 66.88 s, laps **0** of 3 requested
- ended because: **stalled: no movement for 60 s**

## self check

- ok: /scan 7.5 Hz, 720 beams, 240.0 deg span
- ok: /odom 762 messages
- ok: map -> base_link fresh (0.004 s), pose (0.06, -0.01, -0.07 rad)
- ok: map -> odom: 31 messages, single publisher
- ok: odom -> base_link: 762 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx 0.0407 yy 0.0224 aa 0.0181
- ok: wall clearance at the start pose 0.566 m
- ok: 0.454 m from the global path

## laps

- no lap completed

- whole run: max |lateral error| 1.9261 m, mean 1.1150 m

## localization error against ground truth

- 596 samples from `/odom`
- position error mean **0.5269 m**, max **1.2952 m**
- heading error mean 1.3466 rad (77.15 deg), max 1.7986 rad (103.05 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 472 frames, applied 8% of them, mean quality 0.076
  - correction magnitude: mean |dx| 0.1142 m, |dy| 0.0580 m, |dyaw| 0.03463 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06980 rad (4.00 deg)
- tracks created: 26; ghost-driven avoidance events: 0
- longest standstill 0.90 s, stuck recovery attempts 0
- /scan 7.8 Hz, 543 messages
- `/odom` 13944 messages
- /limo_status 0 messages
- `map -> odom`: 73 messages, 0 stamp regressions
- `odom -> base_link`: 13368 messages, 0 stamp regressions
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
-    5.55 s  static tracks 1 (nearest 0.41 m), dynamic 0, align q 0.07
-    5.73 s  obstacle idx 66-73: pass right offset -0.36 m, obstacle clearance 0.258 m, wall clearance 0.269 m, feasible=True, speed cap 0.80
-    6.03 s  obstacle passed, back to the global path
-    6.03 s  dynamic track 4 (obstacle-sized): clearance 0.087 m at t+0.00 s -> stop
-    6.23 s  obstacle idx 65-68: pass right offset -0.44 m, obstacle clearance 0.233 m, wall clearance 0.250 m, feasible=True, speed cap 0.77
-    6.28 s  obstacle passed, back to the global path
-    7.61 s  static tracks 3 (nearest 0.65 m), dynamic 0, align q 0.04
-    7.95 s  obstacle idx 73-75: pass right offset -0.04 m, obstacle clearance 0.253 m, wall clearance 0.474 m, feasible=True, speed cap 0.80
-    8.68 s  map -> base_link is 0.59 s old, holding stop
-    9.71 s  STUCK: no progress for 3.1 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-    9.78 s  static tracks 4 (nearest 0.63 m), dynamic 0, align q 0.05
-   10.92 s  map -> base_link is 0.66 s old, holding stop
-   11.92 s  static tracks 5 (nearest 0.40 m), dynamic 0, align q 0.04
-   12.23 s  map -> base_link is 0.68 s old, holding stop
-   13.52 s  map -> base_link is 0.58 s old, holding stop
-   13.94 s  static tracks 5 (nearest 0.42 m), dynamic 0, align q 0.04
-   14.86 s  STUCK: no progress for 3.2 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-   15.53 s  map -> base_link is 0.80 s old, holding stop
-   16.55 s  static tracks 5 (nearest 0.65 m), dynamic 0, align q 0.04
-   17.38 s  map -> base_link is 0.88 s old, holding stop
-   18.49 s  map -> base_link is 0.61 s old, holding stop
-   18.61 s  static tracks 4 (nearest 0.61 m), dynamic 1, align q 0.03
-   19.78 s  map -> base_link is 0.63 s old, holding stop
-   20.25 s  STUCK: no progress for 4.6 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-   20.68 s  static tracks 6 (nearest 0.54 m), dynamic 0, align q 0.04
-   21.04 s  map -> base_link is 0.51 s old, holding stop
-   21.28 s  obstacle passed, back to the global path
-   22.72 s  static tracks 6 (nearest 0.48 m), dynamic 0, align q 0.06
-   24.77 s  static tracks 6 (nearest 0.41 m), dynamic 0, align q 0.04
-   25.32 s  STUCK: no progress for 3.1 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-   26.81 s  static tracks 6 (nearest 0.35 m), dynamic 0, align q 0.06
-   28.87 s  static tracks 7 (nearest 0.29 m), dynamic 0, align q 0.04
-   30.32 s  STUCK: no progress for 3.1 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-   30.92 s  static tracks 7 (nearest 0.24 m), dynamic 0, align q 0.06
-   31.81 s  dynamic track 18 (rival-sized): clearance 0.018 m at t+2.00 s -> stop
-   32.97 s  static tracks 4 (nearest 0.19 m), dynamic 0, align q 0.05
-   35.01 s  static tracks 3 (nearest 0.16 m), dynamic 0, align q 0.03
-   35.32 s  STUCK: no progress for 3.1 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-   37.06 s  static tracks 3 (nearest 0.16 m), dynamic 0, align q 0.04
-   39.11 s  static tracks 3 (nearest 0.19 m), dynamic 0, align q 0.05
-   40.32 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-   41.16 s  static tracks 3 (nearest 0.23 m), dynamic 0, align q 0.05
-   43.21 s  static tracks 3 (nearest 0.29 m), dynamic 0, align q 0.04
-   45.26 s  static tracks 2 (nearest 0.63 m), dynamic 0, align q 0.04
-   45.33 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-   47.31 s  static tracks 2 (nearest 0.60 m), dynamic 0, align q 0.04
-   49.36 s  static tracks 1 (nearest 1.45 m), dynamic 1, align q 0.05
-   50.33 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-   51.42 s  static tracks 2 (nearest 0.64 m), dynamic 0, align q 0.04
-   53.46 s  static tracks 2 (nearest 0.64 m), dynamic 0, align q 0.05
-   55.33 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-   55.51 s  static tracks 2 (nearest 0.61 m), dynamic 0, align q 0.05
-   57.55 s  static tracks 3 (nearest 0.65 m), dynamic 0, align q 0.04
-   59.60 s  static tracks 3 (nearest 0.62 m), dynamic 0, align q 0.04
-   60.38 s  STUCK: no progress for 3.0 s but only 0.00 m behind the car, under the 0.35 m needed to reverse
-   61.65 s  static tracks 3 (nearest 0.61 m), dynamic 0, align q 0.04
-   63.70 s  static tracks 3 (nearest 0.61 m), dynamic 0, align q 0.03
-   65.74 s  static tracks 3 (nearest 0.67 m), dynamic 0, align q 0.32
-   66.77 s  stalled: no movement for 60 s

Raw samples: `race_raw.csv` (596 rows).
