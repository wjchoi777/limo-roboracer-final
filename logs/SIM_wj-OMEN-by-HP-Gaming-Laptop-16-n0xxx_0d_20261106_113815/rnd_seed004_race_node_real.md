# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q2

- date: 2026-11-06T11:37:00
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 0.80 m/s, a_lat <= 1.20 m/s2
- obstacle avoidance: on
- run time 160.32 s, laps **3** of 3 requested
- ended because: **completed 3 laps**

## self check

- ok: /scan 7.7 Hz, 720 beams, 240.0 deg span
- ok: /odom 788 messages
- ok: map -> base_link fresh (0.004 s), pose (0.01, -0.01, 0.01 rad)
- ok: map -> odom: 25 messages, single publisher
- ok: odom -> base_link: 789 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx 0.0447 yy 0.0298 aa 0.0261
- ok: wall clearance at the start pose 0.602 m
- ok: 0.427 m from the global path

## laps

| lap | time s | max abs lateral error m | mean abs lateral error m |
|---|---|---|---|
| 1 | 53.43 | 0.5277 | 0.0290 |
| 2 | 53.52 | 0.0796 | 0.0175 |
| 3 | 53.26 | 0.0734 | 0.0180 |

- whole run: max |lateral error| 0.5277 m, mean 0.0215 m

## localization error against ground truth

- 1600 samples from `/odom`
- position error mean **0.0498 m**, max **0.1795 m**
- heading error mean 0.0116 rad (0.66 deg), max 0.0502 rad (2.88 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 1250 frames, applied 11% of them, mean quality 0.137
  - correction magnitude: mean |dx| 0.0475 m, |dy| 0.0239 m, |dyaw| 0.02280 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06979 rad (4.00 deg)
- tracks created: 9; ghost-driven avoidance events: 0
- longest standstill 0.00 s, stuck recovery attempts 0
- rejoin recoveries: 0 triggered, 0 cleared; departures past 0.6 m: 0
- reverse: allowed True, 0 manoeuvres, nearest obstacle at a reverse start n/a m
- scan callback max 80.6 ms, plan() max 32.2 ms
- /scan 7.8 Hz, 1276 messages
- `/odom` 39049 messages
- /limo_status 0 messages
- `map -> odom`: 124 messages, 0 stamp regressions
- `odom -> base_link`: 37099 messages, 0 stamp regressions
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
-    1.50 s  rejoin recovery armed: first join at 0.094 m
-   12.18 s  static tracks 1 (nearest 2.81 m), dynamic 0, align q 0.25
-   14.22 s  static tracks 1 (nearest 1.34 m), dynamic 0, align q 0.33
-   16.28 s  static tracks 1 (nearest 2.68 m), dynamic 0, align q 0.21
-   18.33 s  static tracks 1 (nearest 4.52 m), dynamic 0, align q 0.16
-   20.37 s  static tracks 1 (nearest 6.35 m), dynamic 0, align q 0.15
-   21.03 s  obstacle idx 362-366: pass left offset +0.24 m, obstacle clearance 1.878 m (plan 0.358 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   21.43 s  obstacle passed, back to the global path
-   21.54 s  obstacle idx 362-366: pass left offset +0.16 m, obstacle clearance 1.051 m (plan 0.348 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   22.20 s  obstacle passed, back to the global path
-   22.42 s  static tracks 2 (nearest 1.89 m), dynamic 0, align q 0.10
-   24.47 s  static tracks 2 (nearest 0.48 m), dynamic 0, align q 0.27
-   26.52 s  static tracks 2 (nearest 1.35 m), dynamic 0, align q 0.20
-   28.57 s  static tracks 2 (nearest 2.43 m), dynamic 0, align q 0.19
-   30.62 s  static tracks 2 (nearest 3.16 m), dynamic 0, align q 0.15
-   32.67 s  static tracks 2 (nearest 3.80 m), dynamic 0, align q 0.05
-   34.71 s  static tracks 2 (nearest 4.47 m), dynamic 0, align q 0.04
-   36.76 s  static tracks 2 (nearest 5.48 m), dynamic 0, align q 0.13
-   38.81 s  static tracks 2 (nearest 6.12 m), dynamic 0, align q 0.05
-   40.86 s  static tracks 1 (nearest 5.94 m), dynamic 0, align q 0.16
-   42.91 s  static tracks 1 (nearest 5.64 m), dynamic 0, align q 0.08
-   44.96 s  static tracks 1 (nearest 5.35 m), dynamic 0, align q 0.05
-   47.02 s  static tracks 1 (nearest 5.78 m), dynamic 0, align q 0.04
-   49.06 s  static tracks 1 (nearest 7.03 m), dynamic 0, align q 0.23
-   53.43 s  lap 1: 53.43 s, max |lateral error| 0.528 m
-   65.58 s  static tracks 1 (nearest 2.66 m), dynamic 0, align q 0.13
-   67.63 s  static tracks 1 (nearest 1.32 m), dynamic 0, align q 0.17
-   69.68 s  static tracks 1 (nearest 2.49 m), dynamic 0, align q 0.15
-   71.72 s  static tracks 1 (nearest 3.87 m), dynamic 0, align q 0.21
-   73.77 s  static tracks 1 (nearest 5.18 m), dynamic 0, align q 0.14
-   74.44 s  obstacle idx 363-366: pass left offset +0.16 m, obstacle clearance 1.695 m (plan 0.354 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   74.57 s  obstacle passed, back to the global path
-   74.82 s  obstacle idx 362-366: pass left offset +0.16 m, obstacle clearance 0.915 m (plan 0.355 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   75.82 s  static tracks 2 (nearest 1.87 m), dynamic 0, align q 0.24
-   75.86 s  obstacle passed, back to the global path
-   77.63 s  obstacle idx 362-366: pass left offset +0.16 m, obstacle clearance 0.194 m (plan 0.350 m), wall clearance 0.200 m, feasible=False [rollout], speed cap 0.58
-   77.76 s  obstacle passed, back to the global path
-   77.87 s  static tracks 2 (nearest 0.52 m), dynamic 0, align q 0.25
-   79.92 s  static tracks 2 (nearest 1.45 m), dynamic 0, align q 0.17
-   81.97 s  static tracks 2 (nearest 2.59 m), dynamic 0, align q 0.10
-   84.02 s  static tracks 2 (nearest 3.48 m), dynamic 0, align q 0.06
-   86.07 s  static tracks 2 (nearest 4.05 m), dynamic 0, align q 0.11
-   88.12 s  static tracks 2 (nearest 4.63 m), dynamic 0, align q 0.08
-   90.17 s  static tracks 2 (nearest 5.48 m), dynamic 0, align q 0.18
-   92.22 s  static tracks 2 (nearest 6.60 m), dynamic 0, align q 0.15
-   94.27 s  static tracks 1 (nearest 7.25 m), dynamic 0, align q 0.10
-   96.32 s  static tracks 1 (nearest 7.82 m), dynamic 0, align q 0.04
-   98.36 s  static tracks 1 (nearest 8.23 m), dynamic 0, align q 0.08
-  100.41 s  static tracks 1 (nearest 9.09 m), dynamic 0, align q 0.07
-  102.46 s  static tracks 1 (nearest 10.49 m), dynamic 0, align q 0.05
-  106.95 s  lap 2: 53.52 s, max |lateral error| 0.080 m
-  118.98 s  static tracks 1 (nearest 2.76 m), dynamic 0, align q 0.20
-  121.03 s  static tracks 1 (nearest 1.33 m), dynamic 0, align q 0.12
-  123.08 s  static tracks 1 (nearest 2.25 m), dynamic 0, align q 0.03
-  125.13 s  static tracks 1 (nearest 3.65 m), dynamic 0, align q 0.10
-  127.18 s  static tracks 1 (nearest 4.99 m), dynamic 0, align q 0.24
-  127.84 s  obstacle idx 362-366: pass left offset +0.16 m, obstacle clearance 1.860 m (plan 0.354 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-  128.10 s  obstacle passed, back to the global path
-  128.59 s  obstacle idx 362-366: pass left offset +0.16 m, obstacle clearance 0.368 m (plan 0.350 m), wall clearance 0.200 m, feasible=True [rollout], speed cap 0.80
-  128.74 s  obstacle passed, back to the global path
-  129.12 s  obstacle idx 362-366: pass left offset +0.20 m, obstacle clearance 0.018 m (plan 0.357 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.33
-  129.23 s  static tracks 2 (nearest 1.69 m), dynamic 0, align q 0.04
-  129.39 s  obstacle passed, back to the global path
-  130.90 s  obstacle idx 362-365: pass left offset +0.16 m, obstacle clearance 0.219 m (plan 0.358 m), wall clearance 0.200 m, feasible=True [rollout], speed cap 0.62
-  131.03 s  obstacle passed, back to the global path
-  131.27 s  static tracks 2 (nearest 0.47 m), dynamic 0, align q 0.21
-  131.41 s  obstacle idx 363-366: pass left offset +0.16 m, obstacle clearance 0.214 m (plan 0.348 m), wall clearance 0.200 m, feasible=True [rollout], speed cap 0.62
-  131.68 s  obstacle passed, back to the global path
-  133.32 s  static tracks 2 (nearest 1.69 m), dynamic 0, align q 0.26
-  135.37 s  static tracks 2 (nearest 2.95 m), dynamic 0, align q 0.15
-  137.42 s  static tracks 2 (nearest 4.01 m), dynamic 0, align q 0.12
-  139.47 s  static tracks 2 (nearest 4.75 m), dynamic 0, align q 0.02
-  141.52 s  static tracks 2 (nearest 5.54 m), dynamic 0, align q 0.09
-  143.57 s  static tracks 2 (nearest 6.70 m), dynamic 0, align q 0.16
-  145.61 s  static tracks 2 (nearest 7.77 m), dynamic 0, align q 0.18
-  147.66 s  static tracks 1 (nearest 8.10 m), dynamic 0, align q 0.03
-  149.72 s  static tracks 1 (nearest 8.20 m), dynamic 0, align q 0.12
-  151.76 s  static tracks 1 (nearest 8.02 m), dynamic 0, align q 0.03
-  153.81 s  static tracks 1 (nearest 8.23 m), dynamic 0, align q 0.11
-  155.86 s  static tracks 1 (nearest 9.06 m), dynamic 0, align q 0.17
-  160.22 s  lap 3: 53.26 s, max |lateral error| 0.073 m

Raw samples: `race_raw.csv` (1600 rows).
