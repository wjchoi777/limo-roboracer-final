# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q2

- date: 2026-11-06T12:41:50
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 0.80 m/s, a_lat <= 1.20 m/s2
- obstacle avoidance: on
- run time 159.96 s, laps **3** of 3 requested
- ended because: **completed 3 laps**

## self check

- ok: /scan 7.5 Hz, 720 beams, 240.0 deg span
- ok: /odom 839 messages
- ok: map -> base_link fresh (0.004 s), pose (0.01, -0.01, 0.01 rad)
- ok: map -> odom: 26 messages, single publisher
- ok: odom -> base_link: 839 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx 0.0437 yy 0.0326 aa 0.0260
- ok: wall clearance at the start pose 0.602 m
- ok: 0.430 m from the global path

## laps

| lap | time s | max abs lateral error m | mean abs lateral error m |
|---|---|---|---|
| 1 | 53.51 | 0.5366 | 0.0282 |
| 2 | 53.12 | 0.0796 | 0.0180 |
| 3 | 53.11 | 0.0832 | 0.0179 |

- whole run: max |lateral error| 0.5366 m, mean 0.0214 m

## localization error against ground truth

- 1596 samples from `/odom`
- position error mean **0.0521 m**, max **0.1764 m**
- heading error mean 0.0109 rad (0.63 deg), max 0.0620 rad (3.55 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 1249 frames, applied 13% of them, mean quality 0.144
  - correction magnitude: mean |dx| 0.0500 m, |dy| 0.0244 m, |dyaw| 0.02322 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06980 rad (4.00 deg)
- tracks created: 8; ghost-driven avoidance events: 0
- longest standstill 0.10 s, stuck recovery attempts 0
- rejoin recoveries: 0 triggered, 0 cleared, 0 handed over to reverse; departures past 0.6 m: 0
- reverse: allowed True, 0 manoeuvres, nearest obstacle at a reverse start n/a m
- scan callback max 163.7 ms, plan() max 81.4 ms, plan slowdown x1
- control timer: max period 0.152 s, p99 0.131 s, 1594 of 1631 ticks late; plan age max 0.189 s; tf age max 0.056 s
- simulator: worst real-time factor 0.952, slowest /amcl_pose interval 3249 ms, scan callback overruns 22
- /scan 7.8 Hz, 1276 messages
- `/odom` 40243 messages
- /limo_status 0 messages
- `map -> odom`: 1171 messages, 0 stamp regressions
- `odom -> base_link`: 38064 messages, 0 stamp regressions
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
-    1.50 s  rejoin recovery armed: first join at 0.089 m
-   12.22 s  static tracks 1 (nearest 2.78 m), dynamic 0, align q 0.03
-   14.26 s  static tracks 1 (nearest 1.33 m), dynamic 0, align q 0.05
-   16.32 s  static tracks 1 (nearest 2.32 m), dynamic 0, align q 0.17
-   18.37 s  static tracks 1 (nearest 3.83 m), dynamic 0, align q 0.25
-   20.43 s  static tracks 1 (nearest 5.09 m), dynamic 0, align q 0.11
-   21.12 s  obstacle idx 362-365: pass left offset +0.24 m, obstacle clearance 1.879 m (plan 0.350 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   21.50 s  obstacle passed, back to the global path
-   22.29 s  obstacle idx 362-366: pass left offset +0.16 m, obstacle clearance 0.013 m (plan 0.354 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.32
-   22.47 s  static tracks 2 (nearest 1.70 m), dynamic 0, align q 0.28
-   22.54 s  obstacle passed, back to the global path
-   24.52 s  static tracks 2 (nearest 0.49 m), dynamic 0, align q 0.35
-   26.58 s  static tracks 2 (nearest 1.71 m), dynamic 0, align q 0.20
-   28.62 s  static tracks 2 (nearest 3.09 m), dynamic 0, align q 0.12
-   30.66 s  static tracks 2 (nearest 4.15 m), dynamic 0, align q 0.07
-   32.71 s  static tracks 2 (nearest 5.05 m), dynamic 0, align q 0.14
-   34.77 s  static tracks 2 (nearest 5.74 m), dynamic 0, align q 0.21
-   36.82 s  static tracks 2 (nearest 7.00 m), dynamic 0, align q 0.04
-   38.85 s  static tracks 2 (nearest 8.16 m), dynamic 0, align q 0.12
-   40.90 s  static tracks 1 (nearest 8.71 m), dynamic 0, align q 0.03
-   42.96 s  static tracks 1 (nearest 8.97 m), dynamic 0, align q 0.27
-   45.00 s  static tracks 1 (nearest 8.88 m), dynamic 0, align q 0.09
-   47.05 s  static tracks 1 (nearest 9.10 m), dynamic 0, align q 0.12
-   49.10 s  static tracks 1 (nearest 9.88 m), dynamic 0, align q 0.05
-   53.51 s  lap 1: 53.51 s, max |lateral error| 0.537 m
-   65.62 s  static tracks 1 (nearest 2.71 m), dynamic 0, align q 0.10
-   67.66 s  static tracks 1 (nearest 1.35 m), dynamic 0, align q 0.33
-   69.72 s  static tracks 1 (nearest 2.60 m), dynamic 0, align q 0.17
-   71.77 s  static tracks 1 (nearest 4.16 m), dynamic 0, align q 0.01
-   73.81 s  static tracks 1 (nearest 5.78 m), dynamic 0, align q 0.24
-   74.91 s  obstacle idx 362-366: pass left offset +0.16 m, obstacle clearance 0.925 m (plan 0.330 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   75.05 s  obstacle passed, back to the global path
-   75.89 s  static tracks 2 (nearest 1.61 m), dynamic 0, align q 0.26
-   77.43 s  obstacle idx 362-366: pass left offset +0.16 m, obstacle clearance 0.197 m (plan 0.341 m), wall clearance 0.200 m, feasible=False [rollout], speed cap 0.59
-   77.57 s  obstacle passed, back to the global path
-   77.91 s  static tracks 2 (nearest 0.48 m), dynamic 0, align q 0.23
-   77.95 s  obstacle idx 363-366: pass left offset +0.16 m, obstacle clearance 0.212 m (plan 0.339 m), wall clearance 0.200 m, feasible=True [rollout], speed cap 0.61
-   78.16 s  obstacle passed, back to the global path
-   79.97 s  static tracks 2 (nearest 1.83 m), dynamic 0, align q 0.22
-   82.00 s  static tracks 2 (nearest 3.32 m), dynamic 0, align q 0.15
-   84.06 s  static tracks 2 (nearest 4.41 m), dynamic 0, align q 0.03
-   86.11 s  static tracks 2 (nearest 5.45 m), dynamic 0, align q 0.05
-   88.15 s  static tracks 2 (nearest 6.40 m), dynamic 0, align q 0.09
-   90.20 s  static tracks 2 (nearest 7.76 m), dynamic 0, align q 0.04
-   92.24 s  static tracks 2 (nearest 8.84 m), dynamic 0, align q 0.17
-   94.29 s  static tracks 1 (nearest 9.11 m), dynamic 0, align q 0.08
-   96.36 s  static tracks 1 (nearest 9.09 m), dynamic 0, align q 0.16
-   98.39 s  static tracks 1 (nearest 8.61 m), dynamic 0, align q 0.11
-  100.45 s  static tracks 1 (nearest 8.50 m), dynamic 0, align q 0.08
-  102.50 s  static tracks 1 (nearest 8.87 m), dynamic 0, align q 0.07
-  106.64 s  lap 2: 53.12 s, max |lateral error| 0.080 m
-  119.01 s  static tracks 1 (nearest 2.51 m), dynamic 0, align q 0.11
-  121.06 s  static tracks 1 (nearest 1.34 m), dynamic 0, align q 0.23
-  123.11 s  static tracks 1 (nearest 2.66 m), dynamic 0, align q 0.18
-  125.18 s  static tracks 1 (nearest 4.04 m), dynamic 0, align q 0.03
-  127.20 s  static tracks 1 (nearest 5.54 m), dynamic 0, align q 0.15
-  127.64 s  obstacle idx 361-365: pass left offset +0.20 m, obstacle clearance 1.818 m (plan 0.352 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-  128.05 s  obstacle passed, back to the global path
-  129.31 s  static tracks 2 (nearest 1.44 m), dynamic 0, align q 0.28
-  131.11 s  obstacle idx 364-367: pass left offset +0.16 m, obstacle clearance 0.196 m (plan 0.335 m), wall clearance 0.200 m, feasible=False [rollout], speed cap 0.59
-  131.22 s  obstacle passed, back to the global path
-  131.43 s  static tracks 2 (nearest 0.66 m), dynamic 0, align q 0.19
-  133.47 s  static tracks 2 (nearest 1.63 m), dynamic 0, align q 0.10
-  135.53 s  static tracks 2 (nearest 2.61 m), dynamic 0, align q 0.22
-  137.57 s  static tracks 2 (nearest 3.14 m), dynamic 0, align q 0.15
-  139.62 s  static tracks 2 (nearest 3.59 m), dynamic 0, align q 0.11
-  141.67 s  static tracks 2 (nearest 4.03 m), dynamic 0, align q 0.11
-  143.73 s  static tracks 2 (nearest 5.01 m), dynamic 0, align q 0.23
-  145.78 s  static tracks 2 (nearest 5.76 m), dynamic 0, align q 0.14
-  147.83 s  static tracks 1 (nearest 6.11 m), dynamic 0, align q 0.19
-  149.88 s  static tracks 1 (nearest 6.71 m), dynamic 0, align q 0.10
-  151.91 s  static tracks 1 (nearest 7.53 m), dynamic 0, align q 0.16
-  153.98 s  static tracks 1 (nearest 8.81 m), dynamic 0, align q 0.04
-  156.02 s  static tracks 1 (nearest 10.68 m), dynamic 0, align q 0.06
-  159.75 s  lap 3: 53.11 s, max |lateral error| 0.083 m

Raw samples: `race_raw.csv` (1596 rows).
