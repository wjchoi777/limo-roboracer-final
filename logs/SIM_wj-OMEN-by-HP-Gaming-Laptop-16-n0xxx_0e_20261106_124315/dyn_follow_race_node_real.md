# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q2

- date: 2026-11-06T12:18:13
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 0.80 m/s, a_lat <= 1.20 m/s2
- obstacle avoidance: on
- run time 252.16 s, laps **3** of 3 requested
- ended because: **completed 3 laps**

## self check

- ok: /scan 7.6 Hz, 720 beams, 240.0 deg span
- ok: /odom 838 messages
- ok: map -> base_link fresh (0.000 s), pose (-0.00, -0.01, 0.01 rad)
- ok: map -> odom: 26 messages, single publisher
- ok: odom -> base_link: 838 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx 0.0451 yy 0.0306 aa 0.0263
- ok: wall clearance at the start pose 0.602 m
- ok: 0.426 m from the global path

## laps

| lap | time s | max abs lateral error m | mean abs lateral error m |
|---|---|---|---|
| 1 | 53.43 | 0.5300 | 0.0284 |
| 2 | 88.27 | 0.6534 | 0.1595 |
| 3 | 110.27 | 0.5980 | 0.1913 |

- whole run: max |lateral error| 0.6534 m, mean 0.1457 m

## localization error against ground truth

- 2517 samples from `/odom`
- position error mean **0.0734 m**, max **0.3471 m**
- heading error mean 0.0194 rad (1.11 deg), max 0.3443 rad (19.73 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 1669 frames, applied 30% of them, mean quality 0.210
  - correction magnitude: mean |dx| 0.0716 m, |dy| 0.0564 m, |dyaw| 0.04420 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06905 rad (3.96 deg)
- tracks created: 412; ghost-driven avoidance events: 1
- longest standstill 0.10 s, stuck recovery attempts 0
- rejoin recoveries: 15 triggered, 15 cleared, 0 handed over to reverse; departures past 0.6 m: 0
- reverse: allowed True, 0 manoeuvres, nearest obstacle at a reverse start n/a m
- scan callback max 615.2 ms, plan() max 547.7 ms, plan slowdown x1
- control timer: max period 0.139 s, p99 0.127 s, 2537 of 2552 ticks late; plan age max 0.536 s; tf age max 0.328 s
- simulator: worst real-time factor 0.927, slowest /amcl_pose interval 3289 ms, scan callback overruns 450
- /scan 6.6 Hz, 1696 messages
- `/odom` 63310 messages
- /limo_status 0 messages
- `map -> odom`: 1894 messages, 0 stamp regressions
- `odom -> base_link`: 60769 messages, 0 stamp regressions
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
-    1.50 s  rejoin recovery armed: first join at 0.126 m
-   39.03 s  static tracks 1 (nearest 0.39 m), dynamic 0, align q 0.18
-   41.07 s  static tracks 1 (nearest 1.44 m), dynamic 0, align q 0.04
-   43.12 s  static tracks 1 (nearest 2.96 m), dynamic 0, align q 0.10
-   45.18 s  static tracks 1 (nearest 4.28 m), dynamic 0, align q 0.09
-   47.22 s  static tracks 1 (nearest 5.85 m), dynamic 0, align q 0.07
-   49.27 s  static tracks 1 (nearest 7.47 m), dynamic 0, align q 0.03
-   51.31 s  static tracks 1 (nearest 9.15 m), dynamic 0, align q 0.06
-   53.37 s  static tracks 1 (nearest 10.73 m), dynamic 0, align q 0.29
-   53.43 s  lap 1: 53.43 s, max |lateral error| 0.530 m
-   55.41 s  static tracks 1 (nearest 12.62 m), dynamic 0, align q 0.16
-   57.47 s  static tracks 1 (nearest 14.26 m), dynamic 0, align q 0.14
-   59.53 s  static tracks 1 (nearest 16.04 m), dynamic 0, align q 0.01
-   61.56 s  static tracks 1 (nearest 17.66 m), dynamic 0, align q 0.02
-   63.63 s  static tracks 1 (nearest 19.35 m), dynamic 0, align q 0.16
-   75.65 s  static tracks 1 (nearest 2.90 m), dynamic 0, align q 0.18
-   75.71 s  obstacle idx 393-396: pass right offset -0.53 m, obstacle clearance 2.156 m (plan 0.337 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   76.22 s  obstacle passed, back to the global path
-   76.40 s  obstacle idx 397-410: pass left offset +0.56 m, obstacle clearance 0.517 m (plan 0.138 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   76.47 s  obstacle passed, back to the global path
-   79.23 s  static tracks 1 (nearest 1.87 m), dynamic 1, align q 0.16
-   79.27 s  obstacle idx 422-425: pass left offset +0.40 m, obstacle clearance 0.638 m (plan 0.347 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   79.76 s  obstacle passed, back to the global path
-   79.76 s  dynamic track 12 (obstacle-sized): clearance 0.135 m at t+2.00 s -> follow
-   80.78 s  dynamic track 12 (obstacle-sized): clearance 0.094 m at t+2.00 s -> follow
-   81.80 s  dynamic track 10 (obstacle-sized): clearance -0.019 m at t+2.00 s -> follow
-   82.96 s  dynamic track 10 (obstacle-sized): clearance 0.158 m at t+2.00 s -> follow
-   83.98 s  dynamic track 10 (obstacle-sized): clearance 0.089 m at t+2.00 s -> follow
-   85.01 s  dynamic track 10 (obstacle-sized): clearance -0.108 m at t+2.00 s -> follow
-   86.02 s  dynamic track 10 (obstacle-sized): clearance 0.106 m at t+2.00 s -> follow
-   87.06 s  dynamic track 10 (obstacle-sized): clearance -0.100 m at t+1.75 s -> follow
-   88.09 s  dynamic track 10 (obstacle-sized): clearance -0.012 m at t+2.00 s -> follow
-   88.34 s  static tracks 1 (nearest 0.65 m), dynamic 1, align q 0.12
-   88.41 s  obstacle idx 491-499: pass right offset -0.52 m, obstacle clearance 0.004 m (plan 0.181 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.31
-   88.97 s  obstacle passed, back to the global path
-   89.12 s  dynamic track 10 (obstacle-sized): clearance -0.033 m at t+1.75 s -> follow
-   90.13 s  dynamic track 10 (obstacle-sized): clearance -0.029 m at t+2.00 s -> follow
-   90.88 s  static tracks 1 (nearest 0.67 m), dynamic 1, align q 0.15
-   90.93 s  obstacle idx 507-514: pass right offset -0.64 m, obstacle clearance 0.005 m (plan 0.291 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.31
-   91.03 s  obstacle passed, back to the global path
-   91.16 s  dynamic track 10 (obstacle-sized): clearance 0.112 m at t+1.75 s -> follow
-   92.19 s  dynamic track 15 (obstacle-sized): clearance -0.087 m at t+2.00 s -> follow
-   93.21 s  dynamic track 15 (obstacle-sized): clearance -0.013 m at t+0.00 s -> follow
-   94.22 s  dynamic track 15 (obstacle-sized): clearance 0.015 m at t+0.00 s -> follow
-   95.23 s  dynamic track 15 (obstacle-sized): clearance 0.042 m at t+0.00 s -> follow
-   96.02 s  static tracks 1 (nearest 0.36 m), dynamic 1, align q 0.07
-   96.07 s  obstacle idx 543-548: pass right offset -0.78 m, obstacle clearance 0.048 m (plan 0.680 m), wall clearance 0.200 m, feasible=False [rollout], speed cap 0.37
-   96.30 s  dynamic track 15 (obstacle-sized): clearance -0.150 m at t+1.75 s -> follow
-   98.18 s  static tracks 5 (nearest 0.43 m), dynamic 0, align q 0.65
-   98.26 s  REJOIN: lateral error -0.354 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-  100.20 s  static tracks 4 (nearest 0.86 m), dynamic 1, align q 0.21
-  101.66 s  dynamic track 28 (rival-sized): clearance 0.134 m at t+2.00 s -> stop
-  102.28 s  static tracks 6 (nearest 1.00 m), dynamic 2, align q 0.17
-  102.28 s  obstacle passed, back to the global path
-  102.81 s  obstacle idx 589-591: pass right offset -1.08 m, obstacle clearance 0.681 m (plan 0.210 m), wall clearance 0.100 m, feasible=False [rollout], speed cap 0.80
-  102.82 s  dynamic track 22 (obstacle-sized): clearance 0.130 m at t+2.00 s -> stop
-  104.01 s  dynamic track 28 (rival-sized): clearance -0.331 m at t+2.00 s -> stop
-  104.30 s  static tracks 6 (nearest 1.06 m), dynamic 4, align q 0.28
-  104.66 s  REJOIN: back on the path at -0.135 m after 6.4 s
-  105.83 s  obstacle passed, back to the global path
-  105.96 s  obstacle idx 599-601: pass left offset +0.04 m, obstacle clearance 0.343 m (plan 0.347 m), wall clearance 0.250 m, feasible=True [rollout], speed cap 0.80
-  106.07 s  obstacle passed, back to the global path
-  106.20 s  obstacle idx 584-604: pass right offset -1.08 m, obstacle clearance 0.012 m (plan 0.701 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.32
-  106.48 s  static tracks 5 (nearest 1.51 m), dynamic 3, align q 0.23
-  106.67 s  dynamic track 38 (rival-sized): clearance 0.220 m at t+2.00 s -> slow
-  106.74 s  obstacle passed, back to the global path
-  107.13 s  obstacle idx 590-612: pass right offset -0.84 m, obstacle clearance 0.077 m (plan 0.457 m), wall clearance 0.071 m, feasible=False [rollout], speed cap 0.41
-  107.87 s  REJOIN: lateral error -0.392 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-  108.21 s  dynamic track 38 (obstacle-sized): clearance 0.319 m at t+0.00 s -> follow
-  108.58 s  static tracks 5 (nearest 2.31 m), dynamic 4, align q 0.34
-  109.83 s  dynamic track 46 (obstacle-sized): clearance 0.042 m at t+2.00 s -> stop
-  110.66 s  static tracks 9 (nearest 0.99 m), dynamic 1, align q 0.24
-  111.55 s  dynamic track 48 (obstacle-sized): clearance 0.222 m at t+2.00 s -> slow
-  112.27 s  REJOIN: back on the path at -0.145 m after 4.4 s
-  112.61 s  dynamic track 48 (rival-sized): clearance 0.310 m at t+1.50 s -> slow
-  112.65 s  static tracks 10 (nearest 0.97 m), dynamic 3, align q 0.59
-  113.87 s  dynamic track 60 (obstacle-sized): clearance 0.264 m at t+1.75 s -> slow
-  114.82 s  static tracks 11 (nearest 0.60 m), dynamic 5, align q 0.19
-  115.03 s  dynamic track 46 (obstacle-sized): clearance 0.244 m at t+0.00 s -> slow
-  116.85 s  static tracks 11 (nearest 0.93 m), dynamic 3, align q 0.48
-  117.05 s  dynamic track 65 (rival-sized): clearance 0.281 m at t+2.00 s -> follow
-  117.47 s  REJOIN: lateral error -0.406 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-  118.27 s  obstacle passed, back to the global path
-  118.41 s  obstacle idx 646-688: pass left offset +0.28 m, obstacle clearance 0.231 m (plan 0.243 m), wall clearance 0.200 m, feasible=True [rollout], speed cap 0.64
-  118.41 s  dynamic track 65 (rival-sized): clearance 0.272 m at t+0.00 s -> slow
-  118.96 s  static tracks 11 (nearest 1.07 m), dynamic 2, align q 0.15
-  119.54 s  dynamic track 74 (rival-sized): clearance 0.309 m at t+2.00 s -> follow
-  120.45 s  obstacle passed, back to the global path
-  120.60 s  obstacle idx 668-709: pass left offset +0.62 m, obstacle clearance 0.189 m (plan 0.287 m), wall clearance 0.050 m, feasible=False [rollout], speed cap 0.58
-  121.12 s  static tracks 15 (nearest 0.91 m), dynamic 1, align q 0.46
-  122.07 s  REJOIN: back on the path at -0.132 m after 4.6 s
-  122.65 s  dynamic track 77 (rival-sized): clearance 0.244 m at t+2.00 s -> slow
-  122.93 s  obstacle passed, back to the global path
-  122.99 s  REJOIN: lateral error 0.379 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-  123.15 s  static tracks 13 (nearest 1.49 m), dynamic 4, align q 0.29
-  123.80 s  obstacle idx 665-706: pass right offset -0.80 m, obstacle clearance 0.003 m (plan 0.445 m), wall clearance 0.100 m, feasible=False [rollout], speed cap 0.30
-  123.80 s  dynamic track 74 (obstacle-sized): clearance -0.024 m at t+0.00 s -> stop
-  125.02 s  dynamic track 87 (rival-sized): clearance 0.291 m at t+0.75 s -> slow
-  125.30 s  static tracks 16 (nearest 1.57 m), dynamic 1, align q 0.38
-  126.58 s  REJOIN: back on the path at 0.124 m after 3.6 s
-  126.58 s  dynamic track 92 (rival-sized): clearance -0.095 m at t+1.25 s -> stop
-  127.35 s  static tracks 14 (nearest 1.77 m), dynamic 3, align q 0.23
-  128.04 s  dynamic track 92 (rival-sized): clearance 0.336 m at t+0.00 s -> follow
-  128.28 s  REJOIN: lateral error -0.358 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-  129.53 s  static tracks 14 (nearest 1.09 m), dynamic 0, align q 0.11
-  129.94 s  dynamic track 98 (rival-sized): clearance -0.097 m at t+1.25 s -> stop
-  130.36 s  obstacle passed, back to the global path
-  130.65 s  obstacle idx 707-744: pass left offset +0.72 m, obstacle clearance 0.005 m (plan 0.020 m), wall clearance 0.100 m, feasible=False [rollout], speed cap 0.31
-  131.08 s  REJOIN: back on the path at -0.143 m after 2.8 s
-  131.42 s  dynamic track 100 (rival-sized): clearance 0.300 m at t+2.00 s -> follow
-  131.68 s  static tracks 16 (nearest 0.82 m), dynamic 1, align q 0.22
-  132.28 s  REJOIN: lateral error 0.364 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-  132.34 s  dynamic track 100 (rival-sized): clearance -0.086 m at t+0.50 s -> stop
-  132.50 s  obstacle passed, back to the global path
-  132.88 s  obstacle idx 745-762: pass right offset -0.12 m, obstacle clearance 0.355 m (plan 0.340 m), wall clearance 0.354 m, feasible=True [rollout], speed cap 0.80
-  133.54 s  dynamic track 108 (rival-sized): clearance -0.068 m at t+1.50 s -> stop
-  133.83 s  static tracks 14 (nearest 0.80 m), dynamic 2, align q 0.08
-  134.55 s  obstacle passed, back to the global path
-  135.00 s  obstacle idx 731-764: pass right offset -0.12 m, obstacle clearance 0.057 m (plan 0.355 m), wall clearance 0.447 m, feasible=False [rollout], speed cap 0.38
- ... 194 more

Raw samples: `race_raw.csv` (2517 rows).
