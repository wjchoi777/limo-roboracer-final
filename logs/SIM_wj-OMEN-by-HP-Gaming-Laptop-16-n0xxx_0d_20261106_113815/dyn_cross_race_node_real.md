# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q2

- date: 2026-11-06T11:10:31
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 0.80 m/s, a_lat <= 1.20 m/s2
- obstacle avoidance: on
- run time 185.13 s, laps **3** of 3 requested
- ended because: **completed 3 laps**

## self check

- ok: /scan 7.6 Hz, 720 beams, 240.0 deg span
- ok: /odom 788 messages
- ok: map -> base_link fresh (0.004 s), pose (0.01, -0.01, 0.01 rad)
- ok: map -> odom: 32 messages, single publisher
- ok: odom -> base_link: 788 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx 0.0434 yy 0.0304 aa 0.0260
- ok: wall clearance at the start pose 0.602 m
- ok: 0.427 m from the global path

## laps

| lap | time s | max abs lateral error m | mean abs lateral error m |
|---|---|---|---|
| 1 | 58.35 | 0.5292 | 0.0419 |
| 2 | 71.12 | 1.4411 | 0.1886 |
| 3 | 55.55 | 0.3495 | 0.0310 |

- whole run: max |lateral error| 1.4411 m, mean 0.0941 m

## localization error against ground truth

- 1835 samples from `/odom`
- position error mean **0.1018 m**, max **1.9135 m**
- heading error mean 0.0236 rad (1.35 deg), max 0.4711 rad (26.99 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 1436 frames, applied 18% of them, mean quality 0.167
  - correction magnitude: mean |dx| 0.0543 m, |dy| 0.0286 m, |dyaw| 0.02943 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06978 rad (4.00 deg)
- tracks created: 33; ghost-driven avoidance events: 2
- longest standstill 1.11 s, stuck recovery attempts 0
- rejoin recoveries: 2 triggered, 2 cleared; departures past 0.6 m: 0
- reverse: allowed True, 0 manoeuvres, nearest obstacle at a reverse start n/a m
- scan callback max 218.1 ms, plan() max 181.4 ms
- /scan 7.8 Hz, 1470 messages
- `/odom` 42893 messages
- /limo_status 0 messages
- `map -> odom`: 146 messages, 0 stamp regressions
- `odom -> base_link`: 40691 messages, 0 stamp regressions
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
-    1.51 s  rejoin recovery armed: first join at 0.127 m
-   15.08 s  static tracks 1 (nearest 2.81 m), dynamic 0, align q 0.05
-   15.10 s  obstacle idx 273-278: pass right offset -0.12 m, obstacle clearance 0.231 m (plan 0.227 m), wall clearance 0.269 m, feasible=True [rollout], speed cap 0.64
-   16.00 s  obstacle passed, back to the global path
-   16.89 s  dynamic track 1 (obstacle-sized): clearance 0.285 m at t+2.00 s -> follow
-   17.13 s  static tracks 1 (nearest 1.59 m), dynamic 1, align q 0.16
-   17.32 s  obstacle idx 274-284: pass right offset -0.32 m, obstacle clearance 0.001 m (plan 0.310 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.30
-   17.96 s  dynamic track 1 (obstacle-sized): clearance 0.349 m at t+2.00 s -> slow
-   19.17 s  static tracks 2 (nearest 0.60 m), dynamic 0, align q 0.28
-   19.69 s  obstacle passed, back to the global path
-   19.69 s  dynamic track 1 (obstacle-sized): clearance -0.018 m at t+0.50 s -> stop
-   20.36 s  obstacle idx 276-281: pass left offset +0.44 m, obstacle clearance 0.003 m (plan 0.353 m), wall clearance 0.100 m, feasible=False [rollout], speed cap 0.30
-   21.13 s  dynamic track 1 (obstacle-sized): clearance 0.307 m at t+0.00 s -> slow
-   21.22 s  static tracks 1 (nearest 1.45 m), dynamic 1, align q 0.11
-   21.40 s  obstacle passed, back to the global path
-   22.16 s  dynamic track 1 (obstacle-sized): clearance 0.315 m at t+0.00 s -> follow
-   23.06 s  obstacle idx 283-287: pass left offset +0.56 m, obstacle clearance 0.001 m (plan 0.335 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.30
-   23.18 s  dynamic track 1 (obstacle-sized): clearance 0.269 m at t+2.00 s -> slow
-   23.27 s  static tracks 1 (nearest 1.29 m), dynamic 1, align q 0.29
-   24.23 s  dynamic track 1 (obstacle-sized): clearance 0.327 m at t+0.00 s -> slow
-   24.45 s  obstacle passed, back to the global path
-   25.32 s  static tracks 1 (nearest 1.62 m), dynamic 0, align q 0.37
-   27.37 s  static tracks 1 (nearest 3.24 m), dynamic 0, align q 0.21
-   29.42 s  static tracks 1 (nearest 4.79 m), dynamic 0, align q 0.14
-   31.46 s  static tracks 1 (nearest 5.94 m), dynamic 0, align q 0.19
-   33.51 s  static tracks 1 (nearest 7.18 m), dynamic 0, align q 0.10
-   35.56 s  static tracks 1 (nearest 8.78 m), dynamic 0, align q 0.10
-   37.61 s  static tracks 1 (nearest 10.38 m), dynamic 0, align q 0.02
-   39.66 s  static tracks 1 (nearest 12.08 m), dynamic 0, align q 0.04
-   58.35 s  lap 1: 58.35 s, max |lateral error| 0.529 m
-   73.48 s  static tracks 1 (nearest 2.75 m), dynamic 0, align q 0.12
-   73.50 s  obstacle idx 274-276: pass left offset +0.44 m, obstacle clearance 0.357 m (plan 0.359 m), wall clearance 0.206 m, feasible=True [rollout], speed cap 0.80
-   74.91 s  obstacle passed, back to the global path
-   75.53 s  static tracks 1 (nearest 1.24 m), dynamic 0, align q 0.04
-   75.80 s  obstacle idx 275-278: pass left offset +0.16 m, obstacle clearance 0.298 m (plan 0.321 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.74
-   77.47 s  REJOIN: lateral error 0.396 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   77.58 s  static tracks 1 (nearest 0.37 m), dynamic 0, align q 0.38
-   77.70 s  obstacle passed, back to the global path
-   77.70 s  dynamic track 4 (obstacle-sized): clearance -0.117 m at t+0.00 s -> stop
-   78.36 s  obstacle idx 279-283: pass left offset +0.52 m, obstacle clearance 0.345 m (plan 0.322 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   78.74 s  obstacle passed, back to the global path
-   78.75 s  dynamic track 7 (obstacle-sized): clearance 0.257 m at t+0.00 s -> slow
-   79.61 s  static tracks 1 (nearest 0.10 m), dynamic 2, align q 0.19
-   80.02 s  obstacle idx 302-315: pass right offset -0.12 m, obstacle clearance 1.114 m (plan 0.218 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   80.28 s  obstacle passed, back to the global path
-   80.97 s  obstacle idx 297-318: pass right offset -0.28 m, obstacle clearance 0.609 m (plan 0.149 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   80.97 s  dynamic track 9 (rival-sized): clearance -0.021 m at t+2.00 s -> stop
-   81.67 s  static tracks 2 (nearest 1.24 m), dynamic 0, align q 0.16
-   82.05 s  obstacle passed, back to the global path
-   82.36 s  obstacle idx 311-318: pass right offset -0.12 m, obstacle clearance 0.999 m (plan 0.284 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   82.69 s  obstacle passed, back to the global path
-   83.00 s  obstacle idx 310-312: pass right offset -0.12 m, obstacle clearance 1.006 m (plan 0.325 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-   83.37 s  dynamic track 16 (obstacle-sized): clearance -0.090 m at t+0.00 s -> stop
-   83.73 s  static tracks 4 (nearest 0.63 m), dynamic 4, align q 0.12
-   84.46 s  dynamic track 14 (rival-sized): clearance -0.054 m at t+2.00 s -> stop
-   84.47 s  map -> base_link is 0.52 s old, holding stop
-   85.44 s  dynamic track 17 (rival-sized): clearance 0.286 m at t+1.25 s -> slow
-   85.64 s  map -> base_link is 0.57 s old, holding stop
-   85.89 s  static tracks 5 (nearest 1.09 m), dynamic 3, align q 0.15
-   86.56 s  dynamic track 22 (rival-sized): clearance 0.010 m at t+0.00 s -> stop
-   87.02 s  map -> base_link is 0.59 s old, holding stop
-   87.94 s  static tracks 4 (nearest 0.65 m), dynamic 2, align q 0.70
-   88.10 s  dynamic track 22 (obstacle-sized): clearance 0.323 m at t+0.00 s -> follow
-   88.89 s  REJOIN: back on the path at 0.126 m after 11.4 s
-   89.99 s  static tracks 4 (nearest 0.03 m), dynamic 0, align q 0.46
-   92.04 s  static tracks 4 (nearest 0.34 m), dynamic 0, align q 0.24
-   92.64 s  map -> base_link is 0.50 s old, holding stop
-   93.40 s  REJOIN: lateral error 0.373 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   94.09 s  static tracks 4 (nearest 0.74 m), dynamic 0, align q 0.57
-   94.60 s  obstacle passed, back to the global path
-   96.14 s  static tracks 4 (nearest 1.21 m), dynamic 0, align q 0.66
-   97.75 s  REJOIN: back on the path at 0.125 m after 4.4 s
-   98.19 s  static tracks 5 (nearest 1.37 m), dynamic 0, align q 0.31
-  100.24 s  static tracks 5 (nearest 2.34 m), dynamic 0, align q 0.18
-  102.30 s  static tracks 5 (nearest 3.85 m), dynamic 0, align q 0.18
-  104.35 s  static tracks 4 (nearest 5.53 m), dynamic 0, align q 0.09
-  106.39 s  static tracks 4 (nearest 6.93 m), dynamic 0, align q 0.09
-  108.44 s  static tracks 4 (nearest 8.08 m), dynamic 0, align q 0.01
-  110.49 s  static tracks 2 (nearest 10.03 m), dynamic 0, align q 0.17
-  112.54 s  static tracks 1 (nearest 16.04 m), dynamic 0, align q 0.10
-  114.59 s  static tracks 1 (nearest 17.58 m), dynamic 0, align q 0.22
-  116.64 s  static tracks 1 (nearest 17.45 m), dynamic 0, align q 0.18
-  118.68 s  static tracks 1 (nearest 16.69 m), dynamic 0, align q 0.30
-  120.74 s  static tracks 1 (nearest 15.38 m), dynamic 0, align q 0.05
-  122.79 s  static tracks 1 (nearest 14.24 m), dynamic 0, align q 0.03
-  129.47 s  lap 2: 71.12 s, max |lateral error| 1.441 m
-  144.69 s  static tracks 1 (nearest 2.75 m), dynamic 0, align q 0.08
-  144.84 s  obstacle idx 274-281: pass right offset -0.04 m, obstacle clearance 0.351 m (plan 0.339 m), wall clearance 0.304 m, feasible=True [rollout], speed cap 0.80
-  147.12 s  obstacle passed, back to the global path
-  147.25 s  dynamic track 30 (obstacle-sized): clearance -0.022 m at t+1.75 s -> stop
-  147.41 s  obstacle idx 273-285: pass left offset +0.64 m, obstacle clearance 0.006 m (plan 0.239 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.31
-  149.08 s  dynamic track 30 (obstacle-sized): clearance 0.331 m at t+0.25 s -> follow
-  149.33 s  obstacle passed, back to the global path
-  150.31 s  static tracks 1 (nearest 0.63 m), dynamic 0, align q 0.50
-  150.60 s  obstacle idx 284-296: pass left offset +0.40 m, obstacle clearance 0.024 m (plan 0.356 m), wall clearance 0.200 m, feasible=False [rollout], speed cap 0.33
-  150.83 s  obstacle passed, back to the global path
-  150.83 s  dynamic track 31 (obstacle-sized): clearance 0.216 m at t+0.75 s -> follow
-  185.02 s  lap 3: 55.55 s, max |lateral error| 0.350 m

Raw samples: `race_raw.csv` (1835 rows).
