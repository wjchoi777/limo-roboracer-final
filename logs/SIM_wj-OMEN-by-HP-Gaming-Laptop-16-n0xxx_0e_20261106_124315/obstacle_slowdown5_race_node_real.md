# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q2

- date: 2026-11-06T12:03:47
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 0.80 m/s, a_lat <= 1.20 m/s2
- obstacle avoidance: on
- run time 317.86 s, laps **3** of 3 requested
- ended because: **completed 3 laps**

## self check

- ok: /scan 7.7 Hz, 720 beams, 240.0 deg span
- ok: /odom 840 messages
- ok: map -> base_link fresh (0.000 s), pose (-0.00, -0.01, 0.00 rad)
- ok: map -> odom: 27 messages, single publisher
- ok: odom -> base_link: 840 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx -0.0000 yy -0.0000 aa 0.0000
- ok: wall clearance at the start pose 0.602 m
- ok: 0.423 m from the global path

## laps

| lap | time s | max abs lateral error m | mean abs lateral error m |
|---|---|---|---|
| 1 | 67.42 | 0.5249 | 0.0884 |
| 2 | 139.05 | 0.6634 | 0.2218 |
| 3 | 111.24 | 0.8603 | 0.1911 |

- whole run: max |lateral error| 0.8603 m, mean 0.1836 m

## localization error against ground truth

- 3175 samples from `/odom`
- position error mean **0.0730 m**, max **0.3100 m**
- heading error mean 0.0240 rad (1.38 deg), max 0.6108 rad (35.00 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 1023 frames, applied 37% of them, mean quality 0.236
  - correction magnitude: mean |dx| 0.0886 m, |dy| 0.0649 m, |dyaw| 0.05052 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06876 rad (3.94 deg)
- tracks created: 714; ghost-driven avoidance events: 1
- longest standstill 4.80 s, stuck recovery attempts 2
- rejoin recoveries: 28 triggered, 26 cleared, 1 handed over to reverse; departures past 0.6 m: 1
- reverse: allowed True, 2 manoeuvres, nearest obstacle at a reverse start 0.004 m
- scan callback max 2543.4 ms, plan() max 2475.7 ms, plan slowdown x5
- control timer: max period 0.144 s, p99 0.127 s, 3197 of 3210 ticks late; plan age max 2.500 s; tf age max 0.116 s
- simulator: worst real-time factor 0.944, slowest /amcl_pose interval 3461 ms, scan callback overruns 468
  -   48.32 s  {'t': 48.31621241569519, 'event': 'reverse_start', 'held_s': 3.0015065670013428, 'attempt': 1, 'rear_clear_m': 1.1050000000000004, 'source': 'map'}
  -   51.32 s  {'t': 51.31591868400574, 'event': 'reverse_done', 'distance_m': 0.29433671356420404, 'attempt': 1}
  -  294.61 s  {'t': 294.61341977119446, 'event': 'reverse_start', 'held_s': 3.002549648284912, 'attempt': 2, 'rear_clear_m': 1.1050000000000004, 'source': 'map'}
  -  297.71 s  {'t': 297.7121036052704, 'event': 'reverse_done', 'distance_m': 0.4300696650033028, 'attempt': 2}
- /scan 3.3 Hz, 1050 messages
- `/odom` 80030 messages
- /limo_status 0 messages
- `map -> odom`: 2434 messages, 0 stamp regressions
- `odom -> base_link`: 78635 messages, 0 stamp regressions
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
-    1.50 s  rejoin recovery armed: first join at 0.087 m
-    9.76 s  static tracks 1 (nearest 2.80 m), dynamic 0, align q 0.12
-   11.14 s  dynamic track 2 (obstacle-sized): clearance 0.230 m at t+2.00 s -> follow
-   12.00 s  static tracks 1 (nearest 2.20 m), dynamic 1, align q 0.21
-   12.71 s  dynamic track 2 (obstacle-sized): clearance 0.317 m at t+1.00 s -> follow
-   13.76 s  obstacle idx 189-198: pass left offset +0.04 m, obstacle clearance 0.319 m (plan 0.356 m), wall clearance 0.206 m, feasible=True [rollout], speed cap 0.77
-   14.22 s  obstacle passed, back to the global path
-   14.22 s  dynamic track 2 (obstacle-sized): clearance 0.346 m at t+0.25 s -> slow
-   14.27 s  static tracks 1 (nearest 2.16 m), dynamic 1, align q 0.30
-   16.29 s  static tracks 1 (nearest 3.17 m), dynamic 0, align q 0.16
-   18.35 s  static tracks 1 (nearest 5.42 m), dynamic 0, align q 0.18
-   20.39 s  static tracks 1 (nearest 7.71 m), dynamic 0, align q 0.47
-   22.43 s  static tracks 1 (nearest 9.73 m), dynamic 0, align q 0.38
-   24.49 s  static tracks 1 (nearest 11.05 m), dynamic 0, align q 0.22
-   26.54 s  static tracks 1 (nearest 13.11 m), dynamic 0, align q 0.12
-   28.58 s  static tracks 1 (nearest 15.42 m), dynamic 0, align q 0.05
-   30.64 s  static tracks 1 (nearest 17.55 m), dynamic 0, align q 0.17
-   32.68 s  static tracks 1 (nearest 19.52 m), dynamic 0, align q 0.05
-   34.73 s  static tracks 1 (nearest 21.26 m), dynamic 0, align q 0.10
-   41.78 s  static tracks 1 (nearest 2.81 m), dynamic 0, align q 0.10
-   42.03 s  obstacle idx 654-662: pass left offset +0.28 m, obstacle clearance 0.335 m (plan 0.351 m), wall clearance 0.300 m, feasible=True [rollout], speed cap 0.79
-   42.70 s  obstacle passed, back to the global path
-   43.23 s  obstacle idx 655-663: pass left offset +0.24 m, obstacle clearance 0.329 m (plan 0.342 m), wall clearance 0.350 m, feasible=True [rollout], speed cap 0.78
-   43.23 s  dynamic track 7 (obstacle-sized): clearance 0.288 m at t+2.00 s -> slow
-   43.30 s  obstacle passed, back to the global path
-   43.60 s  obstacle idx 645-651: pass right offset -0.85 m, obstacle clearance 0.296 m (plan 0.748 m), wall clearance 0.158 m, feasible=True [rollout], speed cap 0.74
-   43.92 s  static tracks 1 (nearest 0.90 m), dynamic 2, align q 0.15
-   44.17 s  obstacle passed, back to the global path
-   44.73 s  obstacle idx 654-678: pass right offset -0.84 m, obstacle clearance 0.217 m (plan 0.192 m), wall clearance 0.071 m, feasible=False [rollout], speed cap 0.62
-   44.82 s  REJOIN: lateral error -0.354 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   46.09 s  static tracks 4 (nearest 0.97 m), dynamic 1, align q 0.21
-   48.22 s  REJOIN: forward recovery blocked for 1.6 s (no measured motion), handing over to the reverse recovery
-   48.32 s  STUCK: no progress for 3.0 s, reversing 0.50 m steering left (attempt 1/3, 1.11 m clear behind from the map)
-   48.50 s  static tracks 5 (nearest 0.43 m), dynamic 0, align q 0.21
-   50.53 s  static tracks 5 (nearest 0.52 m), dynamic 1, align q 0.22
-   51.32 s  reverse finished after 0.29 m, re-planning and restarting
-   51.32 s  REJOIN: lateral error -0.444 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   52.52 s  REJOIN: back on the path at -0.138 m after 1.2 s
-   52.80 s  static tracks 10 (nearest 0.61 m), dynamic 0, align q 0.21
-   54.22 s  REJOIN: lateral error 0.357 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   54.39 s  dynamic track 28 (rival-sized): clearance 0.246 m at t+0.00 s -> slow
-   54.93 s  static tracks 8 (nearest 1.05 m), dynamic 1, align q 0.13
-   55.28 s  dynamic track 24 (obstacle-sized): clearance 0.334 m at t+1.00 s -> slow
-   57.62 s  static tracks 9 (nearest 0.79 m), dynamic 0, align q 0.36
-   57.64 s  obstacle passed, back to the global path
-   57.72 s  REJOIN: back on the path at 0.137 m after 3.5 s
-   58.43 s  obstacle idx 668-717: pass right offset -0.80 m, obstacle clearance 0.112 m (plan 0.212 m), wall clearance 0.100 m, feasible=False [rollout], speed cap 0.46
-   59.58 s  obstacle passed, back to the global path
-   59.64 s  static tracks 13 (nearest 0.83 m), dynamic 0, align q 0.12
-   60.00 s  obstacle idx 699-727: pass left offset +0.36 m, obstacle clearance 0.035 m (plan 0.138 m), wall clearance 0.450 m, feasible=False [rollout], speed cap 0.35
-   60.08 s  obstacle passed, back to the global path
-   60.08 s  dynamic track 40 (rival-sized): clearance 0.139 m at t+0.25 s -> follow
-   60.54 s  obstacle idx 733-753: pass left offset +0.44 m, obstacle clearance 0.323 m (plan 0.327 m), wall clearance 0.350 m, feasible=True [rollout], speed cap 0.78
-   61.10 s  obstacle passed, back to the global path
-   61.66 s  static tracks 12 (nearest 1.38 m), dynamic 0, align q 0.26
-   62.84 s  obstacle idx 740-777: pass right offset -0.12 m, obstacle clearance 0.175 m (plan 0.292 m), wall clearance 0.658 m, feasible=False [rollout], speed cap 0.56
-   63.92 s  static tracks 14 (nearest 1.21 m), dynamic 0, align q 0.58
-   66.19 s  static tracks 20 (nearest 0.69 m), dynamic 1, align q 0.20
-   66.92 s  obstacle passed, back to the global path
-   67.42 s  lap 1: 67.42 s, max |lateral error| 0.525 m
-   67.75 s  obstacle idx 788-38: pass left offset +0.56 m, obstacle clearance 0.179 m (plan 0.028 m), wall clearance 0.050 m, feasible=False [rollout], speed cap 0.56
-   68.59 s  static tracks 17 (nearest 0.50 m), dynamic 3, align q 0.17
-   69.82 s  REJOIN: lateral error 0.357 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   70.60 s  static tracks 15 (nearest 0.33 m), dynamic 0, align q 0.14
-   72.32 s  REJOIN: back on the path at 0.144 m after 2.5 s
-   72.90 s  static tracks 18 (nearest 0.65 m), dynamic 0, align q 0.41
-   75.41 s  static tracks 19 (nearest 0.98 m), dynamic 0, align q 0.14
-   77.95 s  static tracks 14 (nearest 1.50 m), dynamic 0, align q 0.65
-   79.81 s  dynamic track 74 (obstacle-sized): clearance 0.225 m at t+2.00 s -> follow
-   80.19 s  static tracks 13 (nearest 1.67 m), dynamic 1, align q 0.49
-   82.58 s  static tracks 16 (nearest 1.00 m), dynamic 0, align q 0.27
-   83.53 s  REJOIN: lateral error -0.352 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   84.91 s  static tracks 15 (nearest 0.77 m), dynamic 1, align q 0.31
-   86.30 s  dynamic track 99 (obstacle-sized): clearance 0.304 m at t+0.50 s -> slow
-   87.37 s  static tracks 17 (nearest 0.18 m), dynamic 2, align q 0.01
-   87.43 s  REJOIN: back on the path at -0.137 m after 3.9 s
-   87.93 s  dynamic track 107 (obstacle-sized): clearance -0.036 m at t+1.25 s -> follow
-   90.53 s  static tracks 16 (nearest 0.71 m), dynamic 0, align q 0.31
-   92.74 s  static tracks 13 (nearest 1.14 m), dynamic 0, align q 0.24
-   93.13 s  REJOIN: lateral error -0.358 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   95.20 s  static tracks 14 (nearest 0.84 m), dynamic 1, align q 0.39
-   95.53 s  REJOIN: back on the path at -0.134 m after 2.4 s
-   96.07 s  dynamic track 94 (obstacle-sized): clearance 0.040 m at t+2.00 s -> stop
-   97.53 s  static tracks 14 (nearest 0.70 m), dynamic 0, align q 0.24
-   98.47 s  obstacle passed, back to the global path
-   99.08 s  obstacle idx 199-217: pass right offset -1.14 m, obstacle clearance 0.213 m (plan 0.299 m), wall clearance 0.050 m, feasible=True [rollout], speed cap 0.61
-   99.34 s  REJOIN: lateral error -0.374 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   99.74 s  static tracks 14 (nearest 0.61 m), dynamic 0, align q 0.15
-  101.98 s  static tracks 15 (nearest 1.34 m), dynamic 1, align q 0.05
-  103.24 s  REJOIN: back on the path at -0.145 m after 3.9 s
-  104.01 s  static tracks 15 (nearest 1.15 m), dynamic 0, align q 0.45
-  106.13 s  static tracks 16 (nearest 0.64 m), dynamic 4, align q 0.20
-  107.59 s  dynamic track 141 (obstacle-sized): clearance 0.222 m at t+0.00 s -> slow
-  108.28 s  static tracks 12 (nearest 1.65 m), dynamic 2, align q 0.14
-  109.44 s  dynamic track 136 (rival-sized): clearance -0.145 m at t+1.50 s -> stop
-  110.76 s  static tracks 12 (nearest 1.55 m), dynamic 0, align q 0.28
-  110.77 s  obstacle passed, back to the global path
-  111.68 s  obstacle idx 290-296: pass left offset +0.16 m, obstacle clearance 0.009 m (plan 0.221 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.31
-  113.28 s  static tracks 11 (nearest 0.73 m), dynamic 0, align q 0.31
-  115.38 s  static tracks 12 (nearest 0.67 m), dynamic 0, align q 0.25
-  116.64 s  REJOIN: lateral error 0.373 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-  116.99 s  dynamic track 182 (rival-sized): clearance -0.318 m at t+0.00 s -> follow
-  117.71 s  static tracks 11 (nearest 1.95 m), dynamic 2, align q 0.10
-  118.04 s  obstacle passed, back to the global path
-  118.04 s  dynamic track 182 (rival-sized): clearance -0.194 m at t+0.75 s -> follow
-  118.57 s  obstacle idx 350-356: pass right offset -0.97 m, obstacle clearance 0.620 m (plan 0.636 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.80
-  120.02 s  static tracks 13 (nearest 1.09 m), dynamic 0, align q 0.23
-  120.54 s  REJOIN: back on the path at 0.140 m after 3.9 s
-  121.44 s  REJOIN: lateral error -0.360 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-  122.49 s  static tracks 12 (nearest 0.87 m), dynamic 0, align q 0.32
-  124.49 s  static tracks 12 (nearest 0.10 m), dynamic 0, align q 0.07
-  126.20 s  obstacle passed, back to the global path
-  126.86 s  obstacle idx 347-396: pass left offset +0.16 m, obstacle clearance 0.055 m (plan 0.030 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.38
-  126.92 s  static tracks 13 (nearest 1.03 m), dynamic 0, align q 0.19
-  126.95 s  REJOIN: back on the path at -0.138 m after 5.5 s
-  129.30 s  static tracks 12 (nearest 0.62 m), dynamic 2, align q 0.19
-  130.78 s  obstacle passed, back to the global path
-  130.79 s  dynamic track 208 (obstacle-sized): clearance 0.263 m at t+1.00 s -> follow
-  130.95 s  REJOIN: lateral error -0.371 m past the 0.35 m trigger, forward recovery at 0.30 m/s
- ... 249 more

Raw samples: `race_raw.csv` (3175 rows).
