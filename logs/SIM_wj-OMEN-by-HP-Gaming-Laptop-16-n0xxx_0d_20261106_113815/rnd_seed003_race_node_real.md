# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q2

- date: 2026-11-06T11:33:01
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 0.80 m/s, a_lat <= 1.20 m/s2
- obstacle avoidance: on
- run time 168.04 s, laps **3** of 3 requested
- ended because: **completed 3 laps**

## self check

- ok: /scan 7.5 Hz, 720 beams, 240.0 deg span
- ok: /odom 791 messages
- ok: map -> base_link fresh (0.004 s), pose (-0.00, -0.01, 0.00 rad)
- ok: map -> odom: 32 messages, single publisher
- ok: odom -> base_link: 790 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx -0.0000 yy -0.0000 aa 0.0000
- ok: wall clearance at the start pose 0.602 m
- ok: 0.423 m from the global path

## laps

| lap | time s | max abs lateral error m | mean abs lateral error m |
|---|---|---|---|
| 1 | 55.53 | 0.5202 | 0.0452 |
| 2 | 55.73 | 0.3569 | 0.0360 |
| 3 | 56.63 | 0.3945 | 0.0366 |

- whole run: max |lateral error| 0.5202 m, mean 0.0393 m

## localization error against ground truth

- 1677 samples from `/odom`
- position error mean **0.0554 m**, max **0.1794 m**
- heading error mean 0.0116 rad (0.67 deg), max 0.0842 rad (4.82 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 1311 frames, applied 13% of them, mean quality 0.144
  - correction magnitude: mean |dx| 0.0490 m, |dy| 0.0234 m, |dyaw| 0.02497 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06971 rad (3.99 deg)
- tracks created: 9; ghost-driven avoidance events: 7
- longest standstill 0.00 s, stuck recovery attempts 0
- rejoin recoveries: 3 triggered, 3 cleared; departures past 0.6 m: 0
- reverse: allowed True, 0 manoeuvres, nearest obstacle at a reverse start n/a m
- scan callback max 133.7 ms, plan() max 88.2 ms
- /scan 7.8 Hz, 1336 messages
- `/odom` 40879 messages
- /limo_status 0 messages
- `map -> odom`: 223 messages, 0 stamp regressions
- `odom -> base_link`: 38801 messages, 0 stamp regressions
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
-    1.40 s  rejoin recovery armed: first join at 0.124 m
-    9.79 s  static tracks 1 (nearest 2.79 m), dynamic 0, align q 0.11
-   11.84 s  static tracks 1 (nearest 1.30 m), dynamic 0, align q 0.12
-   40.65 s  static tracks 1 (nearest 2.82 m), dynamic 0, align q 0.08
-   40.67 s  obstacle idx 654-661: pass left offset +0.28 m, obstacle clearance 0.326 m (plan 0.343 m), wall clearance 0.300 m, feasible=True [rollout], speed cap 0.78
-   42.70 s  static tracks 1 (nearest 1.27 m), dynamic 0, align q 0.15
-   43.92 s  REJOIN: lateral error 0.350 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   44.75 s  static tracks 1 (nearest 0.57 m), dynamic 0, align q 0.41
-   45.72 s  REJOIN: back on the path at 0.128 m after 1.8 s
-   46.29 s  obstacle passed, back to the global path
-   46.29 s  dynamic track 2 (obstacle-sized): clearance 0.006 m at t+0.00 s -> follow
-   55.53 s  lap 1: 55.53 s, max |lateral error| 0.520 m
-   64.99 s  static tracks 1 (nearest 2.80 m), dynamic 0, align q 0.09
-   67.04 s  static tracks 1 (nearest 1.36 m), dynamic 0, align q 0.10
-   95.85 s  static tracks 1 (nearest 2.83 m), dynamic 0, align q 0.10
-   95.86 s  obstacle idx 653-661: pass left offset +0.28 m, obstacle clearance 0.339 m (plan 0.355 m), wall clearance 0.292 m, feasible=True [rollout], speed cap 0.80
-   97.90 s  static tracks 1 (nearest 1.28 m), dynamic 0, align q 0.10
-   99.20 s  REJOIN: lateral error 0.353 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   99.56 s  obstacle passed, back to the global path
-   99.56 s  dynamic track 4 (obstacle-sized): clearance -0.079 m at t+0.50 s -> follow
-   99.99 s  obstacle idx 657-664: pass left offset +0.44 m, obstacle clearance 0.183 m (plan 0.352 m), wall clearance 0.150 m, feasible=False [rollout], speed cap 0.57
-  100.07 s  obstacle passed, back to the global path
-  100.25 s  obstacle idx 656-664: pass left offset +0.44 m, obstacle clearance 0.140 m (plan 0.331 m), wall clearance 0.141 m, feasible=False [rollout], speed cap 0.51
-  100.33 s  static tracks 1 (nearest 0.56 m), dynamic 0, align q 0.37
-  100.46 s  obstacle passed, back to the global path
-  100.58 s  dynamic track 4 (obstacle-sized): clearance -0.171 m at t+2.00 s -> follow
-  101.01 s  obstacle idx 661-666: pass left offset +0.44 m, obstacle clearance 0.062 m (plan 0.354 m), wall clearance 0.150 m, feasible=False [rollout], speed cap 0.39
-  101.10 s  obstacle passed, back to the global path
-  101.25 s  REJOIN: back on the path at 0.142 m after 2.1 s
-  101.62 s  dynamic track 4 (obstacle-sized): clearance -0.092 m at t+0.00 s -> follow
-  111.26 s  lap 2: 55.73 s, max |lateral error| 0.357 m
-  120.69 s  static tracks 1 (nearest 2.85 m), dynamic 0, align q 0.26
-  122.74 s  static tracks 1 (nearest 1.33 m), dynamic 0, align q 0.10
-  151.56 s  static tracks 1 (nearest 2.78 m), dynamic 0, align q 0.02
-  151.58 s  obstacle idx 655-663: pass left offset +0.32 m, obstacle clearance 0.314 m (plan 0.327 m), wall clearance 0.250 m, feasible=True [rollout], speed cap 0.76
-  152.33 s  obstacle passed, back to the global path
-  152.33 s  dynamic track 7 (obstacle-sized): clearance 0.342 m at t+2.00 s -> slow
-  152.75 s  obstacle idx 654-663: pass left offset +0.44 m, obstacle clearance 0.226 m (plan 0.339 m), wall clearance 0.150 m, feasible=True [rollout], speed cap 0.63
-  153.60 s  static tracks 1 (nearest 1.28 m), dynamic 0, align q 0.27
-  154.18 s  REJOIN: lateral error 0.361 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-  154.38 s  obstacle passed, back to the global path
-  154.38 s  dynamic track 7 (obstacle-sized): clearance -0.226 m at t+2.00 s -> follow
-  154.93 s  obstacle idx 656-664: pass left offset +0.50 m, obstacle clearance 0.287 m (plan 0.317 m), wall clearance 0.100 m, feasible=True [rollout], speed cap 0.72
-  155.43 s  dynamic track 7 (obstacle-sized): clearance 0.244 m at t+1.75 s -> slow
-  155.64 s  static tracks 1 (nearest 0.66 m), dynamic 0, align q 0.44
-  155.78 s  obstacle passed, back to the global path
-  156.33 s  obstacle idx 658-667: pass left offset +0.40 m, obstacle clearance 0.031 m (plan 0.353 m), wall clearance 0.200 m, feasible=False [rollout], speed cap 0.35
-  156.47 s  dynamic track 7 (obstacle-sized): clearance 0.224 m at t+2.00 s -> follow
-  156.67 s  obstacle passed, back to the global path
-  156.84 s  obstacle idx 657-664: pass left offset +0.32 m, obstacle clearance 0.006 m (plan 0.338 m), wall clearance 0.250 m, feasible=False [rollout], speed cap 0.31
-  156.85 s  REJOIN: back on the path at 0.138 m after 2.7 s
-  157.63 s  dynamic track 7 (obstacle-sized): clearance 0.292 m at t+0.00 s -> slow
-  157.70 s  static tracks 1 (nearest 0.54 m), dynamic 1, align q 0.25
-  157.86 s  obstacle passed, back to the global path
-  157.99 s  obstacle idx 659-665: pass left offset +0.24 m, obstacle clearance 0.016 m (plan 0.321 m), wall clearance 0.350 m, feasible=False [rollout], speed cap 0.32
-  158.64 s  dynamic track 7 (obstacle-sized): clearance 0.174 m at t+0.00 s -> follow
-  158.77 s  obstacle passed, back to the global path
-  167.88 s  lap 3: 56.63 s, max |lateral error| 0.395 m

Raw samples: `race_raw.csv` (1677 rows).
