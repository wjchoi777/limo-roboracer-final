# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q2

- date: 2026-11-05T19:54:22
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 0.80 m/s, a_lat <= 1.20 m/s2
- obstacle avoidance: on
- run time 159.98 s, laps **3** of 3 requested
- ended because: **completed 3 laps**

## self check

- ok: /scan 7.8 Hz, 720 beams, 240.0 deg span
- ok: /odom 888 messages
- ok: map -> base_link fresh (0.004 s), pose (-0.00, -0.01, 0.00 rad)
- ok: map -> odom: 28 messages, single publisher
- ok: odom -> base_link: 888 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx -0.0000 yy -0.0000 aa 0.0000
- ok: wall clearance at the start pose 0.602 m
- ok: 0.423 m from the global path

## laps

| lap | time s | max abs lateral error m | mean abs lateral error m |
|---|---|---|---|
| 1 | 53.32 | 0.5233 | 0.0809 |
| 2 | 53.22 | 0.4622 | 0.0640 |
| 3 | 53.32 | 0.4878 | 0.0656 |

- whole run: max |lateral error| 0.5233 m, mean 0.0702 m

## localization error against ground truth

- 1597 samples from `/odom`
- position error mean **0.0521 m**, max **0.2075 m**
- heading error mean 0.0122 rad (0.70 deg), max 0.0563 rad (3.23 deg)

## inputs

- /scan 7.8 Hz, 1277 messages
- `/odom` 40841 messages
- /limo_status 0 messages
- `map -> odom`: 1276 messages, 0 stamp regressions
- `odom -> base_link`: 40841 messages, 0 stamp regressions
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
-    0.49 s  obstacle cells 8, nearest 2.62 m
-    0.49 s  obstacle on path idx 56-67: pass right, offset -0.06 m, feasible=True
-    2.54 s  obstacle cells 1, nearest 3.10 m
-    4.20 s  obstacle passed, back to the global path
-   21.87 s  obstacle cells 1, nearest 4.08 m
-   21.87 s  obstacle on path idx 408-408: pass left, offset +0.06 m, feasible=True
-   23.92 s  obstacle cells 35, nearest 1.82 m
-   25.97 s  obstacle cells 37, nearest 0.53 m
-   27.38 s  obstacle passed, back to the global path
-   28.02 s  obstacle cells 23, nearest 0.96 m
-   38.90 s  obstacle cells 1, nearest 3.63 m
-   38.90 s  obstacle on path idx 645-645: pass left, offset +0.05 m, feasible=True
-   40.95 s  obstacle cells 89, nearest 1.75 m
-   43.00 s  obstacle cells 76, nearest 0.30 m
-   44.03 s  obstacle passed, back to the global path
-   45.05 s  obstacle cells 17, nearest 1.25 m
-   53.32 s  lap 1: 53.32 s, max |lateral error| 0.523 m
-   75.02 s  obstacle cells 3, nearest 3.60 m
-   75.02 s  obstacle on path idx 395-399: pass right, offset -0.06 m, feasible=True
-   77.06 s  obstacle cells 44, nearest 1.86 m
-   79.11 s  obstacle cells 37, nearest 0.52 m
-   80.52 s  obstacle passed, back to the global path
-   81.16 s  obstacle cells 25, nearest 0.87 m
-   92.05 s  obstacle cells 1, nearest 3.65 m
-   92.17 s  obstacle on path idx 644-646: pass left, offset +0.34 m, feasible=True
-   94.09 s  obstacle cells 88, nearest 1.79 m
-   96.15 s  obstacle cells 75, nearest 0.29 m
-   97.17 s  obstacle passed, back to the global path
-   98.19 s  obstacle cells 19, nearest 1.25 m
-  106.55 s  lap 2: 53.22 s, max |lateral error| 0.462 m
-  128.03 s  obstacle cells 2, nearest 3.80 m
-  128.29 s  obstacle on path idx 392-398: pass left, offset +0.40 m, feasible=True
-  130.08 s  obstacle cells 32, nearest 1.94 m
-  132.13 s  obstacle cells 46, nearest 0.59 m
-  133.66 s  obstacle passed, back to the global path
-  134.18 s  obstacle cells 20, nearest 0.84 m
-  145.19 s  obstacle cells 2, nearest 3.75 m
-  145.19 s  obstacle on path idx 645-645: pass right, offset -0.10 m, feasible=True
-  147.24 s  obstacle cells 114, nearest 1.80 m
-  147.37 s  125 obstacle cells is over the 120 cell trust limit - the map or the pose must be off. Freezing the current offsets and capping speed at 0.35 m/s.
-  147.62 s  obstacle cells back under the trust limit (104), avoidance re-enabled
-  149.29 s  obstacle cells 60, nearest 0.37 m
-  150.44 s  obstacle passed, back to the global path
-  151.34 s  obstacle cells 23, nearest 1.12 m
-  159.87 s  lap 3: 53.32 s, max |lateral error| 0.488 m

Raw samples: `race_raw.csv` (1597 rows).
