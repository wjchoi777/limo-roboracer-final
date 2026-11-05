# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q1

- date: 2026-11-05T20:00:24
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 1.00 m/s, a_lat <= 1.40 m/s2
- obstacle avoidance: on
- run time 133.98 s, laps **3** of 3 requested
- ended because: **completed 3 laps**

## self check

- ok: /scan 7.8 Hz, 720 beams, 240.0 deg span
- ok: /odom 788 messages
- ok: map -> base_link fresh (0.016 s), pose (0.01, -0.03, 0.01 rad)
- ok: map -> odom: 65 messages, single publisher
- ok: odom -> base_link: 788 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: no /amcl_pose covariance available (Cartographer publishes none)
- ok: wall clearance at the start pose 0.602 m
- ok: 0.406 m from the global path

## laps

| lap | time s | max abs lateral error m | mean abs lateral error m |
|---|---|---|---|
| 1 | 46.63 | 0.5135 | 0.0763 |
| 2 | 43.62 | 0.2055 | 0.0221 |
| 3 | 43.62 | 0.1828 | 0.0209 |

- whole run: max |lateral error| 0.5135 m, mean 0.0406 m

## localization error against ground truth

- 1337 samples from `/odom`
- position error mean **0.0748 m**, max **0.1543 m**
- heading error mean 0.0221 rad (1.26 deg), max 0.1731 rad (9.92 deg)

## inputs

- /scan 7.8 Hz, 1070 messages
- `/odom` 34241 messages
- /limo_status 0 messages
- `map -> odom`: 2346 messages, 0 stamp regressions
- `odom -> base_link`: 34241 messages, 0 stamp regressions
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
-    0.37 s  obstacle cells 2, nearest 3.70 m
-    0.37 s  obstacle on path idx 67-67: pass right, offset -0.16 m, feasible=True
-    1.52 s  125 obstacle cells is over the 120 cell trust limit - the map or the pose must be off. Freezing the current offsets and capping speed at 0.35 m/s.
-    2.68 s  obstacle cells back under the trust limit (117), avoidance re-enabled
-    2.68 s  obstacle cells 117, nearest 0.57 m
-    4.21 s  121 obstacle cells is over the 120 cell trust limit - the map or the pose must be off. Freezing the current offsets and capping speed at 0.35 m/s.
-    6.01 s  obstacle cells back under the trust limit (96), avoidance re-enabled
-    6.01 s  obstacle cells 96, nearest 0.41 m
-    8.06 s  obstacle cells 120, nearest 0.87 m
-    9.08 s  obstacle passed, back to the global path
-   10.10 s  obstacle cells 27, nearest 1.03 m
-   12.16 s  obstacle cells 34, nearest 1.13 m
-   14.85 s  obstacle cells 1, nearest 2.25 m
-   14.85 s  obstacle on path idx 256-256: pass right, offset -0.04 m, feasible=True
-   16.90 s  obstacle cells 4, nearest 0.56 m
-   16.90 s  obstacle passed, back to the global path
-   17.02 s  obstacle on path idx 266-266: pass left, offset +0.12 m, feasible=True
-   17.15 s  obstacle passed, back to the global path
-   18.05 s  obstacle on path idx 356-356: pass right, offset -0.03 m, feasible=True
-   18.95 s  obstacle cells 6, nearest 1.47 m
-   20.10 s  obstacle passed, back to the global path
-   20.35 s  obstacle on path idx 394-394: pass right, offset -0.05 m, feasible=True
-   21.00 s  obstacle cells 57, nearest 2.56 m
-   23.05 s  obstacle cells 6, nearest 3.34 m
-   23.05 s  obstacle passed, back to the global path
-   25.09 s  obstacle cells 29, nearest 1.72 m
-   36.75 s  obstacle cells 1, nearest 3.94 m
-   38.80 s  obstacle cells 11, nearest 1.36 m
-   46.22 s  obstacle cells 10, nearest 2.30 m
-   46.22 s  obstacle on path idx 39-51: pass right, offset -0.14 m, feasible=True
-   46.63 s  lap 1: 46.63 s, max |lateral error| 0.514 m
-   48.27 s  obstacle cells 62, nearest 0.69 m
-   48.66 s  obstacle passed, back to the global path
-   58.26 s  obstacle cells 1, nearest 2.62 m
-   58.39 s  obstacle on path idx 256-261: pass right, offset -0.04 m, feasible=True
-   60.31 s  obstacle cells 4, nearest 0.66 m
-   60.44 s  obstacle passed, back to the global path
-   63.90 s  obstacle cells 7, nearest 3.23 m
-   63.90 s  obstacle on path idx 390-394: pass right, offset -0.05 m, feasible=True
-   65.94 s  obstacle cells 88, nearest 1.27 m
-   66.84 s  obstacle passed, back to the global path
-   67.48 s  obstacle on path idx 449-449: pass left, offset +0.14 m, feasible=True
-   67.99 s  obstacle cells 28, nearest 2.27 m
-   69.66 s  obstacle passed, back to the global path
-   81.44 s  obstacle cells 2, nearest 4.04 m
-   83.49 s  obstacle cells 3, nearest 2.06 m
-   89.89 s  obstacle cells 3, nearest 1.78 m
-   89.89 s  obstacle on path idx 57-59: pass right, offset -0.15 m, feasible=True
-   90.25 s  lap 2: 43.62 s, max |lateral error| 0.205 m
-   91.94 s  obstacle cells 21, nearest 1.33 m
-   92.20 s  obstacle passed, back to the global path
-  101.93 s  obstacle cells 2, nearest 2.35 m
-  103.98 s  obstacle cells 1, nearest 1.07 m
-  103.98 s  obstacle on path idx 266-266: pass left, offset +0.07 m, feasible=True
-  104.24 s  obstacle passed, back to the global path
-  107.44 s  obstacle cells 1, nearest 3.78 m
-  107.69 s  obstacle on path idx 395-398: pass left, offset +0.10 m, feasible=True
-  109.49 s  obstacle cells 99, nearest 1.26 m
-  110.38 s  obstacle passed, back to the global path
-  111.53 s  obstacle cells 13, nearest 2.56 m
-  124.21 s  obstacle cells 1, nearest 3.84 m
-  126.26 s  obstacle cells 2, nearest 2.95 m
-  133.43 s  obstacle cells 3, nearest 3.09 m
-  133.44 s  obstacle on path idx 59-62: pass right, offset -0.08 m, feasible=True
-  133.56 s  obstacle passed, back to the global path
-  133.87 s  lap 3: 43.62 s, max |lateral error| 0.183 m

Raw samples: `race_raw.csv` (1337 rows).
