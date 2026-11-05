# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q1

- date: 2026-11-05T19:46:04
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 1.00 m/s, a_lat <= 1.40 m/s2
- obstacle avoidance: on
- run time 131.27 s, laps **3** of 3 requested
- ended because: **completed 3 laps**

## self check

- ok: /scan 7.7 Hz, 720 beams, 240.0 deg span
- ok: /odom 864 messages
- ok: map -> base_link fresh (0.004 s), pose (-0.00, -0.01, 0.00 rad)
- ok: map -> odom: 27 messages, single publisher
- ok: odom -> base_link: 1110 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx -0.0000 yy -0.0000 aa 0.0000
- ok: wall clearance at the start pose 0.602 m
- ok: 0.423 m from the global path

## laps

| lap | time s | max abs lateral error m | mean abs lateral error m |
|---|---|---|---|
| 1 | 44.32 | 0.6245 | 0.0614 |
| 2 | 43.42 | 0.0804 | 0.0217 |
| 3 | 43.42 | 0.1806 | 0.0265 |

- whole run: max |lateral error| 0.6245 m, mean 0.0367 m

## localization error against ground truth

- 1310 samples from `/odom`
- position error mean **0.0491 m**, max **0.1474 m**
- heading error mean 0.0123 rad (0.71 deg), max 0.0547 rad (3.13 deg)

## inputs

- /scan 7.8 Hz, 1052 messages
- `/odom` 33640 messages
- /limo_status 0 messages
- `map -> odom`: 1051 messages, 0 stamp regressions
- `odom -> base_link`: 33886 messages, 0 stamp regressions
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
-    0.49 s  obstacle cells 11, nearest 2.57 m
-    0.49 s  obstacle on path idx 47-66: pass right, offset -0.01 m, feasible=True
-    0.49 s  obstacle on path idx 76-76: pass right, offset -0.03 m, feasible=True
-    0.74 s  obstacle passed, back to the global path
-    1.00 s  obstacle on path idx 47-85: pass left, offset +0.05 m, feasible=True
-    2.53 s  obstacle cells 46, nearest 0.89 m
-    4.07 s  obstacle passed, back to the global path
-    4.58 s  obstacle cells 15, nearest 1.10 m
-    6.63 s  obstacle cells 13, nearest 0.89 m
-   44.32 s  lap 1: 44.32 s, max |lateral error| 0.625 m
-   61.83 s  obstacle cells 12, nearest 2.94 m
-   61.83 s  obstacle on path idx 392-403: pass left, offset +0.07 m, feasible=True
-   63.87 s  obstacle cells 12, nearest 1.13 m
-   64.90 s  obstacle passed, back to the global path
-   87.74 s  lap 2: 43.42 s, max |lateral error| 0.080 m
-  105.11 s  obstacle cells 2, nearest 3.15 m
-  105.11 s  obstacle on path idx 395-395: pass right, offset -0.06 m, feasible=True
-  107.16 s  obstacle cells 35, nearest 1.13 m
-  108.69 s  obstacle passed, back to the global path
-  131.16 s  lap 3: 43.42 s, max |lateral error| 0.181 m
-  131.26 s  obstacle cells 1, nearest 3.74 m
-  131.26 s  obstacle on path idx 66-66: pass right, offset -0.11 m, feasible=True

Raw samples: `race_raw.csv` (1310 rows).
