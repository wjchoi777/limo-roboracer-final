# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q1

- date: 2026-11-05T20:37:46
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 1.00 m/s, a_lat <= 1.40 m/s2
- obstacle avoidance: on
- run time 131.12 s, laps **3** of 3 requested
- ended because: **completed 3 laps**

## self check

- ok: /scan 7.8 Hz, 720 beams, 240.0 deg span
- ok: /odom 889 messages
- ok: map -> base_link fresh (0.004 s), pose (-0.00, -0.01, 0.00 rad)
- ok: map -> odom: 28 messages, single publisher
- ok: odom -> base_link: 889 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx -0.0000 yy -0.0000 aa 0.0000
- ok: wall clearance at the start pose 0.602 m
- ok: 0.423 m from the global path

## laps

| lap | time s | max abs lateral error m | mean abs lateral error m |
|---|---|---|---|
| 1 | 43.96 | 0.5279 | 0.0330 |
| 2 | 43.58 | 0.0777 | 0.0190 |
| 3 | 43.42 | 0.0812 | 0.0200 |

- whole run: max |lateral error| 0.5279 m, mean 0.0240 m

## localization error against ground truth

- 1308 samples from `/odom`
- position error mean **0.0469 m**, max **0.1436 m**
- heading error mean 0.0127 rad (0.72 deg), max 0.0510 rad (2.92 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 1023 frames, applied 16% of them, mean quality 0.155
  - correction magnitude: mean |dx| 0.0469 m, |dy| 0.0243 m, |dyaw| 0.02602 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06968 rad (3.99 deg)
- tracks created: 2; ghost-driven avoidance events: 0
- longest standstill 0.00 s, stuck recovery attempts 0
- /scan 7.8 Hz, 1051 messages
- `/odom` 32464 messages
- /limo_status 0 messages
- `map -> odom`: 140 messages, 0 stamp regressions
- `odom -> base_link`: 30827 messages, 0 stamp regressions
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
-   43.96 s  lap 1: 43.96 s, max |lateral error| 0.528 m
-   87.54 s  lap 2: 43.58 s, max |lateral error| 0.078 m
-  130.97 s  lap 3: 43.42 s, max |lateral error| 0.081 m

Raw samples: `race_raw.csv` (1308 rows).
