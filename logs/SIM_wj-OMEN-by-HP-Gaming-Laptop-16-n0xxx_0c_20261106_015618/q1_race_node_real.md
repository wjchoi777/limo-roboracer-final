# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q1

- date: 2026-11-06T00:36:26
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 1.00 m/s, a_lat <= 1.40 m/s2
- obstacle avoidance: on
- run time 131.02 s, laps **3** of 3 requested
- ended because: **completed 3 laps**

## self check

- ok: /scan 7.6 Hz, 720 beams, 240.0 deg span
- ok: /odom 866 messages
- ok: map -> base_link fresh (0.004 s), pose (-0.00, -0.01, 0.00 rad)
- ok: map -> odom: 27 messages, single publisher
- ok: odom -> base_link: 866 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx -0.0000 yy -0.0000 aa 0.0000
- ok: wall clearance at the start pose 0.602 m
- ok: 0.423 m from the global path

## laps

| lap | time s | max abs lateral error m | mean abs lateral error m |
|---|---|---|---|
| 1 | 43.92 | 0.5294 | 0.0323 |
| 2 | 43.52 | 0.0761 | 0.0209 |
| 3 | 43.42 | 0.0853 | 0.0223 |

- whole run: max |lateral error| 0.5294 m, mean 0.0252 m

## localization error against ground truth

- 1307 samples from `/odom`
- position error mean **0.0501 m**, max **0.1668 m**
- heading error mean 0.0139 rad (0.80 deg), max 0.0571 rad (3.27 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 1022 frames, applied 18% of them, mean quality 0.153
  - correction magnitude: mean |dx| 0.0479 m, |dy| 0.0243 m, |dyaw| 0.02682 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06966 rad (3.99 deg)
- tracks created: 1; ghost-driven avoidance events: 0
- longest standstill 0.00 s, stuck recovery attempts 0
- /scan 7.8 Hz, 1050 messages
- `/odom` 32987 messages
- /limo_status 0 messages
- `map -> odom`: 253 messages, 0 stamp regressions
- `odom -> base_link`: 31351 messages, 0 stamp regressions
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
-   43.92 s  lap 1: 43.92 s, max |lateral error| 0.529 m
-   87.44 s  lap 2: 43.52 s, max |lateral error| 0.076 m
-  130.86 s  lap 3: 43.42 s, max |lateral error| 0.085 m

Raw samples: `race_raw.csv` (1307 rows).
