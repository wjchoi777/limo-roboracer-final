# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q1

- date: 2026-11-06T11:57:11
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 1.00 m/s, a_lat <= 1.40 m/s2
- obstacle avoidance: on
- run time 131.21 s, laps **3** of 3 requested
- ended because: **completed 3 laps**

## self check

- ok: /scan 7.5 Hz, 720 beams, 240.0 deg span
- ok: /odom 839 messages
- ok: map -> base_link fresh (0.000 s), pose (-0.00, -0.01, 0.00 rad)
- ok: map -> odom: 26 messages, single publisher
- ok: odom -> base_link: 839 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx -0.0000 yy -0.0000 aa 0.0000
- ok: wall clearance at the start pose 0.602 m
- ok: 0.423 m from the global path

## laps

| lap | time s | max abs lateral error m | mean abs lateral error m |
|---|---|---|---|
| 1 | 43.92 | 0.5293 | 0.0321 |
| 2 | 43.62 | 0.0805 | 0.0197 |
| 3 | 43.52 | 0.0746 | 0.0202 |

- whole run: max |lateral error| 0.5293 m, mean 0.0240 m

## localization error against ground truth

- 1309 samples from `/odom`
- position error mean **0.0499 m**, max **0.1541 m**
- heading error mean 0.0121 rad (0.70 deg), max 0.0485 rad (2.78 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 1024 frames, applied 16% of them, mean quality 0.155
  - correction magnitude: mean |dx| 0.0513 m, |dy| 0.0252 m, |dyaw| 0.02590 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06968 rad (3.99 deg)
- tracks created: 3; ghost-driven avoidance events: 0
- longest standstill 0.10 s, stuck recovery attempts 0
- rejoin recoveries: 0 triggered, 0 cleared, 0 handed over to reverse; departures past 0.6 m: 0
- reverse: allowed True, 0 manoeuvres, nearest obstacle at a reverse start n/a m
- scan callback max 119.9 ms, plan() max 0.1 ms, plan slowdown x1
- control timer: max period 0.138 s, p99 0.126 s, 1326 of 1344 ticks late; plan age max 0.145 s; tf age max 0.056 s
- simulator: worst real-time factor 0.937, slowest /amcl_pose interval 3265 ms, scan callback overruns 0
- /scan 7.8 Hz, 1051 messages
- `/odom` 33243 messages
- /limo_status 0 messages
- `map -> odom`: 931 messages, 0 stamp regressions
- `odom -> base_link`: 31074 messages, 0 stamp regressions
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
-    1.33 s  rejoin recovery armed: first join at 0.073 m
-   43.92 s  lap 1: 43.92 s, max |lateral error| 0.529 m
-   87.54 s  lap 2: 43.62 s, max |lateral error| 0.081 m
-  131.05 s  lap 3: 43.52 s, max |lateral error| 0.075 m

Raw samples: `race_raw.csv` (1309 rows).
