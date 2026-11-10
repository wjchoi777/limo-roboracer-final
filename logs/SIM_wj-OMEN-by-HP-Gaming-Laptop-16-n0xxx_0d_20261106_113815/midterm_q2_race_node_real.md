# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q2

- date: 2026-11-06T11:01:06
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 0.80 m/s, a_lat <= 1.20 m/s2
- obstacle avoidance: on
- run time 151.45 s, laps **0** of 3 requested
- ended because: **stalled: no movement for 60 s**

## self check

- ok: /scan 7.6 Hz, 720 beams, 240.0 deg span
- ok: /odom 864 messages
- ok: map -> base_link fresh (0.004 s), pose (0.01, -0.00, 0.02 rad)
- ok: map -> odom: 27 messages, single publisher
- ok: odom -> base_link: 864 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx 0.0472 yy 0.0355 aa 0.0255
- ok: wall clearance at the start pose 0.602 m
- ok: 0.435 m from the global path

## laps

- no lap completed

- whole run: max |lateral error| 1.4704 m, mean 0.7131 m

## localization error against ground truth

- 1402 samples from `/odom`
- position error mean **0.9964 m**, max **3.3807 m**
- heading error mean 0.7224 rad (41.39 deg), max 3.1401 rad (179.92 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 1115 frames, applied 33% of them, mean quality 0.233
  - correction magnitude: mean |dx| 0.1240 m, |dy| 0.0589 m, |dyaw| 0.04064 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06934 rad (3.97 deg)
- tracks created: 45; ghost-driven avoidance events: 2
- longest standstill 5.10 s, stuck recovery attempts 3
- rejoin recoveries: 8 triggered, 7 cleared; departures past 0.6 m: 2
- reverse: allowed True, 3 manoeuvres, nearest obstacle at a reverse start 0.135 m
- scan callback max 205.3 ms, plan() max 163.8 ms
  -   16.06 s  {'t': 16.057822227478027, 'event': 'reverse_start', 'held_s': 3.039794683456421, 'attempt': 1, 'rear_clear_m': 1.2127782529624525, 'source': 'trail'}
  -   19.07 s  {'t': 19.070516347885132, 'event': 'reverse_done', 'distance_m': 0.3671427655644424, 'attempt': 1}
  -   25.35 s  {'t': 25.346067667007446, 'event': 'reverse_start', 'held_s': 3.0348620414733887, 'attempt': 2, 'rear_clear_m': 1.1050000000000004, 'source': 'map'}
  -   27.66 s  {'t': 27.664963722229004, 'event': 'reverse_done', 'distance_m': 0.5063627458174448, 'attempt': 2}
  -   39.92 s  {'t': 39.92129588127136, 'event': 'reverse_start', 'held_s': 3.0041353702545166, 'attempt': 3, 'rear_clear_m': 1.1050000000000004, 'source': 'map'}
  -   42.92 s  {'t': 42.92221522331238, 'event': 'reverse_done', 'distance_m': 0.4145418008214396, 'attempt': 3}
- /scan 7.8 Hz, 1209 messages
- `/odom` 27183 messages
- /limo_status 0 messages
- `map -> odom`: 216 messages, 0 stamp regressions
- `odom -> base_link`: 25617 messages, 0 stamp regressions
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
-    1.51 s  rejoin recovery armed: first join at 0.115 m
-    3.16 s  static tracks 1 (nearest 2.77 m), dynamic 0, align q 0.20
-    3.18 s  obstacle idx 94-96: pass right offset -0.70 m, obstacle clearance 0.217 m (plan 0.213 m), wall clearance 0.050 m, feasible=True [rollout], speed cap 0.62
-    5.21 s  static tracks 1 (nearest 1.43 m), dynamic 0, align q 0.41
-    5.91 s  REJOIN: lateral error -0.352 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-    6.37 s  obstacle passed, back to the global path
-    6.49 s  dynamic track 1 (rival-sized): clearance 0.319 m at t+2.00 s -> follow
-    6.83 s  obstacle idx 95-97: pass left offset +0.56 m, obstacle clearance 0.002 m (plan 0.092 m), wall clearance 0.100 m, feasible=False [rollout], speed cap 0.30
-    7.39 s  static tracks 1 (nearest 0.76 m), dynamic 0, align q 0.27
-    7.78 s  obstacle passed, back to the global path
-    7.78 s  dynamic track 1 (rival-sized): clearance -0.233 m at t+2.00 s -> follow
-    7.98 s  obstacle idx 92-95: pass left offset +0.56 m, obstacle clearance 0.005 m (plan 0.107 m), wall clearance 0.100 m, feasible=False [rollout], speed cap 0.31
-    9.43 s  static tracks 1 (nearest 0.42 m), dynamic 0, align q 0.36
-    9.86 s  REJOIN: back on the path at -0.131 m after 3.9 s
-   11.49 s  static tracks 2 (nearest 0.32 m), dynamic 0, align q 0.74
-   11.64 s  REJOIN: lateral error 0.376 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   13.24 s  obstacle passed, back to the global path
-   13.32 s  obstacle idx 84-91: pass right offset -0.04 m, obstacle clearance 0.053 m (plan 0.358 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.38
-   13.44 s  obstacle passed, back to the global path
-   13.54 s  static tracks 2 (nearest 0.43 m), dynamic 3, align q 0.01
-   13.69 s  obstacle idx 84-100: pass right offset -0.64 m, obstacle clearance 0.115 m (plan 0.342 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.47
-   14.23 s  obstacle passed, back to the global path
-   14.31 s  obstacle idx 76-95: pass right offset -0.04 m, obstacle clearance 0.107 m (plan 0.347 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.46
-   14.31 s  map -> base_link is 0.54 s old, holding stop
-   14.68 s  dynamic track 1 (unknown): clearance 0.125 m at t+2.00 s -> stop
-   15.61 s  static tracks 7 (nearest 0.35 m), dynamic 0, align q 0.16
-   15.70 s  map -> base_link is 0.68 s old, holding stop
-   16.06 s  STUCK: no progress for 3.0 s, reversing 0.50 m steering right (attempt 1/3, 1.21 m clear behind from the trail)
-   16.64 s  dynamic track 1 (rival-sized): clearance 0.100 m at t+2.00 s -> stop
-   17.48 s  obstacle passed, back to the global path
-   17.64 s  static tracks 5 (nearest 0.53 m), dynamic 4, align q 0.20
-   17.75 s  obstacle idx 88-101: pass right offset -0.04 m, obstacle clearance 0.003 m (plan 0.019 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.30
-   17.75 s  dynamic track 11 (rival-sized): clearance -0.221 m at t+2.00 s -> stop
-   17.82 s  obstacle passed, back to the global path
-   18.01 s  obstacle idx 92-102: pass right offset -0.68 m, obstacle clearance 0.004 m (plan 0.035 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.31
-   19.07 s  reverse finished after 0.37 m, re-planning and restarting
-   19.43 s  map -> base_link is 0.52 s old, holding stop
-   19.68 s  static tracks 4 (nearest 0.66 m), dynamic 5, align q 0.21
-   20.53 s  dynamic track 11 (rival-sized): clearance 0.211 m at t+1.75 s -> slow
-   20.68 s  map -> base_link is 0.69 s old, holding stop
-   21.49 s  obstacle passed, back to the global path
-   21.49 s  dynamic track 11 (rival-sized): clearance 0.259 m at t+0.25 s -> follow
-   21.72 s  static tracks 4 (nearest 0.60 m), dynamic 1, align q 0.23
-   21.92 s  obstacle idx 92-110: pass right offset -0.44 m, obstacle clearance 0.004 m (plan 0.024 m), wall clearance 0.050 m, feasible=False [rollout], speed cap 0.31
-   22.02 s  obstacle passed, back to the global path
-   22.18 s  obstacle idx 86-111: pass left offset +0.36 m, obstacle clearance 0.002 m (plan 0.029 m), wall clearance 0.050 m, feasible=False [rollout], speed cap 0.30
-   22.27 s  obstacle passed, back to the global path
-   22.55 s  dynamic track 11 (rival-sized): clearance 0.103 m at t+1.75 s -> stop
-   23.79 s  static tracks 4 (nearest 0.78 m), dynamic 3, align q 0.14
-   23.82 s  obstacle idx 85-103: pass right offset -0.12 m, obstacle clearance 0.006 m (plan 0.269 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.31
-   24.32 s  obstacle passed, back to the global path
-   25.35 s  STUCK: no progress for 3.0 s, reversing 0.50 m steering right (attempt 2/3, 1.11 m clear behind from the map)
-   25.83 s  static tracks 4 (nearest 0.62 m), dynamic 0, align q 0.24
-   27.66 s  reverse finished after 0.51 m, re-planning and restarting
-   27.88 s  static tracks 4 (nearest 1.12 m), dynamic 1, align q 0.10
-   28.25 s  obstacle idx 85-92: pass left offset +0.28 m, obstacle clearance 0.252 m (plan 0.191 m), wall clearance 0.150 m, feasible=False [rollout], speed cap 0.67
-   28.31 s  obstacle passed, back to the global path
-   28.31 s  dynamic track 21 (obstacle-sized): clearance 0.325 m at t+0.00 s -> follow
-   29.32 s  REJOIN: back on the path at 0.138 m after 17.7 s
-   29.92 s  static tracks 4 (nearest 1.09 m), dynamic 1, align q 0.39
-   31.99 s  static tracks 4 (nearest 0.53 m), dynamic 0, align q 0.06
-   32.20 s  obstacle idx 99-105: pass left offset +0.00 m, obstacle clearance 0.328 m (plan 0.028 m), wall clearance 0.250 m, feasible=False [rollout], speed cap 0.78
-   32.20 s  obstacle idx 155-164: pass right offset -0.84 m, obstacle clearance 0.328 m (plan 0.309 m), wall clearance 0.250 m, feasible=True [rollout], speed cap 0.78
-   32.36 s  REJOIN: lateral error -1.470 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   32.72 s  REJOIN: back on the path at -0.075 m after 0.4 s
-   32.89 s  dynamic track 4 (obstacle-sized): clearance 0.348 m at t+0.00 s -> slow
-   32.89 s  map -> base_link is 0.51 s old, holding stop
-   33.45 s  obstacle passed, back to the global path
-   33.92 s  obstacle idx 105-111: pass left offset +0.04 m, obstacle clearance 0.316 m (plan 0.327 m), wall clearance 0.000 m, feasible=False [rollout], speed cap 0.76
-   34.02 s  static tracks 5 (nearest 2.67 m), dynamic 0, align q 0.34
-   34.66 s  obstacle passed, back to the global path
-   34.72 s  REJOIN: lateral error 0.423 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   36.07 s  static tracks 5 (nearest 2.91 m), dynamic 0, align q 0.70
-   38.12 s  static tracks 5 (nearest 3.66 m), dynamic 0, align q 0.60
-   39.92 s  STUCK: no progress for 3.0 s, reversing 0.50 m steering left (attempt 3/3, 1.11 m clear behind from the map)
-   40.18 s  static tracks 5 (nearest 4.42 m), dynamic 0, align q 0.56
-   42.22 s  static tracks 4 (nearest 5.10 m), dynamic 0, align q 0.65
-   42.92 s  reverse finished after 0.41 m, re-planning and restarting
-   44.28 s  static tracks 4 (nearest 5.21 m), dynamic 0, align q 0.52
-   46.33 s  static tracks 3 (nearest 5.00 m), dynamic 0, align q 0.37
-   48.38 s  static tracks 3 (nearest 4.77 m), dynamic 0, align q 0.30
-   50.42 s  static tracks 2 (nearest 4.66 m), dynamic 0, align q 0.31
-   50.93 s  REJOIN: back on the path at 0.143 m after 16.2 s
-   51.72 s  REJOIN: lateral error -0.430 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   52.47 s  static tracks 2 (nearest 5.09 m), dynamic 0, align q 0.42
-   54.52 s  static tracks 2 (nearest 4.67 m), dynamic 0, align q 0.25
-   56.57 s  static tracks 2 (nearest 3.94 m), dynamic 0, align q 0.23
-   58.53 s  REJOIN: back on the path at -0.125 m after 6.8 s
-   59.26 s  REJOIN: lateral error 0.420 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   63.03 s  REJOIN: back on the path at 0.134 m after 3.8 s
-   63.60 s  static tracks 1 (nearest 2.69 m), dynamic 0, align q 0.22
-   63.64 s  obstacle idx 95-97: pass right offset -0.72 m, obstacle clearance 0.132 m (plan 0.135 m), wall clearance 0.050 m, feasible=False [rollout], speed cap 0.49
-   65.65 s  static tracks 1 (nearest 1.35 m), dynamic 0, align q 0.55
-   66.23 s  REJOIN: lateral error -0.358 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   67.71 s  static tracks 1 (nearest 0.84 m), dynamic 0, align q 0.24
-   69.15 s  REJOIN: back on the path at -0.146 m after 2.9 s
-   69.76 s  static tracks 1 (nearest 0.31 m), dynamic 0, align q 0.14
-   71.11 s  REJOIN: lateral error 0.629 m past the 0.35 m trigger, forward recovery at 0.30 m/s
-   71.68 s  dynamic track 39 (unknown): clearance 0.328 m at t+0.25 s -> slow
-   71.88 s  static tracks 5 (nearest 0.63 m), dynamic 1, align q 0.29
-   72.22 s  map -> base_link is 0.55 s old, holding stop
-   73.27 s  map -> base_link is 0.58 s old, holding stop
-   73.60 s  dynamic track 38 (unknown): clearance -0.168 m at t+2.00 s -> stop
-   74.00 s  static tracks 5 (nearest 0.81 m), dynamic 2, align q 0.25
-   74.50 s  map -> base_link is 0.50 s old, holding stop
-   74.74 s  dynamic track 38 (obstacle-sized): clearance 0.167 m at t+2.00 s -> stop
-   75.28 s  STUCK: no progress for 3.0 s and 3 recovery attempts already used, not reversing again
-   75.82 s  dynamic track 38 (obstacle-sized): clearance 0.275 m at t+1.75 s -> follow
-   75.92 s  map -> base_link is 0.60 s old, holding stop
-   76.04 s  static tracks 5 (nearest 0.84 m), dynamic 1, align q 0.24
-   77.01 s  dynamic track 38 (obstacle-sized): clearance 0.324 m at t+2.00 s -> slow
-   77.12 s  map -> base_link is 0.52 s old, holding stop
-   77.99 s  dynamic track 38 (obstacle-sized): clearance 0.277 m at t+1.75 s -> slow
-   78.08 s  static tracks 5 (nearest 0.71 m), dynamic 1, align q 0.15
-   80.14 s  static tracks 6 (nearest 0.68 m), dynamic 0, align q 0.15
-   80.34 s  STUCK: no progress for 3.1 s and 3 recovery attempts already used, not reversing again
-   81.13 s  map -> base_link is 0.55 s old, holding stop
-   82.26 s  static tracks 6 (nearest 0.71 m), dynamic 0, align q 0.16
-   82.42 s  map -> base_link is 0.60 s old, holding stop
- ... 56 more

Raw samples: `race_raw.csv` (1402 rows).
