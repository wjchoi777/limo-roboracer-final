# race_node_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx, mode q2

- date: 2026-11-05T21:47:52
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `sim_track`
- mode limits: v <= 0.80 m/s, a_lat <= 1.20 m/s2
- obstacle avoidance: on
- run time 181.14 s, laps **3** of 3 requested
- ended because: **completed 3 laps**

## self check

- ok: /scan 7.7 Hz, 720 beams, 240.0 deg span
- ok: /odom 839 messages
- ok: map -> base_link fresh (0.004 s), pose (-0.00, -0.01, 0.00 rad)
- ok: map -> odom: 27 messages, single publisher
- ok: odom -> base_link: 838 messages, single publisher
- ok: sim: motion_mode and battery checks skipped
- ok: localization covariance xx -0.0000 yy -0.0000 aa 0.0000
- ok: wall clearance at the start pose 0.602 m
- ok: 0.423 m from the global path

## laps

| lap | time s | max abs lateral error m | mean abs lateral error m |
|---|---|---|---|
| 1 | 58.33 | 0.5225 | 0.0331 |
| 2 | 65.03 | 0.5616 | 0.0536 |
| 3 | 57.63 | 0.3573 | 0.0275 |

- whole run: max |lateral error| 0.5616 m, mean 0.0382 m

## localization error against ground truth

- 1649 samples from `/odom`
- position error mean **0.0810 m**, max **0.6460 m**
- heading error mean 0.0331 rad (1.90 deg), max 0.8711 rad (49.91 deg)

## inputs

- body footprint 0.190 x 0.310 m (simulator model)
- scan-map alignment: 1309 frames, applied 21% of them, mean quality 0.171
  - correction magnitude: mean |dx| 0.0595 m, |dy| 0.0283 m, |dyaw| 0.02802 rad; max |dx| 0.1500 m, |dyaw| 0.08730 rad
  - mean yaw uncertainty used for the wall threshold: 0.06936 rad (3.97 deg)
- tracks created: 49; ghost-driven avoidance events: 0
- longest standstill 0.10 s, stuck recovery attempts 1
  -   71.14 s  {'t': 71.13715624809265, 'event': 'reverse_start', 'held_s': 3.006669521331787, 'attempt': 1, 'rear_clear_m': 0.9050000000000002}
  -   73.65 s  {'t': 73.64869165420532, 'event': 'reverse_done', 'distance_m': 0.41076491345332644, 'attempt': 1}
- /scan 7.8 Hz, 1441 messages
- `/odom` 36810 messages
- /limo_status 0 messages
- `map -> odom`: 164 messages, 0 stamp regressions
- `odom -> base_link`: 34947 messages, 0 stamp regressions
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
-    4.11 s  static tracks 1 (nearest 2.74 m), dynamic 0, align q 0.14
-    6.16 s  static tracks 1 (nearest 1.20 m), dynamic 0, align q 0.01
-    6.66 s  obstacle idx 102-109: pass left offset +0.04 m, obstacle clearance 0.257 m, wall clearance 0.250 m, feasible=True, speed cap 0.80
-    6.72 s  obstacle passed, back to the global path
-    7.05 s  obstacle idx 101-108: pass left offset +0.04 m, obstacle clearance 0.248 m, wall clearance 0.250 m, feasible=True, speed cap 0.80
-    7.43 s  obstacle passed, back to the global path
-    8.08 s  obstacle idx 108-111: pass left offset +0.04 m, obstacle clearance 0.232 m, wall clearance 0.250 m, feasible=True, speed cap 0.76
-    8.30 s  static tracks 1 (nearest 0.64 m), dynamic 0, align q 0.12
-    8.32 s  obstacle passed, back to the global path
-   10.38 s  static tracks 1 (nearest 2.82 m), dynamic 0, align q 0.19
-   12.43 s  static tracks 1 (nearest 5.00 m), dynamic 0, align q 0.18
-   14.48 s  static tracks 1 (nearest 7.02 m), dynamic 0, align q 0.03
-   16.53 s  static tracks 1 (nearest 7.49 m), dynamic 0, align q 0.21
-   18.58 s  static tracks 2 (nearest 2.42 m), dynamic 0, align q 0.11
-   20.01 s  obstacle idx 312-317: pass right offset -0.04 m, obstacle clearance 0.258 m, wall clearance 0.335 m, feasible=True, speed cap 0.80
-   20.06 s  obstacle passed, back to the global path
-   20.38 s  obstacle idx 311-317: pass right offset -0.04 m, obstacle clearance 0.257 m, wall clearance 0.335 m, feasible=True, speed cap 0.80
-   20.60 s  static tracks 2 (nearest 1.04 m), dynamic 0, align q 0.21
-   20.61 s  obstacle passed, back to the global path
-   21.29 s  obstacle idx 312-317: pass right offset -0.04 m, obstacle clearance 0.254 m, wall clearance 0.335 m, feasible=True, speed cap 0.80
-   21.89 s  obstacle passed, back to the global path
-   21.90 s  map -> base_link is 0.54 s old, holding stop
-   22.68 s  static tracks 1 (nearest 10.20 m), dynamic 1, align q 0.27
-   24.73 s  static tracks 1 (nearest 12.16 m), dynamic 0, align q 0.14
-   26.78 s  static tracks 1 (nearest 13.23 m), dynamic 0, align q 0.21
-   28.83 s  static tracks 1 (nearest 14.25 m), dynamic 0, align q 0.09
-   30.87 s  static tracks 1 (nearest 15.85 m), dynamic 0, align q 0.13
-   32.93 s  static tracks 2 (nearest 2.79 m), dynamic 0, align q 0.03
-   33.07 s  obstacle idx 524-530: pass left offset +0.04 m, obstacle clearance 0.232 m, wall clearance 0.224 m, feasible=True, speed cap 0.76
-   33.88 s  map -> base_link is 0.56 s old, holding stop
-   34.44 s  obstacle passed, back to the global path
-   34.71 s  obstacle idx 522-529: pass left offset +0.04 m, obstacle clearance 0.242 m, wall clearance 0.224 m, feasible=True, speed cap 0.78
-   34.92 s  static tracks 1 (nearest 1.69 m), dynamic 0, align q 0.35
-   35.48 s  obstacle passed, back to the global path
-   35.49 s  map -> base_link is 0.70 s old, holding stop
-   35.61 s  dynamic track 7 (unknown): clearance 0.303 m at t+0.50 s -> slow
-   35.89 s  obstacle idx 523-533: pass left offset +0.12 m, obstacle clearance 0.256 m, wall clearance 0.200 m, feasible=True, speed cap 0.80
-   35.93 s  obstacle passed, back to the global path
-   36.64 s  dynamic track 8 (obstacle-sized): clearance 0.111 m at t+2.00 s -> stop
-   37.15 s  static tracks 1 (nearest 0.82 m), dynamic 0, align q 0.22
-   37.29 s  obstacle idx 526-533: pass left offset +0.12 m, obstacle clearance 0.248 m, wall clearance 0.206 m, feasible=True, speed cap 0.80
-   38.07 s  map -> base_link is 0.54 s old, holding stop
-   38.37 s  obstacle passed, back to the global path
-   38.37 s  dynamic track 8 (obstacle-sized): clearance -0.101 m at t+2.00 s -> follow
-   39.46 s  dynamic track 8 (obstacle-sized): clearance 0.065 m at t+0.00 s -> follow
-   39.84 s  static tracks 1 (nearest 0.56 m), dynamic 0, align q 0.19
-   39.98 s  obstacle idx 530-533: pass left offset +0.12 m, obstacle clearance 0.238 m, wall clearance 0.206 m, feasible=True, speed cap 0.78
-   40.72 s  map -> base_link is 0.55 s old, holding stop
-   40.86 s  obstacle passed, back to the global path
-   41.89 s  static tracks 1 (nearest 1.53 m), dynamic 0, align q 0.21
-   43.93 s  static tracks 1 (nearest 3.07 m), dynamic 0, align q 0.07
-   45.98 s  static tracks 1 (nearest 3.93 m), dynamic 0, align q 0.19
-   48.04 s  static tracks 1 (nearest 4.65 m), dynamic 0, align q 0.04
-   50.08 s  static tracks 2 (nearest 2.10 m), dynamic 0, align q 0.07
-   52.13 s  static tracks 2 (nearest 0.77 m), dynamic 0, align q 0.28
-   52.77 s  dynamic track 9 (obstacle-sized): clearance 0.200 m at t+0.25 s -> follow
-   54.18 s  static tracks 1 (nearest 6.80 m), dynamic 1, align q 0.05
-   56.23 s  static tracks 1 (nearest 7.87 m), dynamic 0, align q 0.09
-   58.28 s  static tracks 1 (nearest 9.07 m), dynamic 0, align q 0.05
-   58.33 s  lap 1: 58.33 s, max |lateral error| 0.523 m
-   60.33 s  static tracks 1 (nearest 10.51 m), dynamic 0, align q 0.17
-   62.38 s  static tracks 2 (nearest 2.58 m), dynamic 0, align q 0.14
-   63.29 s  obstacle idx 101-111: pass left offset +0.04 m, obstacle clearance 0.248 m, wall clearance 0.430 m, feasible=True, speed cap 0.80
-   64.07 s  map -> base_link is 0.55 s old, holding stop
-   64.57 s  static tracks 4 (nearest 1.09 m), dynamic 0, align q 0.18
-   65.17 s  map -> base_link is 0.63 s old, holding stop
-   66.59 s  static tracks 3 (nearest 0.61 m), dynamic 0, align q 0.32
-   67.31 s  map -> base_link is 0.55 s old, holding stop
-   68.72 s  static tracks 3 (nearest 0.31 m), dynamic 0, align q 0.33
-   69.24 s  map -> base_link is 0.50 s old, holding stop
-   70.71 s  obstacle passed, back to the global path
-   70.83 s  static tracks 3 (nearest 0.35 m), dynamic 0, align q 0.47
-   71.14 s  STUCK: no progress for 3.0 s, reversing 0.40 m steering right (attempt 1/3, 0.91 m clear behind)
-   72.88 s  static tracks 3 (nearest 0.83 m), dynamic 0, align q 0.41
-   73.65 s  reverse finished after 0.41 m, re-planning and restarting
-   74.92 s  static tracks 4 (nearest 1.00 m), dynamic 0, align q 0.26
-   76.97 s  static tracks 4 (nearest 0.90 m), dynamic 0, align q 0.25
-   79.02 s  static tracks 4 (nearest 1.17 m), dynamic 0, align q 0.13
-   81.07 s  static tracks 4 (nearest 1.67 m), dynamic 0, align q 0.14
-   83.12 s  static tracks 4 (nearest 2.74 m), dynamic 0, align q 0.22
-   85.17 s  static tracks 6 (nearest 1.77 m), dynamic 0, align q 0.35
-   86.23 s  obstacle idx 312-318: pass right offset -0.04 m, obstacle clearance 0.257 m, wall clearance 0.335 m, feasible=True, speed cap 0.80
-   87.02 s  map -> base_link is 0.54 s old, holding stop
-   87.29 s  static tracks 6 (nearest 0.57 m), dynamic 0, align q 0.23
-   88.04 s  map -> base_link is 0.62 s old, holding stop
-   88.25 s  obstacle passed, back to the global path
-   89.40 s  static tracks 4 (nearest 1.62 m), dynamic 0, align q 0.20
-   91.45 s  static tracks 4 (nearest 2.68 m), dynamic 0, align q 0.10
-   93.50 s  static tracks 3 (nearest 3.75 m), dynamic 0, align q 0.15
-   95.54 s  static tracks 3 (nearest 5.11 m), dynamic 0, align q 0.27
-   97.60 s  static tracks 3 (nearest 6.67 m), dynamic 0, align q 0.12
-   98.76 s  obstacle idx 525-530: pass left offset +0.04 m, obstacle clearance 0.235 m, wall clearance 0.224 m, feasible=True, speed cap 0.77
-   99.70 s  map -> base_link is 0.70 s old, holding stop
-   99.90 s  static tracks 3 (nearest 1.78 m), dynamic 0, align q 0.00
-  100.99 s  map -> base_link is 0.72 s old, holding stop
-  102.12 s  map -> base_link is 0.52 s old, holding stop
-  102.21 s  static tracks 4 (nearest 0.48 m), dynamic 0, align q 0.18
-  103.23 s  map -> base_link is 0.66 s old, holding stop
-  103.76 s  obstacle passed, back to the global path
-  104.25 s  static tracks 4 (nearest 0.59 m), dynamic 0, align q 0.27
-  104.53 s  obstacle idx 527-534: pass left offset +0.08 m, obstacle clearance 0.222 m, wall clearance 0.224 m, feasible=True, speed cap 0.74
-  105.15 s  obstacle passed, back to the global path
-  105.16 s  map -> base_link is 0.54 s old, holding stop
-  106.30 s  static tracks 4 (nearest 2.12 m), dynamic 0, align q 0.23
-  108.35 s  static tracks 4 (nearest 4.23 m), dynamic 0, align q 0.05
-  110.40 s  static tracks 4 (nearest 4.35 m), dynamic 0, align q 0.12
-  112.45 s  static tracks 3 (nearest 3.85 m), dynamic 0, align q 0.12
-  114.50 s  static tracks 3 (nearest 2.04 m), dynamic 0, align q 0.14
-  116.55 s  static tracks 3 (nearest 0.74 m), dynamic 0, align q 0.09
-  116.93 s  dynamic track 25 (obstacle-sized): clearance 0.187 m at t+0.50 s -> follow
-  117.95 s  dynamic track 25 (obstacle-sized): clearance 0.255 m at t+0.00 s -> follow
-  118.60 s  static tracks 2 (nearest 1.58 m), dynamic 1, align q 0.13
-  120.64 s  static tracks 2 (nearest 1.35 m), dynamic 0, align q 0.04
-  122.70 s  static tracks 2 (nearest 1.82 m), dynamic 0, align q 0.31
-  123.36 s  lap 2: 65.03 s, max |lateral error| 0.562 m
-  124.74 s  static tracks 1 (nearest 12.65 m), dynamic 0, align q 0.21
-  126.79 s  static tracks 1 (nearest 13.85 m), dynamic 0, align q 0.06
-  128.84 s  static tracks 3 (nearest 1.54 m), dynamic 0, align q 0.02
-  130.27 s  obstacle idx 103-110: pass left offset +0.04 m, obstacle clearance 0.236 m, wall clearance 0.250 m, feasible=True, speed cap 0.77
- ... 52 more

Raw samples: `race_raw.csv` (1649 rows).
