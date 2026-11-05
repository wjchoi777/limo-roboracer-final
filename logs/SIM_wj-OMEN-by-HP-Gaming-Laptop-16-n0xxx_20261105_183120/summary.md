# ackermann_test - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx (floor)

- date: 2026-11-05T18:31:20
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim mode: True, speed cap: 0.30 m/s, elapsed: 185.8 s
- motion_mode: None (Ackermann expected 1)
- message counts: {"/odom": 19708, "/odom/filtered": 0, "/imu": 8329, "/limo_status": 0}

## missing

- **missing** `/imu` - no message within 5s
- **missing** `/odom/filtered` - no message in the startup window

## a) straight-line speed tracking

| v_cmd | v_odom | ratio | rise to 63% | odom distance | samples |
|---|---|---|---|---|---|
| +0.10 | 0.100 | 1.000 | 0.183 s | 0.399 m | 99 |
| +0.20 | 0.041 | 0.203 | 0.161 s | 0.452 m | 100 |
| +0.30 | 0.020 | 0.065 | n/a s | 0.214 m | 99 |

## b) commanded vs realized curvature

| v_cmd | side | kappa_cmd | kappa_odom | kappa_imu | ratio (odom) |
|---|---|---|---|---|---|
| 0.20 | left | 0.20 | n/a | n/a | n/a |
| 0.20 | left | 0.60 | n/a | n/a | n/a |
| 0.20 | left | 1.00 | n/a | n/a | n/a |
| 0.20 | left | 1.40 | n/a | n/a | n/a |
| 0.20 | left | 1.80 | n/a | n/a | n/a |
| 0.20 | left | 2.20 | n/a | n/a | n/a |
| 0.20 | right | 0.20 | n/a | n/a | n/a |
| 0.20 | right | 0.60 | n/a | n/a | n/a |
| 0.20 | right | 1.00 | n/a | n/a | n/a |
| 0.20 | right | 1.40 | n/a | n/a | n/a |
| 0.20 | right | 1.80 | n/a | n/a | n/a |
| 0.20 | right | 2.20 | n/a | n/a | n/a |
| 0.30 | left | 0.20 | n/a | n/a | n/a |
| 0.30 | left | 0.60 | n/a | n/a | n/a |
| 0.30 | left | 1.00 | n/a | n/a | n/a |
| 0.30 | left | 1.40 | n/a | n/a | n/a |
| 0.30 | left | 1.80 | n/a | n/a | n/a |
| 0.30 | left | 2.20 | n/a | n/a | n/a |
| 0.30 | right | 0.20 | n/a | n/a | n/a |
| 0.30 | right | 0.60 | n/a | n/a | n/a |
| 0.30 | right | 1.00 | n/a | n/a | n/a |
| 0.30 | right | 1.40 | n/a | n/a | n/a |
| 0.30 | right | 1.80 | n/a | n/a | n/a |
| 0.30 | right | 2.20 | n/a | n/a | n/a |

- **v=0.20**
- **v=0.30**

## c) steering pull on a straight command

| v_cmd | yaw rate (odom) | gyro z | yaw change | yaw per metre |
|---|---|---|---|---|
| +0.10 | 0.0000 rad/s | 0.0000 rad/s | -0.0000 rad | -0.0000 rad/m |
| +0.20 | 0.2391 rad/s | 0.2171 rad/s | 0.5162 rad | 1.1410 rad/m |
| +0.30 | 0.1614 rad/s | 0.1833 rad/s | 1.1075 rad | 5.1788 rad/m |

## d) stopping distance

| v_cmd | v before stop | path length after zero | straight-line | time to still |
|---|---|---|---|---|
| 0.20 | 0.000 | 0.000 m | 0.000 m | 0.001 s |
| 0.30 | 0.000 | 0.000 m | 0.000 m | 0.001 s |

## e) odometry drift over one lap

- not run (pass --drift)

## f) reverse and reversal

- not run (pass --reverse)

## --measure: circle diameter by tape

- not run (pass --measure)

Raw samples: `ackermann_raw.csv`. Full numbers: `ackermann_test.json`.
