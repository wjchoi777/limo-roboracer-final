# ackermann_test - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx (floor)

- date: 2026-11-05T18:38:44
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim mode: True, speed cap: 0.30 m/s, elapsed: 217.4 s
- motion_mode: None (Ackermann expected 1)
- message counts: {"/odom": 22506, "/odom/filtered": 0, "/imu": 9711, "/limo_status": 0}

## missing

- **missing** `/imu` - no message within 5s
- **missing** `/odom/filtered` - no message in the startup window

## a) straight-line speed tracking

| v_cmd | v_odom | ratio | rise to 63% | odom distance | samples |
|---|---|---|---|---|---|
| +0.10 | 0.100 | 1.000 | 0.142 s | 0.401 m | 100 |
| +0.20 | 0.037 | 0.187 | 0.181 s | 0.444 m | 100 |
| +0.30 | 0.022 | 0.073 | n/a s | 0.223 m | 99 |

## b) commanded vs realized curvature

| v_cmd | side | kappa_cmd | kappa_odom | kappa_imu | ratio (odom) |
|---|---|---|---|---|---|
| 0.20 | left | 0.20 | n/a | n/a | n/a (discarded, v_odom 0.000) |
| 0.20 | left | 0.60 | n/a | n/a | n/a (discarded, v_odom 0.000) |
| 0.20 | left | 1.00 | n/a | n/a | n/a (discarded, v_odom 0.000) |
| 0.20 | left | 1.40 | n/a | n/a | n/a (discarded, v_odom 0.000) |
| 0.20 | left | 1.80 | n/a | n/a | n/a (discarded, v_odom 0.000) |
| 0.20 | left | 2.20 | n/a | n/a | n/a (discarded, v_odom 0.000) |
| 0.20 | right | 0.20 | n/a | n/a | n/a (discarded, v_odom 0.000) |
| 0.20 | right | 0.60 | n/a | n/a | n/a (discarded, v_odom 0.000) |
| 0.20 | right | 1.00 | n/a | n/a | n/a (discarded, v_odom 0.000) |
| 0.20 | right | 1.40 | n/a | n/a | n/a (discarded, v_odom 0.000) |
| 0.20 | right | 1.80 | n/a | n/a | n/a (discarded, v_odom 0.000) |
| 0.20 | right | 2.20 | n/a | n/a | n/a (discarded, v_odom 0.000) |
| 0.30 | left | 0.20 | n/a | n/a | n/a (discarded, v_odom 0.000) |
| 0.30 | left | 0.60 | n/a | n/a | n/a (discarded, v_odom 0.000) |
| 0.30 | left | 1.00 | n/a | n/a | n/a (discarded, v_odom 0.000) |
| 0.30 | left | 1.40 | n/a | n/a | n/a (discarded, v_odom 0.000) |
| 0.30 | left | 1.80 | n/a | n/a | n/a (discarded, v_odom 0.000) |
| 0.30 | left | 2.20 | n/a | n/a | n/a (discarded, v_odom 0.000) |
| 0.30 | right | 0.20 | n/a | n/a | n/a (discarded, v_odom 0.000) |
| 0.30 | right | 0.60 | n/a | n/a | n/a (discarded, v_odom 0.000) |
| 0.30 | right | 1.00 | n/a | n/a | n/a (discarded, v_odom 0.000) |
| 0.30 | right | 1.40 | n/a | n/a | n/a (discarded, v_odom 0.000) |
| 0.30 | right | 1.80 | n/a | n/a | n/a (discarded, v_odom 0.000) |
| 0.30 | right | 2.20 | n/a | n/a | n/a (discarded, v_odom 0.000) |

- **v=0.20**
- **v=0.30**

## c) steering pull on a straight command

| v_cmd | yaw rate (odom) | gyro z | yaw change | yaw per metre |
|---|---|---|---|---|
| +0.10 | -0.0000 rad/s | 0.0000 rad/s | -0.0000 rad | -0.0000 rad/m |
| +0.20 | 0.2327 rad/s | 0.2023 rad/s | 0.4976 rad | 1.1204 rad/m |
| +0.30 | 0.1813 rad/s | 0.1953 rad/s | 1.1240 rad | 5.0496 rad/m |

## d) stopping distance

| v_cmd | v before stop | path length after zero | straight-line | time to still |
|---|---|---|---|---|
| 0.20 | 0.000 | 0.000 m | 0.000 m | 0.001 s | <- discarded
| 0.30 | 0.000 | 0.000 m | 0.000 m | 0.001 s | <- discarded

## e) odometry drift over one lap

- not run (pass --drift)

## f) reverse and reversal

- straight v=-0.10: v_odom -0.100, ratio 1.000, yaw rate 0.0000 rad/s
- steered v=-0.10 kappa_cmd 1.00: kappa_odom 1.013 1/m
- straight v=-0.20: v_odom -0.200, ratio 1.000, yaw rate 0.0000 rad/s
- steered v=-0.20 kappa_cmd 1.00: kappa_odom 9.989 1/m
- forward to reverse: sign flip after 0.081 s, 63% of reverse speed after 0.121 s

## --measure: circle diameter by tape

- not run (pass --measure)

Raw samples: `ackermann_raw.csv`. Full numbers: `ackermann_test.json`.
