# quick_calib - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx

- date: 2026-11-05T18:37:50
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml` (reference kappa 1.40 1/m)
- sim mode: True, speed cap 0.30 m/s, elapsed 34.0 s
- verdict: **3 WARNING(S)**

## warnings

- **left max curvature not measurable: v_odom 0.056 is under 50% of the commanded 0.20 m/s - re-run with the robot free to move**
- **right max curvature not measurable: v_odom 0.008 is under 50% of the commanded 0.20 m/s - re-run with the robot free to move**
- **stopping distance not measurable: the robot only reached 0.000 m/s of the commanded 0.30, so the stopping distance says nothing**

No value here is written back to the config. Edit `real/config/default_<model>.yaml` by hand if a number is genuinely different.

## straight pull and speed tracking

- v_cmd 0.20 -> v_odom 0.182 m/s, ratio 0.911
- yaw rate while going straight: odom 0.0117 rad/s, gyro z 0.0030 rad/s
- odom distance 0.745 m, yaw change 0.0237 rad

## max realized curvature

| side | v_odom | yaw rate odom | yaw rate imu | kappa_odom | kappa_imu | vs reference |
|---|---|---|---|---|---|---|
| left | 0.056 | 0.3253 | 0.3235 | n/a | n/a | discarded |
| right | 0.008 | 0.0697 | 0.0784 | n/a | n/a | discarded |

## stopping distance

- v_cmd 0.30, v before the zero command 0.000 m/s
- path length after the zero command 0.000 m (straight-line 0.000 m), time to still 0.001 s

## missing

- **missing** `/imu` - no message within 5s
- **missing** `/odom/filtered` - no message in the startup window

Raw samples: `quick_calib_raw.csv`. Full numbers: `quick_calib.json`.
