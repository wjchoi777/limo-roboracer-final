# quick_calib - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx

- date: 2026-11-05T18:36:07
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml` (reference kappa 1.40 1/m)
- sim mode: True, speed cap 0.30 m/s, elapsed 32.2 s
- verdict: **1 WARNING(S)**

## warnings

- **left/right max curvature differ by 42.0% (left 5.634, right 8.628), over the 15% limit**

No value here is written back to the config. Edit `real/config/default_<model>.yaml` by hand if a number is genuinely different.

## straight pull and speed tracking

- v_cmd 0.20 -> v_odom 0.184 m/s, ratio 0.919
- yaw rate while going straight: odom 0.0163 rad/s, gyro z 0.0017 rad/s
- odom distance 0.745 m, yaw change 0.0259 rad

## max realized curvature

| side | v_odom | yaw rate odom | yaw rate imu | kappa_odom | kappa_imu | vs reference |
|---|---|---|---|---|---|---|
| left | 0.056 | 0.3170 | 0.3232 | 5.634 | 5.745 | 4.024 |
| right | 0.008 | 0.0732 | 0.0815 | 8.628 | 9.606 | 6.163 |

- left/right spread: 0.420

## stopping distance

- v_cmd 0.30, v before the zero command 0.000 m/s
- path length after the zero command 0.000 m (straight-line 0.000 m), time to still 0.001 s

## missing

- **missing** `/imu` - no message within 5s
- **missing** `/odom/filtered` - no message in the startup window

Raw samples: `quick_calib_raw.csv`. Full numbers: `quick_calib.json`.
