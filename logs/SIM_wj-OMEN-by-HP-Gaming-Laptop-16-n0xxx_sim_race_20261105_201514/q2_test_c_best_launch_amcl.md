# launch_amcl - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx

- date: 2026-11-05T19:51:26
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, map `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/race/maps/sim_track/map.yaml`, scan `/scan`
- initial pose (-0.003, -0.010, 0.005 rad) from /home/wj/LIMO_GAZEBO/ws_limo_humble/real/race/maps/sim_track/start_pose.yaml
- bring-up: **ok**

- map -> base_link at (-0.003, -0.010, 0.005 rad), transform age 0.000 s
- 0.000 m from the requested initial pose, 1 /amcl_pose messages
- /amcl_pose covariance xx -0.0000, yy -0.0000, aa 0.0000
- odom -> base_link: 955 messages in 3 s, 0 stamp regressions
- map -> odom: 26 messages in 3 s, 0 stamp regressions

## amcl parameters

- `alpha1` = 0.2
- `alpha2` = 0.2
- `alpha3` = 0.2
- `alpha4` = 0.2
- `alpha5` = 0.1
- `initial_cov_aa` = 0.03
- `initial_cov_xx` = 0.05
- `initial_cov_yy` = 0.05
- `laser_max_range` = 8.0
- `laser_min_range` = 0.2
- `laser_model_type` = likelihood_field
- `max_beams` = 180
- `max_particles` = 2000
- `min_particles` = 500
- `recovery_alpha_fast` = 0.1
- `recovery_alpha_slow` = 0.001
- `resample_interval` = 1
- `sigma_hit` = 0.2
- `transform_tolerance` = 0.3
- `update_min_a` = 0.02
- `update_min_d` = 0.02
- `z_hit` = 0.5
- `z_max` = 0.05
- `z_rand` = 0.5
- `z_short` = 0.05
