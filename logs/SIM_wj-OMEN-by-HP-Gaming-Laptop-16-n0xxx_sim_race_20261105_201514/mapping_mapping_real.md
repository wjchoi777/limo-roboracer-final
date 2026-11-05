# mapping_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx

- date: 2026-11-05T19:30:30
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- sim: True, scan `/scan`, odom `/odom`, resolution 0.050 m
- mapping ran 127.7 s
- map directory: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/race/maps/sim_track`

## trajectory (map frame)

- 648 points every 5 cm, length **53.42 m**, closure gap 4.83 m
- saved to `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/race/maps/sim_track/map_traj.npy`

## map

- map_saver: ok
- pbstream: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/race/maps/sim_track/map.pbstream`
- resolution 0.050 m, origin [-12.0, -2.77]
- free cells 35686, occupied cells 3427 -> 3322 after cleanup
- removed 10 detached occupied blobs (other-car ghosts):
  - 0.0350 m2, 0.55 m from the main walls, centre px [298.1, 42.8]
  - 0.0400 m2, 0.55 m from the main walls, centre px [435.5, 44.5]
  - 0.0750 m2, 0.14 m from the main walls, centre px [47.2, 52.7]
  - 0.0400 m2, 0.55 m from the main walls, centre px [296.7, 59.1]
  - 0.0075 m2, 0.55 m from the main walls, centre px [300.0, 65.0]
  - 0.0050 m2, 0.55 m from the main walls, centre px [379.5, 157.0]
  - 0.0150 m2, 0.55 m from the main walls, centre px [384.2, 157.7]
  - 0.0150 m2, 0.55 m from the main walls, centre px [389.7, 157.7]
  - 0.0200 m2, 0.55 m from the main walls, centre px [394.4, 158.0]
  - 0.0100 m2, 0.55 m from the main walls, centre px [399.5, 159.5]
- before/after images: `map_before.pgm`, `map_after.pgm` in this directory

- start pose: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/race/maps/sim_track/start_pose.yaml`
