# precompute_real - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx

- date: 2026-11-05T20:06:56
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- map: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/race/maps/sim_track/map.yaml`
- seed: **traj**, reference length 47.91 m
- path points 800, curvature cap 1.400 1/m
- verdict: **PASS**
- total 3.37 s (per candidate set: main 3.34s)

## chosen path

- candidate seed_smooth=15 recenter=2
- length 43.00 m, ideal lap 43.02 s, speed 0.949..1.000 m/s
- max |kappa| 1.553 1/m, points over the cap 5
- body clearance min 0.2693 m, points under 8 cm 0
- path centre clearance to the nearest non-free cell: 0.391 m

## candidates

| seed_smooth | recenter | length m | max kappa | body clr m | n<8cm | path clr m | est s | verdict |
|---|---|---|---|---|---|---|---|---|
| 15 | 2 | 43.00 | 1.55 | 0.2693 | 0 | 0.391 | 43.02 | ok |
| 0 | 2 | 43.01 | 1.62 | 0.2693 | 0 | 0.400 | 43.03 | ok |
| 25 | 3 | 42.87 | 2.41 | 0.2693 | 0 | 0.381 | 43.08 | max |kappa| 2.41 over the steering limit 1.99 |

- output: `logs/tmp/pc_normal.npz`
