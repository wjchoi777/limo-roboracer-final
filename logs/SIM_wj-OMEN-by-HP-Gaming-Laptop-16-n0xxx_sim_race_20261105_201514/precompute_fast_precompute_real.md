# precompute_real (--fast) - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx

- date: 2026-11-05T20:06:57
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- map: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/race/maps/sim_track/map.yaml`
- seed: **traj**, reference length 47.91 m
- path points 400, curvature cap 1.400 1/m
- verdict: **PASS**
- total 0.54 s (per candidate set: main 0.51s)

- time budget 60 s, exceeded: False

## chosen path

- candidate seed_smooth=15 recenter=2
- length 43.82 m, ideal lap 43.82 s, speed 1.000..1.000 m/s
- max |kappa| 0.977 1/m, points over the cap 0
- body clearance min 0.3162 m, points under 8 cm 0
- path centre clearance to the nearest non-free cell: 0.447 m

## candidates

| seed_smooth | recenter | length m | max kappa | body clr m | n<8cm | path clr m | est s | verdict |
|---|---|---|---|---|---|---|---|---|
| 15 | 2 | 43.82 | 0.98 | 0.3162 | 0 | 0.447 | 43.82 | ok |

- output: `logs/tmp/pc_fast.npz`
