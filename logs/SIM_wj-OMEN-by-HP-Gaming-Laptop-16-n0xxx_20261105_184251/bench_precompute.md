# bench_precompute - SIM @ wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx

- date: 2026-11-05T18:42:51+09:00
- config: `/home/wj/LIMO_GAZEBO/ws_limo_humble/real/config/default_PRO.yaml`
- map: `/home/wj/LIMO_GAZEBO/ws_limo_humble/maps/track_newmap.yaml`
- cores available (nproc): **16**
- solver copied to `logs/tmp/bench_SIM_wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx_20261105_184251` so `complete/` output is untouched

## full run

- candidates: `15:2,0:2,25:3`, parallel: **1** (of 16 cores)
- wall time: **50.40 s**, solver build time: **49.73 s**, with save: 49.74 s
- candidates actually evaluated: 3
- verdict: **PASS**, length 42.71 m, max |kappa| 1.389 1/m, ideal lap 42.71 s
- exit code: 0

### per-candidate lines from the full run

```
candidate seed_smooth=15 recenter=2: len=42.67 m  max|kappa|=1.40  body clearance=0.1624 m  n<8cm=0  est=42.67 s  ok
candidate seed_smooth= 0 recenter=2: len=42.71 m  max|kappa|=1.39  body clearance=0.1360 m  n<8cm=0  est=42.71 s  ok
candidate seed_smooth=25 recenter=3: len=42.84 m  max|kappa|=1.40  body clearance=0.1936 m  n<8cm=0  est=42.84 s  ok
```

## per-candidate runs (each alone, --parallel 1)

| candidate | wall s | build s | verdict | length m | max kappa | ideal lap s | rc |
|---|---|---|---|---|---|---|---|
| `15:2` | 43.57 | 43.13 | PASS | 42.67 | 1.396 | 42.67 | 0 |
| `0:2` | 42.93 | 42.49 | PASS | 42.71 | 1.389 | 42.71 | 0 |
| `25:3` | 43.06 | 42.63 | PASS | 42.84 | 1.396 | 42.84 | 0 |

## logs

- `logs/tmp/bench_SIM_wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx_20261105_184251/run_cand_0_2.log` (20 lines)
- `logs/tmp/bench_SIM_wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx_20261105_184251/run_cand_15_2.log` (20 lines)
- `logs/tmp/bench_SIM_wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx_20261105_184251/run_cand_25_3.log` (20 lines)
- `logs/tmp/bench_SIM_wj-OMEN-by-HP-Gaming-Laptop-16-n0xxx_20261105_184251/run_full.log` (24 lines)

Raw solver output and the .npz files stay in logs/tmp/ and are gitignored.

