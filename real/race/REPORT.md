# real/race - map-and-lidar racing stack

The midterm stack moved off the Gazebo world file and off ground-truth `/odom`.
Updated as each step finished.

- date: 2026-11-05
- branch: `main` (`local-backup-1105` untouched, `complete/` read only)
- reuses `real/diag/diaglib.py` for model detection, config choice and the
  `logs/<model>_<host>_<stamp>/` convention

## status

| step | state |
|---|---|
| read `real/diag` structure and `complete/` logic | done |
| `racelib.py` (numpy-only map, EDT, geometry) | pending |
| `mapping_real.py` | pending |
| `precompute_real.py` | pending |
| `localization/launch_amcl.py`, `launch_carto_loc.py` | pending |
| `race_node_real.py` | pending |
| sim: mapping -> precompute -> AMCL -> Q1 3 laps | pending |
| sim: Q2 on two obstacle worlds | pending |
| sim: AMCL vs Cartographer localization | pending |
| precompute normal vs --fast | pending |
| commit + push | pending |

## 1. files

(filled in at the end)

## 2. Q1 and Q2 simulator results

(filled in at the end)

## 3. AMCL vs Cartographer localization

(filled in at the end)

## 4. precompute: normal vs --fast

(filled in at the end)

## 5. what changed against complete/

(filled in at the end)

## 6. to check on the real robot

(filled in at the end)

## 7. skipped steps

(filled in at the end)

## 8. groundwork for 0-B

(filled in at the end)
