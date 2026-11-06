# 0-D - corridor departure and failure to rejoin the path

Single-issue work on top of `REPORT_0C.md`. No new features.

- date: 2026-11-06
- branch: `main` (`local-backup-1105` untouched, `complete/` read only)
- simulator only through `real/race/tools/sim_lock.sh` + `run_sim.sh`, processes
  stopped by PID

## the problem as 0-C left it

With the 0-C final configuration the car clears the obstacle, then later leaves
the corridor by 1.5-1.7 m and wedges; the reverse recovery fires up to three
times at 0.4 m and cannot get it back. Random static: 1 of 3 completed 3 laps.
Midterm Q2: 0 laps. The `follow` dynamic pattern regressed 3 -> 1 lap.

## status

| step | state |
|---|---|
| 1. deterministic reproduction | pending |
| 1. hypothesis verification (a)-(e) | pending |
| 2. fix | pending |
| 3a. reproduction before/after | pending |
| 3b. Q1 regression | pending |
| 3c. random static, 20 worlds | pending |
| 3d. dynamic 3 patterns | pending |
| 3e. midterm Q2 | pending |
| tag sim-v1, README refresh | pending |

## 1. hypotheses and what the logs say

(filled in)

## 2. the fix

(filled in)

## 3. results

(filled in)

## 4. final config and why

(filled in)

## 5. to check on the real robot

(filled in)

## 6. skipped, and why

(filled in)
