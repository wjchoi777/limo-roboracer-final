# 0-F - narrow-gap feasibility, recovery that does not settle, AMCL load

Three items on top of `REPORT_0E.md`. No new features.

- date: 2026-11-08
- branch: `main` (`local-backup-1105` and the `sim-v1` / `sim-v2` tags untouched,
  `complete/` read only)
- simulator only through `real/race/tools/sim_lock.sh` + `run_sim.sh`

## why

0-E left two random worlds standing still for 17.6 and 53.6 s. The hypothesis in
this task is that those are geometric impossibilities, not control failures: the
margins the planner insists on do not fit in the gap the rules guarantee.

## status

| step | state |
|---|---|
| 1. gap geometry verified | pending |
| 1. progressive margin relaxation | pending |
| 2. recovery cycles instead of settling | pending |
| 3. AMCL load sweep | pending |
| reproduction of the two 0-E failures | pending |
| Q1 regression | pending |
| random static 20 worlds | pending |
| tag sim-v3, README refresh | pending |

## 1. gap geometry

(filled in)

## 2. relaxation logic and usage

(filled in)

## 3. AMCL sweep

(filled in)

## 4. random static results

(filled in)

## 5. Q1 and dynamic results

(filled in)

## 6. to check on the real robot

(filled in)

## 7. skipped, and why

(filled in)
