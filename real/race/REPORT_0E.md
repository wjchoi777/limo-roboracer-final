# 0-E - separate the control loop from the planner, fix the standstill test

Three items on top of `REPORT_0D.md`. No new features.

- date: 2026-11-06
- branch: `main` (`local-backup-1105` and the `sim-v1` tag untouched,
  `complete/` read only)
- simulator only through `real/race/tools/sim_lock.sh` + `run_sim.sh`

## why

0-D traced the corridor departures to `plan()` blocking the single-threaded
executor: 1061 ms inside a 128 ms scan period, the TF buffer starving, `tf_age`
reaching 2.41 s, the node correctly holding while the car coasted. Vectorising
the planner took that to 21 ms on x86, which hid the problem rather than removing
it - the Orin Nano is several times slower per core, so the same chain can start
again on the real vehicle. The fix is structural: control must not wait for
planning.

0-D also left a defect it had diagnosed but not fixed: the rejoin recovery
commands `v_min` forever when no forward target is reachable, and `check_stall`
treats a commanded `v_min` as motion, so a physically wedged car crawls instead
of handing over to the reverse recovery. That put `rand_seed002` at a 6.06 s
standstill against the 4.5 s limit.

## status

| step | state |
|---|---|
| 1. control loop and planner on separate threads | pending |
| 1. plan age thresholds, `--plan-slowdown` | pending |
| 2. standstill and stuck from measured motion | pending |
| 2. rejoin hands over to reverse | pending |
| 3. RTF and AMCL timing logged, stall source judged | pending |
| Q1 regression at slowdown 1 and 5 | pending |
| rand_seed002 reproduction under 4.5 s | pending |
| random static 20 worlds | pending |
| dynamic 3 patterns | pending |
| tag sim-v2, README refresh | pending |

## 1. structure

(filled in)

## 2. standstill fix

(filled in)

## 3. where the remaining stalls come from

(filled in)

## 4. results

(filled in)

## 5. to check on the real robot

(filled in)

## 6. skipped, and why

(filled in)
