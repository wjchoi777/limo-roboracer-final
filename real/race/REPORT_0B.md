# 0-B - obstacle handling

Builds on `real/race/REPORT.md` (0-A). Updated as each step finished.

- date: 2026-11-05
- branch: `main` (`local-backup-1105` untouched, `complete/` read only)
- carries over the 0-A structure: `diaglib` session, `real/config/default_*.yaml`,
  `logs/<model>_<host>_<stamp>/`

## status

| step | state |
|---|---|
| read 0-A structure, confirm simulator body size | done |
| 1. ghost removal (scan-map alignment, range-dependent threshold) | pending |
| 2. obstacle tracking (cluster + constant-velocity KF) | pending |
| 3. static avoidance on footprint, asymmetric margins | pending |
| 4. dynamic obstacles | pending |
| 5. stuck recovery | pending |
| 6. simulator test set and batch runner | pending |
| acceptance runs | pending |
| commit + push | pending |

## 5. simulator body size - checked first because everything depends on it

`roboracer_sim.launch.py` loads `limo_car/gazebo/ackermann_with_sensor.xacro`,
which includes `gazebo/ackermann.xacro`:

| | simulator (`gazebo/ackermann.xacro`) | real LIMO PRO (0-A config) |
|---|---|---|
| fore-aft extent | **0.19 m** (`base_x_size`) | 0.322 m (`body.length_m`) |
| lateral extent | **0.31 m** (`base_y_size`) | 0.220 m (`body.width_m`) |
| wheelbase | 0.24 m | 0.2 m |

The simulator body is **0.09 m wider laterally and 0.13 m shorter** than the real
car: the two axes are effectively swapped. `complete/`'s `BODY_X, BODY_Y = 0.19,
0.31` were the simulator numbers and were right for the simulator.

This matters for 0-A's Q2 result. `half_width_plan_m` is 0.155, which happens to
equal the simulator's 0.31/2, so the *planning* half-width was correct. But
`body.width_m` 0.220 is what `sim_obstacle_check` and the precompute body
clearance used, so **every clearance measured in 0-A was optimistic by 0.045 m
per side**. The run reported at 0.125 m from `test_c` obstacle 2 really had
0.08 m, and the marginal passes that "just" cleared did not.

Fix: `body.sim_length_m` / `body.sim_width_m` are now separate config keys and
everything under `--sim` uses them, so simulator numbers are measured against
the body Gazebo actually simulates.

## 1. ghost obstacle removal

(filled in)

## 2. obstacle tracking

(filled in)

## 3. static obstacle avoidance

(filled in)

## 4. dynamic obstacles

(filled in)

## 6. curvature: why the path peaks at 1.553 against a 1.40 cap

(filled in)

## 7. files changed

(filled in)

## 8. to check on the real robot

(filled in)

## 9. skipped, and why

(filled in)
