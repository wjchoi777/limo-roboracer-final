# 0-G - why the cars enter pockets

Analysis only, no code changes. Builds on `REPORT_0F.md`, which left the
random-20 batch at 6 of 20 and named "cars enter geometry they cannot drive out
of" as the unexplained remainder. This report classifies how they get there and
judges whether forward-only escape was ever possible.

- date: 2026-11-09
- branch: `main`, tag under test `sim-v3-candidate`
- no file in `real/race/` or `real/config/` was modified; the analysis scripts
  live in `logs/tmp/`, which is gitignored

## 0. what the generator actually places

`gen_worlds.py` defaults to `--min-count 2 --max-count 4`, so the twenty worlds
0-F was judged on do **not** match the Q2 rule of two obstacles.

| obstacles per world | worlds |
|---|---|
| 2 | 8 (seeds 001-004, 008, 014, 015, 018) |
| 3 | 6 (seeds 007, 009, 011, 012, 013, 016) |
| 4 | 6 (seeds 005, 006, 010, 017, 019, 020) |

58 obstacles over 20 worlds, **12 of 20 worlds exceed the Q2 count.**

Placement is uniform random over the path index (`rng.randrange(start_guard,
n - start_guard)`) with no curvature awareness, so apex proximity is whatever the
track's own curvature distribution produces. Taking "near apex" as
`|kappa|` at or above the path's 75th percentile (0.430, i.e. a 2.32 m radius):

**18 of 58 obstacles, 31 %, sit near an apex**, and 11 of those sit where the
path radius is 0.7-0.9 m. That matters because the car's own minimum radius is
0.50 m (`max_central_steer_rad` 0.38051 over a 0.2 m wheelbase gives
`kappa_max` 2.0), and the global path is capped at `path_kappa_max` 1.4, a 0.71 m
radius. An obstacle at an apex therefore has to be avoided on a path that is
already within 40 % of the car's steering limit, leaving very little curvature
budget for the offset itself. Section 2 shows this is where the failures come
from.

Per-world detail, obstacle count against the curvature at each obstacle:

| world | obs | `|kappa|` at each obstacle (radius) | near apex | min pass width |
|---|---|---|---|---|
| rand_seed001 | 2 | 1.28 (0.8 m), 1.06 (0.9 m) | 2/2 | 1.41 m |
| rand_seed002 | 2 | 1.37 (0.7 m), 0.04 (28.3 m) | 1/2 | 1.12 m |
| rand_seed003 | 2 | 0.03 (35.0 m), 0.06 (18.0 m) | 0/2 | 0.99 m |
| rand_seed004 | 2 | 0.23 (4.4 m), 1.30 (0.8 m) | 1/2 | 0.99 m |
| rand_seed005 | 4 | 1.06 (0.9 m), 0.18, 0.01, 0.05 | 1/4 | 0.98 m |
| rand_seed006 | 4 | 0.05, 0.03, 0.27, 1.26 (0.8 m) | 1/4 | 0.84 m |
| rand_seed007 | 3 | 1.53 (0.7 m), 1.33 (0.8 m), 0.35 | 2/3 | 0.97 m |
| rand_seed008 | 2 | 0.34 (2.9 m), 0.17 (6.0 m) | 0/2 | 0.92 m |
| rand_seed009 | 3 | 0.17, 0.05, 0.02 | 0/3 | 0.74 m |
| rand_seed010 | 4 | 0.01, 0.02, 1.24 (0.8 m), 0.10 | 1/4 | 0.58 m |
| rand_seed011 | 3 | 0.32, 0.52 (1.9 m), 0.02 | 1/3 | 0.57 m |
| rand_seed012 | 3 | 0.38, 1.27 (0.8 m), 0.24 | 1/3 | 0.98 m |
| rand_seed013 | 3 | 0.46 (2.2 m), 0.03, 0.35 | 1/3 | 0.78 m |
| rand_seed014 | 2 | 0.28 (3.6 m), 0.04 (27.1 m) | 0/2 | 1.03 m |
| rand_seed015 | 2 | 0.05 (20.7 m), 0.13 (7.8 m) | 0/2 | 1.22 m |
| rand_seed016 | 3 | 0.14, 0.43 (2.3 m), 1.32 (0.8 m) | 1/3 | 0.79 m |
| rand_seed017 | 4 | 0.04, 0.74 (1.3 m), 0.04, 0.00 | 1/4 | 1.08 m |
| rand_seed018 | 2 | 0.30 (3.3 m), 0.00 | 0/2 | 0.63 m |
| rand_seed019 | 4 | 0.17, 0.06, 1.37 (0.7 m), 1.38 (0.7 m) | 2/4 | 0.69 m |
| rand_seed020 | 4 | 1.53 (0.7 m), 0.75 (1.3 m), 0.16, 0.01 | 2/4 | 0.85 m |

**Obstacle count is not what separates pass from fail.** The six worlds that
passed 0-F include two 4-obstacle worlds (005, 017) and the fourteen that failed
include five 2-obstacle worlds (001, 002, 008, 014, 018). Twenty fresh worlds
with exactly two obstacles were generated into
`real/race/sim_worlds/generated_q2/` and the batch re-run on them; section 0a has
the comparison.

## 0a. the same batch on strict 2-obstacle worlds

Twenty fresh worlds generated with `--min-count 2 --max-count 2` into
`real/race/sim_worlds/generated_q2/`, every one satisfying the size, separation
and pass-width rules, run with the same command as the 0-F batch
(`--mode q2 --laps 3`, 60 s stall timeout, nothing else on the machine).

| seed | laps | longest stop s | loc err mean m | reverses | exit |
|---|---|---|---|---|---|
| 001 | 0 | 60.93 | 0.043 | 6 | stalled: no movement for 60 s |
| 002 | 0 | 59.91 | 1.485 | 4 | stalled: no movement for 60 s |
| 003 **PASS** | 3 | 0.10 | 0.049 | 0 | completed 3 laps |
| 004 **PASS** | 3 | 0.80 | 0.078 | 7 | completed 3 laps |
| 005 **PASS** | 3 | 0.10 | 0.053 | 0 | completed 3 laps |
| 006 **PASS** | 3 | 0.78 | 0.053 | 3 | completed 3 laps |
| 007 | 0 | 59.92 | 0.877 | 6 | stalled: no movement for 60 s |
| 008 | 1 | 62.42 | 0.089 | 6 | stalled: no movement for 60 s |
| 009 **PASS** | 3 | 0.68 | 0.069 | 6 | completed 3 laps |
| 010 | 0 | 60.03 | 5.615 | 6 | stalled: no movement for 60 s |
| 011 | 0 | 59.92 | 0.344 | 7 | stalled: no movement for 60 s |
| 012 | 2 | 59.93 | 0.222 | 7 | stalled: no movement for 60 s |
| 013 | 0 | 59.92 | 0.373 | 6 | stalled: no movement for 60 s |
| 014 | 1 | 59.92 | 0.416 | 7 | stalled: no movement for 60 s |
| 015 **PASS** | 3 | 0.10 | 0.047 | 0 | completed 3 laps |
| 016 | 1 | 59.92 | 0.061 | 6 | stalled: no movement for 60 s |
| 017 **PASS** | 3 | 1.90 | 0.071 | 6 | completed 3 laps |
| 018 | 0 | 59.90 | 0.301 | 6 | stalled: no movement for 60 s |
| 019 | 0 | 61.13 | 1.125 | 5 | stalled: no movement for 60 s |
| 020 | 0 | 59.92 | 0.270 | 6 | stalled: no movement for 60 s |

2-obstacle batch: 7 of 20 pass


| | mixed 2-4 obstacles | strict 2 obstacles |
|---|---|---|
| worlds passing 3 laps with the standstill under 4.5 s | **6 of 20** | **7 of 20** |
| obstacles placed | 58 | 40 |
| localization error, passes | 0.051 m | 0.060 m |
| localization error, failures | 1.163 m | 0.863 m |
| `kappa_cmd` at the limit, passes | 2 % | 7 % |
| `kappa_cmd` at the limit, failures | 28 % | 32 % |

**Obstacle count is not the problem.** Removing a third of the obstacles and
bringing every world to the Q2 rule moves the score by one world, 6 to 7, which
is well inside the run-to-run variation of a stack that reverses and re-plans.
The worlds are not identical - the same seeds with a different count draw
different positions - so this is a comparison of two samples from the same
generator, not a controlled A/B. The conclusion it supports is the negative one:
there is no hidden factor of two waiting in the obstacle count, and 0-F's 6 of 20
was not an artefact of over-populated worlds.

**What the second batch does do is confirm the curvature finding independently.**
`kappa_cmd` sits at the Ackermann limit for 32 % of samples in the failures
against 7 % in the passes, reproducing the 28 % against 2 % of the first batch on
a disjoint set of worlds. That is the one measurement in this report that
replicates cleanly across both batches, and it is why it heads the candidate
list. The localization split reproduces too (0.060 m against 0.863 m), consistent
with 0-F section 3a's finding that the error is downstream.

## 1. how each failure entered its pocket

Method: the wedge point is the last sample with `|v_meas|` above 0.05 m/s. A
"sustained departure" is `|lat_err|` above 0.35 m held for 0.5 s, ignoring the
first 5 s because every run starts 0.42 m off the path. Classes as requested:
(a) off the path before meeting an obstacle, (b) wrong avoidance side,
(c) toward the wall while rejoining, (d) trapped between two consecutive
obstacles, (e) other.

| world | laps | class | why | lat err at wedge | nearest obstacle | ghosts at wedge |
|---|---|---|---|---|---|---|
| rand_seed001 | 0 | **c** | against a wall after an avoidance | 1.46 m | 4.13 m | 9 of 11 tracks |
| rand_seed002 | 2 | **c** | against a wall after an avoidance | 0.90 m | 3.81 m | 3 of 5 |
| rand_seed006 | 0 | **c** | against a wall after an avoidance | 2.09 m | 1.45 m | 5 of 9 |
| rand_seed008 | 1 | **b** | touching an obstacle, offset left, wider gap left | 0.25 m | 0.16 m | 8 of 10 |
| rand_seed009 | 1 | **c** | against a wall after an avoidance | 0.85 m | 9.56 m | 2 of 5 |
| rand_seed010 | 1 | **b** | touching an obstacle, offset left, wider gap left | 0.13 m | 0.21 m | 2 of 6 |
| rand_seed011 | 0 | **e** | wall 0.47 m, obstacle 0.22 m, neither in contact | 0.10 m | 0.05 m | 5 of 8 |
| rand_seed012 | 0 | **c** | against a wall after an avoidance | 0.98 m | 2.52 m | 3 of 6 |
| rand_seed013 | 0 | **d** | wedge between two obstacles 2.1 m apart | 0.25 m | 0.21 m | 9 of 12 |
| rand_seed014 | 0 | **c** | against a wall after an avoidance | 2.59 m | 2.58 m | 8 of 10 |
| rand_seed016 | 0 | **c** | against a wall after an avoidance | 0.98 m | 0.38 m | 8 of 11 |
| rand_seed018 | 1 | **e** | wall 0.60 m, obstacle 0.15 m, neither in contact | 0.45 m | 0.32 m | 0 of 1 |
| rand_seed019 | 0 | **c** | against a wall after an avoidance | 0.27 m | 3.92 m | 9 of 13 |
| rand_seed020 | 0 | **d** | wedge between two obstacles 2.7 m apart | 0.32 m | 1.13 m | 2 of 6 |

**Class (c) dominates: 8 of 14.** Class (b) 2, (d) 2, (e) 2, and **(a) zero** - no
world left the corridor before an avoidance was ever active. In every class (c)
case the car finishes pressed against a wall while the nearest real obstacle is
0.4 to 9.6 m away. These are not avoidance geometry failures. The car is nowhere
near the obstacle it was avoiding.

### the departure is real, not the commanded offset

`lat_err` is measured against the global path, so an intentional avoidance offset
shows up as lateral error by design. Subtracting the commanded offset
(`|lat_err - obs_offset|`) leaves the genuine tracking residual:

| | residual max | samples with residual > 0.35 m |
|---|---|---|
| the 6 passes | 0.52-1.15 m | 0.6-6.6 % |
| the 14 failures | 0.77-5.56 m | 47-94 % |

So the failures really do leave the corridor, by up to 5.6 m beyond where they
were asked to be, for most of the run.

### ghost obstacles mark the failure but mostly do not start it

Tracks confirmed as static, beyond the number of obstacles the world contains:

| measured at the wedge | ghost tracks | localization error |
|---|---|---|
| the 6 passes | 0.0 mean, 0 max | 0.051 m mean |
| the 14 failures | 5.2 mean, 9 max | 1.163 m mean |

**That table overstates the case and I am correcting it rather than leaving it.**
It compares failures at their wedge against passes at the moment they stopped
driving, which are not the same kind of instant. Measured consistently as the
maximum ghost count at any time during the run, the separation is real but far
from clean:

| maximum ghosts during the run | mixed batch | the 2-obstacle batch (section 0a) |
|---|---|---|
| passes | 2.5 mean, 14 max (values 0, 0, 0, 0, 1, 14) | 7.3 mean, 17 max |
| failures | 14.3 mean, 27 max | 13.8 mean, 21 max |

So failures do carry several times more phantom obstacles, but a world can pass
while accumulating 14 to 17 of them - `rand_seed004` in the 2-obstacle batch
completed three laps with 17. Ghost count is therefore **not** a reliable failure
marker, and my first reading of it as a clean discriminator was wrong.

It is also mostly **not** the trigger. Comparing ghost onset with the sustained
departure, **the departure comes first in 11 of 14 worlds**, median 5 s earlier.
Alignment quality does not explain the ghosts either - it is *higher* in the
failures (0.250) than in the passes (0.153). The reading that survives both
checks is that leaving the corridor puts the body close to walls at an angle,
wall returns then cluster as obstacles, and the phantom obstacles worsen a
failure that had already begun - but they are neither its cause nor a dependable
sign of it.

## 2. was forward-only escape geometrically possible

Method: take the ground-truth pose at the wedge, sweep 41 steering values across
the full `+-kappa_max` of 2.0, forward-integrate the bicycle model 0.80 m
(0.60 m for reverse), and test the 0.19 x 0.31 m footprint at 24 points along
each arc against the map wall field and the true obstacle boxes. An escape counts
if some arc keeps the whole sweep clear.

| world | wall / obstacle clearance at the wedge | forward, 0 margin | forward, 2 cm | forward, 5 cm | best forward arc | reverse, 2 cm |
|---|---|---|---|---|---|---|
| rand_seed001 | 0.050 / 0.613 m | no | no | no | kappa -2.00 (0.50 m), clears 0.000 m | yes |
| rand_seed002 | 0.750 / 0.040 m | YES | no | no | kappa 1.20 (0.83 m), clears 0.003 m | yes |
| rand_seed006 | 0.150 / 0.058 m | YES | no | no | kappa -0.60 (1.67 m), clears 0.002 m | yes |
| rand_seed008 | 0.650 / 0.052 m | YES | no | no | kappa -1.80 (0.56 m), clears 0.002 m | yes |
| rand_seed009 | 0.000 / 2.196 m | no | no | no | kappa -2.00 (0.50 m), clears 0.000 m | yes |
| rand_seed010 | 0.461 / 0.081 m | YES | no | no | kappa 1.80 (0.56 m), clears 0.002 m | yes |
| rand_seed011 | 0.550 / 0.095 m | YES | no | no | kappa -0.30 (3.33 m), clears 0.003 m | yes |
| rand_seed012 | 0.050 / 0.889 m | no | no | no | kappa -2.00 (0.50 m), clears 0.000 m | yes |
| rand_seed013 | 0.502 / 0.081 m | YES | no | no | kappa -1.60 (0.62 m), clears 0.002 m | yes |
| rand_seed014 | 0.050 / 0.764 m | no | no | no | kappa -2.00 (0.50 m), clears 0.000 m | yes |
| rand_seed016 | 0.680 / 0.069 m | YES | no | no | kappa 1.60 (0.62 m), clears 0.005 m | yes |
| rand_seed018 | 0.600 / 0.051 m | YES | no | no | kappa 1.70 (0.59 m), clears 0.003 m | yes |
| rand_seed019 | 0.000 / 2.717 m | no | no | no | kappa -2.00 (0.50 m), clears 0.000 m | yes |
| rand_seed020 | 0.850 / 0.018 m | YES | no | no | kappa 2.00 (0.50 m), clears 0.004 m | yes |

| requirement | forward escape | reverse escape |
|---|---|---|
| bare contact-free (0 margin) | **9 of 14** | 14 of 14 |
| 2 cm of clearance | **0 of 14** | **14 of 14** |
| 5 cm of clearance | 0 of 14 | - |

By class: the five worlds with no forward escape at any margin are
001, 009, 012, 014, 019 - all class (c), all with 0.000-0.050 m of wall clearance.
The nine with a bare forward escape are the class (b), (d), (e) cases plus three
class (c), and every one of those nine escapes clears by only **2 to 5
millimetres**.

**The practical answer is that forward-only escape was available in none of the
fourteen.** A 2 mm corridor is not something a real controller can execute: the
localization error at these moments is 0.07-2.26 m, three orders of magnitude
larger than the clearance it would have to hit. Reverse, by contrast, works in
all fourteen with a comfortable 2 cm margin.

This has a direct consequence for the competition setup. `modes.race` sets
`allow_reverse: false`, and 0-F's recovery falls back to "forward recovery only"
once the reverse budget is spent. **Both of those states are geometrically
hopeless in every failure measured here.** A car that reaches this condition in
the final cannot recover, and no amount of margin relaxation changes that -
which is the same conclusion 0-F section 4a reached from the opposite direction.

## 3. what initiates the departure

Two sub-mechanisms, split by whether curvature saturated or localization degraded
before the departure:

| world | `kappa_cmd` saturated | localization error > 0.3 m before the departure | dominant |
|---|---|---|---|
| rand_seed008 | 18 % | no | kinematic |
| rand_seed010 | 40 % | no | kinematic |
| rand_seed011 | 61 % | no | kinematic |
| rand_seed018 | 49 % | no | kinematic |
| rand_seed019 | 35 % | no | kinematic |
| rand_seed020 | 62 % | no | kinematic |
| rand_seed006 | 15 % | yes (4 s vs 5 s) | localization |
| rand_seed013 | 68 % | yes (2 s vs 15 s) | localization |
| rand_seed001 | 5 % | no | neither clear |
| rand_seed002 | 11 % | no | neither clear |
| rand_seed009 | 5 % | no | neither clear |
| rand_seed012 | 8 % | no | neither clear |
| rand_seed014 | 3 % | no | neither clear |
| rand_seed016 | 7 % | no | neither clear |

The kinematic mechanism is the clearest thing in this report. **Pure pursuit
demands curvature the car cannot produce**: `kappa_pp` reaches 2.84 to 8.81
against a `kappa_max` of 2.0, up to 4.4 times the Ackermann limit, and
`kappa_cmd` sits clamped at the limit for 35-68 % of samples in six worlds. While
clamped the car is an open-loop under-steering vehicle - it physically cannot
take the line it is being asked to take, the residual grows, and it leaves the
corridor. In the six passing worlds the clamp is active 0-5 % of the time.

Speed is the other half of it. Mean speed while avoiding is 0.33-0.78 m/s in the
passes and 0.07-0.32 m/s in the failures. A slow car with a lookahead scaled off
speed gets a short lookahead, and a short lookahead on an offset path is exactly
what produces an 8.8 curvature demand. The relaxed-stage speed floor of 0.2 m/s
from 0-F feeds this loop.

**Six of fourteen are not explained by either mechanism** (001, 002, 009, 012,
014, 016: low saturation, no early localization error, yet lateral residuals of
1.2-5.6 m). All six are class (c). What they have in common is that the departure
follows the first avoidance within 0-4 s, so the trigger is in the avoidance
manoeuvre, but neither the curvature clamp nor localization accounts for it. That
is the one open question this report does not close, and the first measurement in
the list below is aimed at it.

## 4. fix candidates, in priority order

Not implemented, as instructed. Expected effect is my estimate from the evidence
above, with the worlds each would address.

### 1. Reject an avoidance offset the car cannot acquire

The rollout check added in 0-F tests the offset path for *collision*. It does not
test whether the manoeuvre to reach it stays inside `kappa_max`. Candidate: grade
each offset candidate on the peak curvature its acquisition demands at the
current speed and lookahead, and reject anything that would clamp, exactly as
candidates that collide are rejected.

- addresses: the six kinematic worlds (008, 010, 011, 018, 019, 020), plus 013
- expected effect: **largest single candidate.** It removes the mechanism that
  demonstrably precedes the departure in those worlds, and it reuses the grading
  path that already exists, so it is a contained change
- risk: fewer feasible offsets means more "no feasible plan" stops, which 0-F
  section 4a showed trades laps for safety. This must be measured, not assumed

### 2. Raise the lookahead floor at low speed

Curvature demand scales inversely with lookahead, and the failures are slow
(0.07-0.32 m/s while avoiding). A lookahead that cannot fall below roughly the
car's minimum radius would cap the demand near `kappa_max` by construction.

- addresses: the same six worlds, by a different route; also damps the
  crawl-and-saturate loop the 0.2 m/s relaxed floor feeds
- expected effect: moderate and cheap, a single parameter with a clear physical
  justification. Best evaluated as a sweep against candidate 1, not with it,
  since both attack the same quantity
- risk: a long lookahead at low speed cuts corners, which is the opposite failure

### 3. Keep reverse available, and treat "forward recovery only" as terminal

Section 2 is unambiguous: 0 of 14 forward escapes at a usable margin, 14 of 14
reverse escapes. The current design exhausts a 3.0 m reverse budget and then
tries forward recovery indefinitely, which cannot work.

- addresses: the end state of all 14, not the cause
- expected effect: converts a 60 s standstill into either a recovery or an
  honest abort. It will not win laps; it stops the car wasting the run
- note: `modes.race` forbids reverse by rule, so for the final the real
  conclusion is that **the car must not reach this state**, which is candidates
  1 and 2. Worth deciding deliberately rather than by default

### 4. Suppress ghost obstacles against the known map

Failures carry several times more phantom static tracks than passes (14.3 against
2.5 mean maximum). The walls are already in the map, so a cluster coincident with
a mapped wall can be rejected on that basis.

- addresses: the sustaining phase of the failures
- expected effect: **low to moderate, and lower than I first judged.** Two
  measurements argue against it being important: the departure precedes the
  ghosts in 11 of 14 worlds, so this treats an amplifier rather than a trigger,
  and worlds pass while carrying 14 to 17 ghosts, so the phantom tracks are
  evidently survivable. It would clean up the logs and remove some phantom
  avoidance; it would not by itself prevent a failure
- caution: alignment quality is *higher* in the failures than the passes, so the
  obvious gate on alignment quality would be the wrong lever

### 5. Measure what initiates the six unexplained class (c) departures

Not a fix. The departure follows the first avoidance within 0-4 s in all six with
no curvature clamp and no prior localization error. The next step is to log, at
the first avoidance of each run, the commanded offset against the corridor room
on that side and the heading error at the ramp-in, which would show whether the
offset path itself leaves the drivable corridor.

- expected effect: none directly; it is the prerequisite for a sixth of the
  failures being addressable at all

### 6. Make the generator match the Q2 rule

`--min-count 2 --max-count 2` for any batch used as a Q2 proxy. Section 0a has
the measured difference.

- expected effect: none on the car. It is measurement hygiene, so that a batch
  score means what it claims
