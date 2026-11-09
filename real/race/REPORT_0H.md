# 0-H - curvature gate and lookahead floor, measured and not adopted

0-G candidates 1 and 2, implemented, swept, and **left switched off.** Both are
in the code behind config keys; both defaults are `false`.

- date: 2026-11-09
- branch: `main`, baseline `sim-v3-candidate`
- worlds: the 20 rule-compliant 2-obstacle worlds from 0-G
  (`real/race/sim_worlds/generated_q2/`)
- no tag created, see the verdict

## what was implemented

**Candidate 1, the curvature-reachability gate** (`race.obs2.plan`,
`kappa_gate_enable`). Before an offset candidate reaches the rollout check, the
gate estimates the curvature its acquisition needs as `2d/s^2` over the arc
actually available between the car and the segment, and compares it against
`kappa_gate_max` less the path's own curvature there. Near an apex
(`|kappa| >= apex_kappa`) an offset to the outside of the bend has its budget
scaled by `apex_outer_strict`, because that is the direction that has to be
given back later in the manoeuvre.

**Candidate 2, the low-speed lookahead floor** (`race.control`,
`lookahead_floor_enable`, `lookahead_floor_m`). 0-G measured pure-pursuit
demand reaching 8.81 against a `kappa_max` of 2.0. The arithmetic behind that:
demand goes as `2e/Ld^2`, and 0-C set the avoidance lookahead *below* the base
controller's (min 0.12, base 0.18 against 0.20/0.30), so at 0.1 m/s with a 0.2 m
error the controller asks for curvature near 9. Capping demand at `kappa_max`
for a 0.2 m error needs `Ld = sqrt(2e/kappa) = 0.45 m`. The floor applies to the
avoidance and rejoin branches as well as the base one, and the value was swept
rather than assumed.

The two attack the same quantity from opposite ends - candidate 1 refuses to ask
for curvature the car has not got, candidate 2 stops the controller manufacturing
the demand - so they were swept separately as well as together.

## screening, 6 failing and 2 passing worlds

| arm | 3-lap finishes | longest stop | kappa at limit | residual > 0.35 m while avoiding | mean lap |
|---|---|---|---|---|---|
| (0) sim-v3-candidate | **2 of 8** | 60.9 s | 22 % | 47 % | 55.7 s |
| (1) curvature gate only | **1 of 8** | 60.4 s | 20 % | 72 % | 85.0 s |
| (2) Ld floor 0.30 | **3 of 8** | 63.4 s | 19 % | 49 % | 69.8 s |
| (2) Ld floor 0.45 | **3 of 8** | 59.9 s | 23 % | 46 % | 67.5 s |
| (3) gate + Ld 0.45 | **2 of 8** | 59.9 s | 18 % | 56 % | 78.5 s |

Arm (0) is the existing `sim-v3-candidate` result on these worlds, reused rather
than re-run.

Two things decided the next step. **The gate alone is a regression**: 1 of 8
against the baseline's 2, and it broke `rand_seed003`, a clean 3-lap world, down
to 0 laps with the avoidance residual going from 5 % to 61 % and 2297 offsets
rejected. Refusing offsets without fixing the controller's demand just removes
the car's options. **Adding the gate to the floor costs about one world too**:
arm (3) scores 2 against arm (2)'s 3, and degrades `rand_seed003`'s residual to
43 % even while finishing. The gate is not carrying its weight in either
combination.

The floor on its own is the only arm that beat the baseline, and the mechanism
shows in the per-world numbers: on `rand_seed007` it turned 0 laps into a 3-lap
finish with curvature saturation falling from 8 % to 1 % and the residual from
78 % to 11 %.

The two floor values tie at 3 of 8 with the same total laps, 11 each, so the
choice was pushed to the full batch rather than guessed - 0.30 recovered
`rand_seed001` to 2 laps where 0.45 got 0, and 0.45 had the shorter longest
standstill.

## full batch, all 20 two-obstacle worlds

| seed | (0) sim-v3-candidate | (2a) Ld floor 0.45 | (2b) Ld floor 0.30 |
|---|---|---|---|
| 001 | 0 | 0 | 0 |
| 002 | 0 | 1 | 1 |
| 003 | 3 **P** | 3 **P** | 3 **P** |
| 004 | 3 **P** | 3 **P** | 3 **P** |
| 005 | 3 **P** | 3 **P** | 3 **P** |
| 006 | 3 **P** | 3 **P** | 3 **P** |
| 007 | 0 | 3 **P** | 2 |
| 008 | 1 | 1 | 0 |
| 009 | 3 **P** | 0 | 1 |
| 010 | 0 | 0 | 0 |
| 011 | 0 | 0 | 0 |
| 012 | 2 | 3 **P** | 0 |
| 013 | 0 | 0 | 0 |
| 014 | 1 | 0 | 1 |
| 015 | 3 **P** | 3 **P** | 3 **P** |
| 016 | 1 | 0 | 3 |
| 017 | 3 **P** | 3 **P** | 1 |
| 018 | 0 | 0 | 0 |
| 019 | 0 | 0 | 0 |
| 020 | 0 | 0 | 0 |

| arm | 3-lap, no contact, stop < 4.5 s | total laps | longest stop | kappa at limit | residual > 0.35 m | mean lap of finishers |
|---|---|---|---|---|---|---|
| (0) sim-v3-candidate | **7 of 20** | 26 | 62.4 s | 24 % | 44 % | 67.9 s |
| (2a) Ld floor 0.45 | **8 of 20** | 26 | 70.4 s | 21 % | 41 % | 72.9 s |
| (2b) Ld floor 0.30 | **5 of 20** | 24 | 65.7 s | 24 % | 47 % | 68.0 s |


**8 against 7, with the same total laps.** The per-world diff is two gains and one
loss: `rand_seed007` 0 to 3, `rand_seed012` 2 to 3, and `rand_seed009`
**3 to 0**. Curvature saturation improves from 24 % to 21 % and the residual from
44 % to 41 %, both small. The longest standstill gets worse, 62.4 s to 70.4 s, and
finishers are 7 % slower, 67.9 s to 72.9 s. Ld 0.30 is clearly worse at 5 of 20,
so the floor value that screened as a tie is resolved against it.

## Q1 regression - passes

| | 0-A | sim-v3-candidate | **Ld floor 0.45** |
|---|---|---|---|
| lap times s | 44.32 / 43.42 / 43.42 | 44.02 / 43.62 / 43.52 | **44.01 / 43.62 / 43.52** |
| total s | 131.16 | 131.16 | **131.16** |
| vs 0-A | - | 0.00 % | **-0.00 %** |
| departures past 0.6 m | - | 0 | **0** |
| longest standstill | - | 0.11 s | **0.10 s** |
| localization error mean | - | 0.055 m | **0.050 m** |

The floor costs the clean lap nothing, and the reason is that it never engages
there: at 1.0 m/s the lookahead is already `0.20 + 0.30 * 1.0 = 0.50 m`, above
the 0.45 m floor. It is a low-speed-only intervention by construction, which is
what it was meant to be.

## dynamic patterns, and whether the gate caused the regression

Three patterns, one run each. The `sim-v2` column is 0-E's published result;
0-F never ran the dynamic patterns, so the middle column was run here
specifically to tell the two causes apart.

| pattern | sim-v2 (0-E) | same code, gates off | **Ld floor 0.45** | attribution |
|---|---|---|---|---|
| `cross` | 2 laps | **3 laps** | **0 laps** | **the floor** |
| `follow` | 3 laps | 3 laps | 3 laps | unaffected |
| `shuttle` | 2 laps | **0 laps** | 0 laps | **0-F, not the floor** |

**The answer to the question is: partly.** `cross` is the floor's doing and it is
the clearest single result in this report - the same code with the floor off
completes three laps, and with it on completes none. A longer lookahead makes the
car commit earlier and turn later, which is the wrong reflex when an obstacle is
crossing its line. `shuttle` is not the floor's doing: it had already fallen from
2 laps to 0 between `sim-v2` and `sim-v3-candidate`, and the floor changes
nothing there. That is a pre-existing 0-F regression this report surfaces without
fixing.

One measurement in the dynamic runs is not credible and I am flagging it rather
than reporting it: `follow` logs a mean localization error of 22.4 m while
completing three laps with a 0.1 s longest standstill, which cannot both be true.
The ground-truth comparison in the dynamic world is evidently picking up
something other than the car. The lap counts are from the lap counter and are
unaffected.

## verdict - not adopted, no tag

**Both candidates stay off by default and no tag was created.**

The static gain is one world in twenty, 7 to 8, with identical total laps. That
is deviation, not an effect: within the same batch the arms disagree in both
directions on individual worlds, two gained and one lost. Against that, the
floor costs a dynamic pattern outright (`cross` 3 laps to 0) and makes the worst
standstill and the lap times worse. There is no case for adopting it, and the
gate is worse still - it regresses the static batch on its own and adds nothing
on top of the floor.

What is kept: both implementations, both sets of config keys, and these numbers.
`kappa_gate_enable: false` and `lookahead_floor_enable: false` in
`default_PRO.yaml` and `default_LIMO1.yaml`, so behaviour is exactly
`sim-v3-candidate` unless someone turns them on deliberately. The recommended
tag for the real robot stays **`sim-v3-candidate`**, now stated in the README
along with `allow_reverse` per mode.

The honest reading of 0-G plus 0-H together: **the curvature-saturation mechanism
0-G identified is real and both fixes reduce it** - saturation falls from 24 % to
21 % across the batch, and on individual worlds from 49 % to 7 % - **but reducing
it does not make the cars finish.** Fixing the symptom at the controller does not
fix what produces it.

## conclusion, and the next candidate

This looks like a limit of the present avoidance structure rather than a tuning
problem. Avoidance is expressed as a **lateral offset of the global path**, and
every candidate is a displacement of a fixed centre line. That representation
cannot reason about the car's turning radius: it chooses *where* to be without
choosing *how* to get there, and the acquisition manoeuvre is left to pure
pursuit, which is why the demand exceeds `kappa_max` in the first place. The gate
tries to repair this by rejecting offsets after the fact and the floor by blunting
the controller, and neither can express the thing actually wanted - a path that
is feasible for an Ackermann vehicle from the pose it is in now.

**The root-cause measure is a local planner that plans in the car's own
configuration space, Hybrid A\* or a lattice.** It should not be built on the
strength of simulator results alone: the decision should be made after the real
robot's Q2 result, because the simulator body is 0.31 m wide against the real
0.22 m and that difference changes which gaps exist at all. The design outline
below is offered so the decision can be taken quickly, not as a commitment.

### design outline, local planner, one page

**Inputs.** The pose and measured speed at plan time, from the same
`map -> base_link` the planner already consumes. The global path as a reference
and a progress measure, not as a constraint. Static obstacle points from
confirmed tracks plus the map distance transform, which is what
`TrajectoryChecker` already takes. Dynamic tracks with their velocity estimates,
for time-aware checking. The corridor bounds `left_b` / `right_b` as a soft
preference and the wall field as a hard one.

**Search space.** States `(x, y, theta)` on a grid of about 0.05 m and 15
degrees, with motion primitives that are constant-curvature arcs at a small set
of steering values - say 5 to 7 across `+-kappa_max` - each of a fixed arc
length near 0.15 m, which is roughly three cells. Forward primitives only in
`race` mode, forward and reverse in `q1` to `q3`, which is where
`allow_reverse` belongs structurally rather than as a recovery flag. Horizon
3 to 4 m, enough to clear an obstacle and rejoin, not a lap. Because every
primitive respects `kappa_max` by construction, **every path the search returns
is drivable** - the acquisition problem disappears rather than being filtered.

**Cost.** Arc length, plus lateral deviation from the global path weighted
lightly so the car prefers the racing line without being pinned to it, plus a
clearance penalty that reuses the existing stage thresholds so the 0-F relaxation
ladder becomes a *cost gradient* instead of a sequence of retries, plus a
curvature-change penalty for steering smoothness, plus a reverse penalty large
enough that reverse is a last resort rather than a shortcut. Heuristic: the
maximum of a Reeds-Shepp or Dubins distance to a goal pose on the path ahead and
a 2-D distance-transform lower bound, which is the standard pairing and both
halves are cheap here.

**Computation budget.** The hard constraint is the 10 Hz control loop and the
`/clock` floor of 0.100 s. Target 30 to 40 ms for a replan on the Orin, in the
existing scan-plus-planner callback group so a slow plan still cannot stall
steering. Make it affordable by replanning only when the committed path is
invalidated or every 0.5 s, whichever comes first, rather than every scan;
seeding the search from the previous solution; and capping expansions explicitly,
falling back to the committed path on timeout. The 0-F lesson applies directly -
budget the whole call, not each segment.

**Where it connects.** `AvoidPlanner.plan()` is the seam. It already receives
pose, speed, curvature, obstacle points and a speed cap and returns a path with a
per-point speed cap, so a local planner can replace its internals and keep the
interface. `TrajectoryChecker` becomes the primitive validator rather than a
post-hoc filter. The pure-pursuit controller stays as it is but now tracks a path
it can follow, so the lookahead floor in this report becomes unnecessary. The
stuck and rejoin recoveries stay as the outer safety net, and should get quieter
on their own: 0-G measured that reverse was the only escape in 14 of 14 wedges,
and a planner that can search in reverse would reach those escapes as plans
instead of as recoveries.

**What would decide it.** The same random-20 batch, where the target is 18 of 20
and the current state is 7. Anything that does not move that number
substantially is not worth the complexity, and this report is an example of
exactly that being checked and the answer being no.
