# 0-J — follow-up review fixes after sim-v4-candidate

Working-tree changes based on `8a94256` (sim-v4-candidate); not a new tag.
The source checkout was clean before editing. No real hardware was commanded.

> Historical first repair pass. Further preflight changes, whole-vehicle simulator
> geometry and all-link physics-contact validation are recorded in PREFLIGHT_STATUS.md.
> Earlier body-box-only no-contact results do not certify wheel clearance.

## Changes

- Capture one plan before recovery and use it for the whole control tick. Offsets,
  caps and obstacle arrays are replaced rather than mutated; published arrays are
  read-only. Recovery also receives all confirmed dynamic tracks, including
  same-direction objects, independently of the static avoidance point cloud.
- Reverse evaluates current acquisition-based plan age and scan age every tick.
  Its sweep follows the commanded curvature, includes the stopping tail, and
  abort consumes the entire tick so no forward command follows the stop.
  A separate forward-blocked duration allows the gate to fire without relying on
  a reverse-attempt count that was reset before being tested. Default reverse
  permissions and the 0.6 m budget are unchanged.
- Rejoin is triggered by error relative to the committed offset path, rather
  than the global centreline; intentional obstacle avoidance no longer triggers
  a contradictory recovery. Its targets use the same snapshot's offsets.
- Rejoin checker errors reject the candidate. The validator starts from the
  current curvature, applies the steering slew limit, and must reach the target
  within its horizon. Dynamic tracks are predicted at each sample time. Rejoin
  disables lateral integral correction so validation and target tracking use the
  same steering law. Unreachable rejoin is an explicit stop reason. Candidate
  search checks a 20 ms deadline between candidates; an unvalidated target is never selected on timeout.
- CSV samples now include the exact stop reasons.
- Keyboard and topic estop share an atomic transition and both require a new go.
  The signal handler only sets flags; it never publishes or takes output locks.
  `race --allow-reverse` is rejected by argument validation before node creation.
- A bounded scan queue retries exact-time TF for up to 0.3 s. Freshness starts at
  acquisition, not callback entry; old/out-of-order messages cannot refresh it.
  The real self check requires mounting TF. Scans remain on the planner group.
- Diagnostic tools refuse motion without odometry. quick_calib formats the actual
  missing-input records and treats /odom/filtered as optional. SIM model without
  --sim is refused even when explicitly selected.
- New NPZ files carry the cell-centre geometry version. Startup rejects absent
  version, verdict or map hashes; map rebuild is required for old artifacts.
- Simulator cleanup now includes dynamic_obstacle.py. Previously the mover
  survived simctl stop and multiple runs could drive the same entity concurrently.
  Intermediate follow runs before this repair are invalidated, not compared.
  Startup now explicitly detaches the localization/mover, waits for readiness,
  and does not wait for two foreground docker clients to time out at 60 s.
  This also changes mover phase at race start, so final smoke runs are not a
  controlled comparison with the historical batches.
- Docker reuse compares the local image ID as well as image name, checks missing
  mounts, and checks RMW_IMPLEMENTATION and ROS_LOCALHOST_ONLY.

## Validation

- Existing test_safety.py and test_obstacles.py pass.
- New test_review_regressions.py: 21 tests, including full control callbacks during
  plan replacement and reverse abortion, concurrent estop release/output, actual
  SIGTERM delivery while holding out_lock, delayed TF retry, curved sweep,
  dynamic interception, diagnostic main() refusal, path migration and mocked
  Docker reuse. Command publishers are replaced before control is invoked.
- A separate real main() process (isolated ROS domain, no go command) received
  four SIGTERMs during shutdown and exited without hanging. Its report ended
  with signal 15 and last published command (0, 0). Artifacts:
  logs/tmp/review_signal/.
- Docker shell syntax and git diff whitespace checks pass.
- Regenerated simulator path is PASS: 42.99 m, max curvature 1.396 1/m,
  body clearance 0.269 m. Saved only to ignored logs/tmp/review_fixes_path.npz.
- Final-code Gazebo Q1 smoke run (validation resumed 2026-11-10): one lap
  in 45.02 s, longest stop 0.294 s, TF age max 0.320 s, plan age max 0.565 s,
  no missing scan-time TF, no rejoin recoveries. Final command (0, 0).
  Artifacts: logs/tmp/review_resume_q1/.
- Final-code clean cross smoke run: 0 laps, stopped on blocked/rejoin_blocked,
  longest stop 19.91 s; terminated by the configured 20 s odometry stall
  timeout. TF age max 0.284 s, plan age max 1.713 s, no missing scan-time TF,
  no reverses. Final command (0, 0). The dynamic-pattern regression remains.
  Artifacts: logs/tmp/review_fixes_clean_cross/.
- Final-code clean follow smoke run after resuming: one lap in 82.18 s,
  longest stop 1.099 s, TF age max 0.328 s, plan age max 1.481 s,
  no missing scan-time TF. Final command (0, 0). Three-lap performance and
  contact-free operation are not established by this single-lap smoke test.
  Artifacts: logs/tmp/review_resume_follow/.
- logs/tmp/review_fixes_clean_follow/ had a roughly hour-long execution gap;
  plan age reached 3902 s and it hit the overall timeout. This is excluded
  from performance results. Earlier follow trials with concurrent movers are
  also excluded; a covariance refusal is a startup result, not a driving score.

## Limits

This is a correctness/safety repair, not evidence of an 18/20 static-world score
or restored cross/follow three-lap performance. The local avoidance representation
and the planner-wide budget issue remain. The 20 ms rejoin deadline and the new
arrival-time checks can reject more targets; Orin timing and vehicle dynamics
still need measurement. The simulator smoke results are single runs, not A/B
repeatability evidence. Rear trail/map fallback is still not a live rear sensor;
keep automatic reverse off for the first real run. No tag, commit or deployment
was created by this work.
