# Autonomous preflight work — IN PROGRESS

User authorization (2026-11-10): do everything possible without the real car,
prioritize near-final quality over time, continue while the session permits.
Do not silently relax stop conditions, claim perfect safety, drive real hardware,
or publish/retag an unverified revision. No automatic resumption after exhaustion
is guaranteed; this file records the handoff state.

Repository: /home/wj/LIMO_GAZEBO/ws_limo_humble, main at d4354fe, uncommitted
safety fixes in REPORT_0J.md. Original reviewed tag sim-v4-candidate=8a94256.
Baseline backup: logs/tmp/preflight_final/safety_baseline_real and
logs/tmp/preflight_final/safety_baseline.patch. Do not discard user/source work.
No AGENTS.md found. Do not spawn agents unless separately authorized.

## Current verified state

- Existing test_safety.py, test_obstacles.py and 21 new regression tests PASS.
- Final safety revision Q1 one lap 45.02 s, max stop 0.294 s.
- Follow one lap 82.18 s, max stop 1.099 s; no 3-lap/contact proof yet.
- Clean cross 0 laps, blocked/rejoin_blocked, max stop 19.91 s.
- Some older follow runs INVALID: leaked multiple movers; another was suspended
  for ~1 hour. simctl now kills movers; run_sim explicitly detaches startup and
  waits for ready instead of foreground docker timeout delays. Never reuse
  contaminated results or claim A/B against differing mover phase.
- Latest simulators stopped and sim lock free before this work phase.
- New geometry version required; built path logs/tmp/review_fixes_path.npz.

## Next work

1. Capture first infeasible cross planning scene for offline reproduction.
2. Investigate static-track velocity drift during occlusion, free-space ghost
   clearing, union-of-future-dynamic-points incorrectly treated as static walls,
   rollout/controller mismatch, collision geometry and whole-call planner budget.
3. Fix on reproducing tests, keep changes if validated; consider bounded local
   vehicle-state search only if the offset representation cannot solve geometry.
4. Add actual moving-obstacle ground-truth/contact instrumentation; current static
   world checker cannot prove no moving-box contact. Do not call lap count PASS
   without checking contact and max standstill.
5. Freeze final source and run Q1, cross/follow/shuttle 3 laps, strict two-obstacle
   generated_q2 20-world batch. Re-run affected checks after substantive changes.
6. Validate exceptions, TF/scan loss, stale plan, estop release, SIGINT/SIGTERM,
   simulator process ownership, Docker/model/path/config startup off hardware.
7. Deliver actual numbers and known limits plus only-hardware remaining checks.

## Useful commands

source /opt/ros/humble/setup.bash
python3 real/race/tests/test_safety.py
python3 real/race/tests/test_obstacles.py
ROS_DOMAIN_ID=219 python3 real/race/tests/test_review_regressions.py
bash real/race/tools/sim_lock.sh status
bash real/race/tools/simctl.sh check
LOCK_WAIT=0 bash real/race/tools/run_sim.sh TAG --mode q1 --laps 3 --duration 250 --path-npz logs/tmp/review_fixes_path.npz
WORLD=$PWD/real/race/sim_worlds/generated/dynamic.world MOVER=cross LOCK_WAIT=0 bash real/race/tools/run_sim.sh TAG --mode q2 --laps 3 --duration 300 --stall-timeout 30 --path-npz logs/tmp/review_fixes_path.npz

Use sim_lock.sh + run_sim.sh; never run concurrent Gazebo jobs. Use unique tags.
Batch runner currently needs an explicit path-NPZ option (or rebuild standard
sim path) because old NPZ lacks new geometry version; fix that before full batch.

## Work update: tracking / timing / truthful validation

- Added --debug-plans to capture first eight infeasible scenes. Inputs saved in
  logs/tmp/preflight_cross_capture/plan_debug_*.npz; replay with tools/replay_plan.py.
  The first live-infeasible scene replays as feasible at relaxed stage 2 offline;
  deadline/timing contributes. Vectorized solid-rectangle/point collision checks
  reduced same-scene replay ~62 ms -> ~25 ms, retaining the same measured clearance.
- Fixed static KF tracks drifting during occlusion; added conservative repeated
  full-cone free-space clearing. This alone still gets cross 0 laps.
- New collision.py has exact solid OBB distance including containment/crossed edges.
  test_tracking_collision.py: 6 tests pass. Existing obstacle and 21 regression
  tests passed after vectorizing checker; rerun all after next planner edits.
- Added simulator-only sim_groundtruth.py: ModelStates car=limo, all obstacle box
  poses, exact OBB contact, dense sample-motion bounds, independent standstill,
  coverage/gap checks. NOT a localization/odometry-derived contact estimate.
- run_sim now injects only a state plugin in a private world copy, starts this
  recorder, summarizes after cleanup, and exits failure if laps/contact/standstill
  or coverage checks fail. Q1 monitor smoke passed (2237 in-run samples, max gap
  .0222 s, max ground-truth standstill .240 s). Static checker also uses exact OBB.
- Active / recent run: preflight_cross_vector via run_sim (inspect lock/logs before
  starting another). Next edit is whole-call planner budget, then time-aware
  dynamic validation instead of union of predicted positions as static walls.
- New files collision.py, tools/sim_groundtruth.py, tools/replay_plan.py,
  tests/test_tracking_collision.py, PREFLIGHT_STATUS.md. Groundtruth recorder is
  included in simctl cleanup. Race JSON now includes absolute start/end times.

## Work update: dynamic/commitment and next architecture

- Added DynamicGuard.assess_motion: actual-pose time-matched trajectories, speed
  selection checked at constant and acceleration-limited motion; no forced creep
  when no positive speed is safe. Removed union of future dynamic points as a
  static wall; current dynamic points only seed lateral candidates.
- Dynamic + vector + committed profile version: preflight_cross_commit2 completed
  one lap 70.13 s, exact ModelStates contact-free certified (minimum .03395 m,
  swept lower bound .01491 m), but stopped 5.426 s -> still FAIL by rules.
- An entry-offset-anchored profile trial (preflight_cross_anchor) regressed to 0
  laps; keep this as evidence, not a claimed fix. It was contact-free but held.
  It is currently in the source and should be removed/disabled if not validated.
- Whole-call planner deadlines now monotonic, propagated through coarse search,
  fallback and rollout. Unsearched obstacles return zero caps, not unrestricted
  speed. Replay first scene ~23 ms after vectorization.
- Added committed-plan revalidation to avoid per-scan ramp reset. If a stop is
  required, producer retains the previous steering profile with zero speed caps;
  it resumes only after fresh collision validation. A consumer KeyError on absent
  plan_obs_clear was found by Gazebo and fixed. Callback errors now publish zero,
  set explicit failure reason and non-success exit status.
- Checker now uses avoidance gains, integrator leak, current integrator state.
  Added finite input checks, runtime covariance and odometry freshness/nonfinite
  stops, bumpless curvature timing across stops, neutral tick after reversing.
- New test_tracking_collision.py now 11 tests (tracking, exact OBB and dynamic
  timing). Original 21 integration regressions still PASS including runtime
  odometry/covariance stop and recovery. Add planner/monitor tests next.
- Next: implement an EXPERIMENTAL forward bounded beam/lattice local planner in
  local_planner.py, validate pure-pursuit executed paths, test behind config flag,
  compare with old offset planner. The fixed-offset representation is still a
  structural limit on apex/zigzag cases; do not merely loosen collision margins.
- Latest code backup before local integration: logs/tmp/preflight_final/before_lattice_real.
- Recent run preflight_cross_anchor is complete; inspect sim lock before next job.

## 2026-11-10 02:15 KST — authoritative continuation state

The earlier sections are historical. Do NOT restore the rejected local-planner
integration or the anchored-profile experiment. Both were removed from runnable
source after regression/contact. Copies are in ignored
logs/tmp/preflight_final/rejected_lattice/.

New confirmed simulator geometry defect: 0.19 m was only the BODY BOX, not the
whole robot. The .24 m wheelbase, .045 m wheel radius and .045 m wheel length
require length >= .24+2*hypot(.045,.045)=.3673 m for every steering angle.
Both default configs now plan with a .37 x .31 m simulator envelope. Real sizes
remain .322 x .220 pending actual measurement. precompute --sim now uses sim
sizes (previously used real sizes); NPZ records body_length_m/body_width_m and
startup requires a path covering the current body. Old NPZ must be rebuilt.
NEW artifact: logs/tmp/preflight_whole_vehicle_path.npz, PASS42.99 m,
max kappa1.396, whole-vehicle clearance .2236 m. Use this path going forward.

New actual PHYSICS contacts recorder: tools/sim_groundtruth.py starts
`gz topic -e /gazebo/<world>/physics/contacts -u` and records EVERY physics step,
including wheels. It ignores floor/wall for obstacle-rule contact. Complete
physics stream with step gaps <= configured max_step_size is required to
certify an obstacle run; legacy body-only no-contact claims do NOT certify the
whole car. Body rectangle distances remain diagnostics. Tests cover wheel-only
contact and absent contact stream. simctl also cleans these gz subscribers.
Current cross recorder: >28000 steps, maxsim gap .004 s, max lag .004 s,
zero obstacle contact events so far. Do not claim pass until full summary.

Runtime additions since original safety repair:
- interruptible os.read/select keyboard and joined shutdown (actual SIGTERM
  process test found CPython abort from daemon input() holding stdin buffer).
- invalid scan geometry/mostly NaN/zero/-inf stops; +inf no-return accepted.
- odometry freshness uses acquisition stamp as well as arrival.
- bounded asynchronous AMCL stationary update during covariance hold; no bypass
  or initial-pose reset. Real process synthetic recovery test passes.
- immutable pose/index/measured speed/curvature/integrator input tuple per plan,
  captured before clustering; plan age includes pose acquisition time as well.
- first_drive_PRO.yaml: every mode capped .20m/s, reverse off. README no longer
  instructs checking out the older tag or claims tracking is absent.

Latest tests: test_safety, test_obstacles, 25 review regression tests,
11 tracking/dynamic tests, 9 instrumentation/verdict tests. Latest process-level
19 checks use no /clock, synthetic ROS inputs only, domain224, localhost-only.
logs/tmp/preflight_faults_whole/ is final-body-metadata rerun (inspect its result).

Active job: logs/tmp/preflight_wheels_cross, run_sim session12208, 3 laps
requested, .37 simulator envelope + real physics contacts. Lap1 70.14 s so far.
The earlier acceptance orchestrator parent was deliberately stopped before this
geometry correction; its Q1 result (3laps, max GT stop .340s) is historical.
No batch is queued behind the current cross. Inspect sim_lock and process list.
Next: finish this run, then final Q1/follow/shuttle3laps and all20 generated_q2
worlds with current source and new path. Use stall-timeout8 because a hold past
5 s already fails rules; label this early failure cutoff when comparing history.
Freeze runtime source for the full batch; no tuning under an active batch.

No commit, push, tag, or real device motion has occurred. User wants sustained
work, near-final quality, and all off-hardware work completed. Do not report
"only hardware left" if obstacle software still fails. Keep actual failures.

## 02:27 KST update — new final-freeze candidate

- Process-level fault suite now25 checks: earlier19 plus actual native diagnostic
  processes, odom-loss abort, repeated SIGTERM in ackermann_test and quick_calib.
  logs/tmp/preflight_faults_diagnostics/fault_test.json PASS. Diagnostics preserve
  ROS context until final zero, block stale-stamped/absent odom and nonfinite
  commands during motion. Repeated signals cannot interrupt final zero burst.
- Whole-car cross (preflight_wheels_cross) completed1lap, then physical obstacle
  contact at t98.327 s: commanded .20m/s while mover still classified static;
  first dynamic_stop at98.273s, too late for deceleration. Confirms a classifier
  delay, not merely localization: pose error before contact .03m. Physics stream
  complete at4ms, all-link contact confirmed. Maxstop7.85s, FAIL.
- Added conservative motion_hint for confirmed sustained velocity BEFORE the
  .30m static-displacement threshold. Keeps static occupancy AND adds moving
  hypothesis to planner/guard/recovery. Unobserved static hints expire after.5s.
  New tests: slow crossing before classifier gate, static centroid jitter;13
  tracking/dynamic tests pass. No forced creep or margin relaxation introduced.
- Active: preflight_hint_cross, session44301/run_sim PID421910. Current /clock
  remains10Hz for this run. It finished lap1 61.93s; later result pending.
- Found Gazebo /gazebo publish_rate=10.0. Measured tick p99~.101s despite requested
  30Hz; simulator-clock delivery silently limited the control timer. run_sim now
  sets /gazebo publish_rate100.0 BEFORE localization/race on FUTURE runs and
  requires successful setting. Do not change clock halfway through active run.
  Need Q1 + dynamic3 + static20 after this simulator fidelity correction.
- Prior acceptance script parent was stopped before the geometry/hint corrections;
  interrupted preflight_complete_follow is not a valid result. No batch queued.
  Final physics-equipped Q1 before motion_hint:3laps, maxstop.340s, full4ms stream.
- First-drive profile also caps diagnostic default/fast speed and stop-test speed
  at.20m/s. Existing Docker identical-image aliases no longer falsely refuse;
  actual image ID/mount/transport mismatches still refuse (mock regression).

## 2026-11-10 10:13 KST — resumed, durable frozen full suite

User said "다시 ㄱㄱ" at 10:10. No old simulation remained. The prior
preflight_final100_follow was INVALID: editing the active bash harness changed
its not-yet-read tail, causing an unexpected-EOF error. Do not reuse that result.
Bash syntax now passes. Runtime parameter set changed only the declared clock
value, not its timer. FIX: supply clock.yaml as params_file at Gazebo STARTUP.
Smoke preflight_clock_init_smoke confirms252 ticks in~8s including settle,
versus~80 at10Hz; p99 .0629s in the short smoke. Full suite will measure timing.

A frozen, independent source/fixtures snapshot is now at:
logs/tmp/preflight_frozen_20261110_1011/
Contains real/, docker/, simulator envelope source xacro, static/default worlds,
all map fixtures, artifacts/path.npz with metadata redirected to FROZEN map files,
and freeze_manifest.json with file SHA256s. Do NOT edit this snapshot.

Durable tester (nohup, no LLM required while running):
logs/tmp/preflight_results_1011/runner.py
PID450864 at launch. Current phase/state and childPID:
logs/tmp/preflight_results_1011/state.json
logs/tmp/preflight_results_1011/runner.log
It has already passed all5 suites and all25 process checks, then runs Q1,
cross/follow/shuttle3laps, then all20 strict two-obstacle worlds sequentially.
Results tags preflight_frozen1011_q1/cross/follow/shuttle/static_00..19 under
ORIGINAL logs/tmp, static20.csv in the results dir. It uses the shared ORIGINAL
sim_lock via SIM_LOCKER, WORKSPACE_ROOT points to original Gazebo installation,
but all Python/harness/diagnostics/config scripts come from the frozen tree.
Both optional test-only root overrides now exist in run_sim and batch_run.
All path arguments are absolute, avoiding frozen-root inference mistakes.

Last instrumentation enhancement: GT lap progress is now independently measured
from actual ModelStates against the fixed circuit transformed by mapping_start,
never AMCL. Allowance is front envelope extent+one cell, bounded .25m; reports
exact progress as well. Missing lap proof cannot pass. Preflight tool tests10.
Retro-check final100_Q1: actual progress3.0025laps, maxstop.340s, PASS.

Do not modify runnable scripts during this batch. Work-tree docs may be updated.
After results, audit/archive exact snapshot, write REPORT_0K.md with actual
metrics, compare runtime hashes, and prepare a source+patch bundle without
commit/push/tag/deployment. No real hardware motion has occurred.

Deferred audit observations to resolve AFTER frozen batch (do not silently lose):
1) decide_speed retains a legacy forced-creep branch when dyn_verified is absent;
   production assess_motion always sets it true, so current driving never takes
   it. Remove the unused unsafe bypass and pin that any dynamic stop stays zero
   regardless of held duration/missing metadata; production behavior equivalent.
2) diagnostic Rig now rejects missing/stale odom, but _odom currently refreshes
   valid age even if pose/twist values are nonfinite. Stop/abort such diagnostic
   motion too; test with real callback+fake publisher or native isolated process.
3) Docker CUR_IMAGE name lookup became unused after allowing identical-ID aliases;
   harmless cleanup only, not a reason for more driving regression.

## 10:26 KST — post-freeze safety audit in ORIGINAL working tree only

The immutable1011 simulator snapshot/batch remains untouched and is now in
static20. Q1 PASS3 actuallaps, maxstandstill.2604s; cross FAIL0 with contact;
follow FAIL2 actuallaps without contact but standstill7.82s; shuttle FAIL0.
Check state.json for final metrics and progression.

Original source received small additional safety changes, distinct from snapshot:
- Removed UNUSED legacy decide_speed branch that let dyn_stop expire into creep
  when motion_verified metadata absent. Production assess_motion always has
  motion_verified=True, so simulated runtime decisions are unchanged. New test
  checks missing/false/true metadata all stop. Positive creep still needs an
  explicitly safe assess_motion speed result, never timeout override.
- Real-only status monitor: immutable(status,receipt_time) input, holds on missing
  required status, age>1s, non-Ackermann mode, error code or bad/low battery.
  Simulation branch skips this, so frozen benchmark behavior is unchanged.
  Full real-mode control callback tests drive->stop for5 fault cases->recover.
  Native fault fixture now explicitly disables required status in a private test
  config (no driver exists); default real configs still require it.
- Diagnostic _odom refuses nonfinite pose/twist or invalid quaternion and stale
  stamps, so publish aborts with zero before motion on corrupt odometry.
- validate_safety_keys now rejects explicit NaN/inf/zero watchdogs/body sizes and
  invalid config/mode container types before node creation. Missing OPTIONAL
  keys still use existing safe defaults; normal defaults and first-drive profile
  pass. Root/model defaults unchanged. Additional test proves Session refusal.
- Removed unused Docker Config.Image lookup. Alias-ID behavior remains tested.

Latest original-tree checks: logs/tmp/preflight_release_checks (28 regressions,
plus13 tracking and10 verifier tests, original safety/obstacles). Inspect results.
Native postfreeze25-process-check rerun: logs/tmp/preflight_postfreeze_faults,
PASS, run after status gating addition using fixture-only config. A final native
rerun after all audit edits is reasonable; do not repeat full driving tests for
these real-only / pre-start validation / unreachable legacy branch changes.

Still no release report0K or source bundle yet: wait for all20 results, record
original-vs-frozen differences honestly, package original validated fixes with
SHA256s, no commit/push/tag. Current candidate is not full obstacle-race-ready.
A second local-planner experiment may be explored only in a separate ignored
copy and adopted only with executed-trajectory and all-link contact evidence.
The first rejected beam search used the old incorrect body box and10Hz control;
its motion search also pruned early detours without an obstacle-aware heuristic.
A better offline candidate would use a bounded local Dijkstra obstacle-distance
heuristic to guide vectorized vehicle-state beams, with reserved PP validation
budget, full .37m envelope, initial speed/deceleration checks, no reverse, and
correct100Hz startup clock. Do not casually graft it into stable source.

## 10:45 KST — actual-command dynamic guard and queued FULL second suite

Found a CONFIRMED active dynamic bug, so these ORIGINAL changes affect sim too:
process_scan predicted at mode speed.8 while actual plan could cap to.2. Fast
crossing safety does NOT imply slow crossing safety. Added a reproducing test
(fast.8 safe, actual.2 unsafe in the same moving-object scene).
- Producer now requests min(path_speed,mode_speed,plan_cap), with floor/gain/hard
  caps applied; it no longer validates mode maximum when executing a slow plan.
- Every POSITIVE final control command with moving hypotheses is revalidated on
  its CURRENT actual pose, selected final speed, route/lookahead/avoid gains and
  integrator. Checks constant and acceleration-limited(.6) trajectories.12ms
  budget; missing result/timeout stops, never permits an unchecked command.
- Rejoin's global-path dynamic verdict may be replaced only for a reachable
  separately validated fixed-target rejoin with actual geometry present; final
  command validation then checks that specific rejoin path and final speed.
- Pure helper moving_trajectory_safety factors the existing solid-body/time
  matched moving-circle check, retains close-object escape monotonicity, enforces
  radius>=.1 consistently and fails nonfinite/negative-radius data closed.
- Checker now accepts exact controller lookahead-speed and avoid-gain selection;
  old defaults unchanged. Fixed-target rollout can optionally cover the entire
  2s horizon/deceleration with stopping at target, without falsely requiring a
  partial dynamic check to reach the target. Reachability validator defaults
  remain strict. New control callback tests cover actual collision, timeout zero,
  recovery and producer's requested.2 cap. Existing27/28 tests still pass.
- Original tests now28 regression cases,14 tracking/dynamics,10 verifier cases,
  original122 safety checks and obstacles suite. All PASS in
  logs/tmp/preflight_command_guard_final_checks/. Native25 process checks PASS
  in logs/tmp/preflight_command_guard_faults/ (just before min-radius consistency
  cleanup); the queued frozen suite reruns native against final copied source.

New immutable candidate snapshot:
logs/tmp/preflight_commandguard_20261110_1045/
Contains current ORIGINAL runtime/diagnostics/config/harness, exact fixtures,
artifacts/path.npz redirected to frozen maps, freeze_manifest.json. DO NOT EDIT.
New durable runner PID463988 waits for baseline20 to FINISH, then performs all
unit +25native checks +Q1/cross/follow/shuttle3laps +ALL20 statics sequentially:
logs/tmp/preflight_commandguard_results/state.json
logs/tmp/preflight_commandguard_results/runner.log
Tags: preflight_cmdguard1045_q1/cross/follow/shuttle/static_00..19.
This supersedes the earlier note that post-freeze changes are sim-equivalent.
Baseline remains useful A/B evidence but is NOT qualification of this new guard.

One baseline infrastructure failure: static_03(seed004) reports Parameter not
set at startup, no race ran. Cause: /gazebo node exists briefly before declaring
publish_rate. New harness retries query8 times rather than treating first unset
as permanent failure. Batch now saves harness stdout per run. Do NOT count this
as contact/pass or a driving score. Candidate20 will retry this world normally.

Automatic continuation is now ACTUALLY configured, not just a handoff note:
Codex thread heartbeat automation id=limo, name LIMO 최종 검증 이어가기,
ACTIVE hourly, destination this thread, created by automation_update tool per
user's request to keep working after quotas/time interruptions. It checks these
state files, avoids duplicate jobs, preserves frozen sources, continues fixes,
and pauses itself after final completion or explicit user stop. It doesn't
consume a usage reset or detect the exact quota reset moment. Local host/app
must remain available. Do not create another duplicate automation. View/update
this existing id when eventually pausing it.

Offline-only experiment: logs/tmp/kinodynamic_v2/real/race/local_planner.py with
obstacle-aware Dijkstra heuristic guiding vectorized forward vehicle-state beam.
8 pure tests PASS with.37x.31 body. Narrow two-obstacle zigzag solved offline:
120ms budget ->~88ms,3.60m route validated by PP constant+accelerating rollouts.
No controller integration yet; NOT production, NOT on either automated suite.
If actual-speed guard still fails acceptance, this is a concrete next candidate
for fixing the structural offset limitation. Keep lab source separate and opt-in
sim-only; do not adopt just because an offline route exists.

## 2026-11-10 11:45 KST — user requested current status

Baseline1011 full suite FINISHED: static9/20 pass (seed004 infrastructure/no race,
so distinguish that unknown startup case), Q1 PASS3, cross/follow/shuttle FAIL.
The commandguard1045 full suite is STILL RUNNING (runner463988,batch482054).
Latest completed statics11/20: ONLY2 pass (004,005), no physical contacts on those
11 completed static worlds. World012 currently running. This is a PERFORMANCE
REGRESSION and must not be called a final qualified build.
Commandguard dynamics: Q1 PASS3 actuallaps,44.17/43.51/43.55s,maxstop.300s;
cross FAIL0laps WITH physical contact,maxstop7.982s;
follow FAIL0laps NO contact,maxstop7.762s;
shuttle FAIL0laps NO contact,maxstop7.787s.
All contact coverage complete. Old guard had follow2laps, so this regresses too.

A sampled failing static006 log: rejoin_blocked259 rows,
dynamic_guard_timeout62 rows, dynamic_actual_blocked3, dynamic_stop3. These are
observed symptoms; don't assert a single causal root before replaying. The new
12ms final-command prediction can time out under live workload despite unit
success. Adding safe stops alone is not a successful autonomous planner.

Next: let immutable1045 batch finish, preserve all results. Diagnose/replay
control-state/route handoff and real-time budget; don't relax safety to improve
score. Compare against preserved1011. Do NOT deploy or tag the1045 candidate.
The user has just been told transparently this remains software work, not only
real-car verification. No REPORT_0K/final bundle exists yet. Hourly automation
id=limo remains ACTIVE to continue work, not report completion prematurely.

## 2026-11-10 12:47 KST — authoritative continuation, heartbeat limo

Prior status sections are historical; latest state below. No release/real motion.
1045 full candidate FINISHED: static4/20 PASS, Q1 PASS3; cross/follow/shuttle FAIL.
Cross physical contact; other dynamics no contact but >5s standstill. Do not call
this qualified. Results unchanged; REPORT_0K.md now records actual measurements.

Reproduced tiny-NumPy/GIL contention in 12ms final guard. Added scalar-equivalent
TrajectoryChecker.rollout_fast, preserving all PP/accel/wrap/margins/budgets.
216 combinations of2s/9s trajectories agree within1e-12. Exact12ms concurrent
benchmark: old4/40 complete, fast40/40 (max26.38->1.26ms).
logs/tmp/preflight_fast_rollout_deadline.json and *_contention.json;
real/race/tools/benchmark_rollout.py reproduces. Original now uses fast in planner
AND control, but control-only vs all-fast snapshots must NOT be conflated.

Completed frozen1155 CONTROL-ONLY fast screen:
static006 PASS3actual laps, no physics contact, maxstop1.100s, guard timeouts0
(compared with1045 0laps/timeouts62); static007 FAIL0/no contact/7.782stop;
cross FAIL0/no contact/7.842stop; follow FAIL0/no contact/7.803stop.
All physical contact coverage complete. Cross's no-contact is NOT an autonomous
pass. All-fast1220 seed007 still FAIL0/no contact/maxstop7.803, now blocked plan.

Offline saved static007 input: rejoin2.5s rejects all;5s validates a.929m target
at.3m/s with same geometry, reach requirement and margins. Isolated config5s
experiment uses frozen1155 code, config in preflight_rejoin5_retry_results:
seed007 PASS3/no contact/maxstop.681s (NO rejoin events, do NOT attribute its pass
to horizon change); seed001 PASS3/no contact/maxstop2.581s (rejoin events present).
Both runners FINISHED. Original attempt preflight_rejoin5_results was interrupted
before race startup, orphan sim cleaned; marked infrastructure unknown, not pass.

New runtime fixes in ORIGINAL and next frozen source:
- rejoin final cap survives v_min and gain;
- scalar clipping for target prediction;20ms candidate deadline propagated;
- solid-rectangle current obstacle distance, fail closed on calculation error;
- zero-contact rejoin path cannot pass close-escape tolerance;
- every positive rejoin command rechecks actual selected speed+accel trajectories
  against STATIC walls/points as well as moving circles, 12ms hard budget;
- require_reach=False prediction no longer freezes instantly at first target:
  commanded speed continues past it, checking hazards beyond the target;
- default PRO/LIMO1/first_drive and fallback rejoin horizon5s (candidate only).
Regression tests31, tracking/dynamics15 (incl216 equivalences), verifier10, original
122 safety checks+obstacles all PASS. Frozen native25 process fault checks PASS.

ACTIVE immutable candidate:
logs/tmp/preflight_rejoinfinal_20261110_1246/ (DO NOT EDIT)
Runner PID513114, tool session40352, state:
logs/tmp/preflight_rejoinfinal_results/state.json
Checks+native fault25 PASSED, waited for isolated comparison, now sequential
screen static007/static006/follow/cross/shuttle/Q1, requested3actual laps each.
Tags preflight_rejoinfinal1246_<name>. Before any new sim inspect this state,
actual ps and shared lock; do not duplicate. Keep this screen's source fixed.
Current original runtime equals this candidate; only reports changed afterward.

Checkpoint bundle (NOT QUALIFIED, NOT final):
logs/tmp/preflight_checkpoint_1246/{source.tar.gz,changes.patch,SHA256SUMS,SCOPE.json,PATCH_CHECK.json}
All manifest hashes checked; full patch applies cleanly to HEAD in temporary dir,
62 managed/new files byte-identical to frozen source. Untracked sources included.
Source tar sha256 83e2d36d5f41137ed288bc2b043608359bf17f1f127afcb66451777949530566.
No commits/pushes/tags/deployments. REPORT_0K.md is explicitly IN PROGRESS.

Remaining: actual new six-case results; full static20/repeats after acceptable
screen; fix any reproduced failure without relaxation. Seed007 all-fast blocked
scene03 replay currently has NO reachable rejoin target even with5s and alternate
offsets; do not assume starting rejoin on blocked plan will fix it. Triggering
unconditional motion would be unsafe. No such trigger change was implemented.
Experimental kinodynamic_v2 remains ONLY offline, not integrated. Possible needed
work: richer forward route acquisition/planning rather than just offset shifts.
Hourly automation id=limo stays ACTIVE. Notify meaningful progress; don't claim
final completion or hardware-only remaining. When truly finished/user stops,
update existing automation rather than creating another.

## 2026-11-10 12:54 KST — latest blocked-plan recovery candidate

NEW ORIGINAL source differs from frozen1246 now; DO NOT confuse their results.
1246 screen: static007 FAIL after2actual laps/no contact/maxstop7.803s;
static006 PASS3/no contact/maxstop.2795s. Runner513114 continues follow/cross/
shuttle/Q1 unchanged. Same state path preflight_rejoinfinal_results/state.json.

New confirmed deadlock: latest1246 seed007 final plan_debug_07.npz has a safe
reachable target idx592 on retained offset. Replay with original target picker:
.187m away, .756ms, actual constant-speed+accel static clear .432/.431m,
wallclear .40/.45m. The car's error relative to retained offset is only~.032m,
so existing rejoin trigger never explores it despite impossible nominal plan.
This is DIFFERENT from earlier allfast1220 scene03 which had no safe target.

Implemented a narrowly gated recovery trigger in original:
- current cap0 AND explicit infeasible info, fresh plan/scan/TF required;
- starts existing FULLY checked forward rejoin even with low tracking error;
- do not hand back into the same blocked nominal plan merely because error low;
- target reachability, whole-route collision checks, final-speed static+moving
  guards, deadlines, estop, stale-input stop, reverse-disabled defaults unchanged;
- no available safe target => remain0. No unvalidated creep/forced release.
Events identify cause blocked_plan vs tracking_error.
New callback checks prove stale plan/scan do not trigger; state-machine test
proves low-error recovery persists until destination nominal plan is healthy.
32 regression tests,15 tracking/dynamic,10 verifier,122 original+obstacles PASS
in logs/tmp/preflight_blocked_recovery_final_checks/.

New IMMUTABLE candidate, latest runtime exactly original:
logs/tmp/preflight_blocked_20261110_1254/ (DO NOT EDIT).
QUEUED runner PID517315, tool session76947:
logs/tmp/preflight_blocked_results/state.json
checks PASS, native25 in progress at12:54; then explicitly waits for runner513114
fixed1246 screen to finish. It will NOT start a second Gazebo concurrently.
Then same six-case screen static007/static006/follow/cross/shuttle/Q1.
Tags preflight_blocked1254_<case>.
ONLY IF all six return actual verified PASS, automatically continue full static20
with tags preflight_blocked1254_static_00..19 and static20.csv in results dir.
Any failure stays failed and prevents that expensive full20 qualification run.
Runner exceptions are in state phase=error; inspect actual processes before retry.

Current report real/race/REPORT_0K.md is IN PROGRESS, not final qualification.
Checkpoint1246 source.tar.gz/patch stays available but does NOT contain this new
blocked-plan trigger. Build a new final bundle after accepting a fixed source;
do not silently relabel1246 as current. No commit/push/tag/deploy or real motion.
Automation limo stays active; continue analysing real results, not just unit PASS.

Offline-only extra investigation: kinodynamic_v2 could not produce a PP-valid
route for earlier allfast1220 scene03 at speeds.15/.2/.3 and budgets120/250ms.
Do not assume that experimental planner is ready to integrate; it remains unused.
Useful offline scripts in ignored logs/tmp: replay_rejoin.py,
check_static_command_speed.py. Replays of available positive-cap static scenes
had .2 input and .2 caps; no new static speed mismatch proven by those samples.

12:55 update: blocked1254 frozen native25 PASSED too; runner517315 now waits
for fixed1246 screen. All frozen1254 manifest hashes rechecked unchanged.

## 2026-11-10 13:10 KST — external driver stop fix prepared, screen continues

1246 fixed six-case screen FINISHED (runner513114 exited):
seed007 FAIL2actual laps/no contact/maxstop7.803s; seed006 PASS3/.2795s;
follow FAIL1/no contact/7.8629s; cross FAIL0 WITH physics contact/7.7624s;
shuttle FAIL0/no contact/7.8031s; Q1 PASS3/no contact/1.0605s.
Cross contact is confirmed body+rear-right-wheel vs mover_1 at run t30.282s.
Last positive command t28.4499: stopped1.832s BEFORE contact, independently
observed in actual ModelStates. Obstacle moved into stationary car. Do NOT
explain this as missed braking alone or treat stop=collision safety. AMCL loss
AFTER impact is not evidence that localization caused the first contact.

1254 fixed screen ACTIVE, runner517315 (tool session76947), same state path:
logs/tmp/preflight_blocked_results/state.json
seed007 PASS3actual/no physics contact/maxstop.2603s, complete contact coverage.
NO rejoin events in this run: passing once does NOT prove the new trigger caused
its recovery. Current phase static006, then follow/cross/shuttle/Q1. It runs
static20 only if all six verified PASS. Do not duplicate or edit fixed source.
Original runtime still equals frozen1254; only docs and new off-hardware driver
patch tools were added since. No new race runtime edits this heartbeat.

NEW confirmed REAL DRIVER defect, separately prepared and tested:
User-named upstream minho0/limo_basic fixed commit
 e6b9adf87b868655089f5916e0fd7f83b77aa43e
source limo_ros2/limo_base/src/limo_driver.cpp (downloaded exact pinned source).
At429 stop0/0 -> NaN steering ->392 int16 cast undefined. GCC sanitizer on actual
extracted methods reproduces nan-not-representable short int. Python finite0
publisher and Gazebo adapter tests do NOT cover this driver-internal error.
Do not claim actual vehicle accelerates; defect is undefined stop steering data.

New real/diag/driver_patch/{limo_driver_safety.patch,SOURCE.json,VALIDATION.json,README.md}
prepared for that exact EXTERNAL driver checkout. NOT APPLIED to robot/host or
current repository src/. It handles near-zero stop, straight0yaw, nonfinite
Twist, and out-of-range/nonfinite serial payload by full zeros, preserving normal
Ackermann/radius/inner-clamp/reverse semantics. Source+patch SHA in SOURCE.json.
New real/diag/check_driver_contract.py reads actual geometry/calibration constants
from --header (2.47 scale) and extracts actual callback/steer/serialization code
into a g++ sanitizer test with an in-memory serial sink. NO device/node launch.
Exact-header tests: original10/21 PASS, patched21/21 PASS; normal curve numeric,
forward/reverse signs, saturation, invalid input and serialization verified.
Evidence logs/tmp/preflight_driver_contract/{before_exact,after_exact}/result.json.
Patch applies cleanly in temporary source copy and yields exact tested hash.

Full upstream limo_base ROS2 Humble package also BUILT successfully in isolated
x86_64 build/install dirs (13.6s), using local existing message dependencies:
logs/tmp/preflight_driver_contract/source_checkout (sparse clone, exact pinnedHEAD)
logs/tmp/preflight_driver_contract/build_log/latest_build
logs/tmp/preflight_driver_contract/install (DO NOT source into simulation or run).
Binary was NEVER executed. Original install/ and active Gazebo unchanged.
Jetson ARM build/actual serial/firmware timeout still UNVERIFIED. No deployment.
Driver patch has no proven independent firmware command-timeout; hardware test
still needs wheels-up command-loss check. Do not weaken runtime status checks.

Standalone driver patch SOURCE kit+21case evidence metadata:
logs/tmp/preflight_driver_contract/driver_patch_kit.tar.gz + SHA256SUMS + kit_manifest.json
kit SHA256 672baf1c5a048664ae647254487667ab5eef8e03a3c3e28188e64ca2012f187c.
No ARM/x86 executable distributed in kit. This is a prepared patch, NOT robot fix.
REPORT_0K.md includes upstream link, exact findings, current measured screen.
README now clarifies --force cannot bypass runtime required vehicle-status and
points to external stop patch before first controlled hardware procedure.

Next: finish1254 screen and investigate remaining dynamic contact/standstill.
Do not change safety margins or instantaneously release dynamic stops. If zero
trajectory also collides, need earlier safe forward route acquisition, not just
more conservative stopping. Frozen1254 already tests blocked-plan recovery;
inspect its actual dynamic results before designing another behavior change.
Final race-source bundle not ready; checkpoint1246 is historical, external patch
kit is separate. Automation limo ACTIVE; still software failures to address.

Last actual check 2026-11-10T13:09:27.937420: runner517315 phase=follow; jobs=[{'name': 'checks', 'exit': 0}, {'name': 'faults', 'exit': 0}, {'name': 'static007', 'exit': 0}, {'name': 'static006', 'exit': 0}].
1254 seed006: pass=True, actual laps=3, physics contact=False, maxstop=0.24001097679138184s.

## 2026-11-10 14:10 KST — latest candidates and queued diagnostic20

1254 screen FINISHED: static007 PASS3/.260s, static006 PASS3/.240s, Q1 PASS3/.320s;
follow FAIL1/no contact/maxstop7.802s; cross FAIL1/WITH contact/7.926s;
shuttle FAIL0/WITH contact/7.770s. All actual pose/physics coverage complete.
New trigger DID execute in dynamics, but didn't solve them. Cross/shuttle first
contact2.70/3.31s AFTER last positive command; obstacle entered a stationary car.
No full20 was run by that runner because its dynamic screen failed.

NEW confirmed selection deadlock fixed in ORIGINAL:
rejoin_picker accepted first target based only on getting TO it; final guard
predicts ongoing speed AFTER it and may block forever without trying target2.
Pure actual geometry repro obs(.7,0), target1(.08,0): nominal gap.455m but actual
2s continued trajectory contacts. Target2(.65,.7) reachable+continued clearance
.110m meets existing .100m margin. New rejoin_future_is_safe checks constant and
accel trajectories against STATIC+MOVING geometry per candidate, tries next on
failure, same20ms deadline. Final independent12ms actual command check remains.
Uses snapshot scan age for moving forecasts instead of max pose/scan age.
33 regression checks passed including actual target1->target2 selection.

Immutable1359 snapshot:
logs/tmp/preflight_target_20261110_1359/ (DO NOT EDIT)
ACTIVE runner531034/toolsession84127, state preflight_target_results/state.json
follow FAIL0/no contact/maxstop7.822s; cross FAIL0/no contact/7.783s;
shuttle FAIL0/no contact/7.787s; Q1 PASS3. At14:07 phase static007, then static006.
These failures remain failures; no-contact does not pass autonomous rules.
It retains six-case screen and conditional static20 if all passed (not possible
now); let the fixed screen complete; do NOT edit its source or runner.

NEW next planner fix in ORIGINAL (AFTER1359 freeze), proven on actual saved input:
Existing _coarse_fine only finely searched geometric-clearance maximum and kept
ONE offset per side. Real follow plan_debug_01 input has valid-.52 offset that
was excluded while wider candidates' PP rollout hits wall. Search now walks .04m
offsets from small magnitudes and retains first feasible AND best clearance per
side. Balanced shortlist still at most4, same45+30ms budgets, same stage margins,
same steering/model checks, dynamic speed selection and final guard. No weakening.
Offline existing budget found stage0 valid-.52 in~11ms: obs.2167/wall.3041m vs
required.20/.05. Plan cap.619 is NOT dynamic-safe by itself: unchanged dynamic
assessor selected.464m/s after checking it. Don't claim arbitrary speed safe.

Actual input fixture52KB now real/race/tests/fixtures/follow_offset_search.npz,
provenance+SHA in fixtures/README.md. New regression fails against unchanged old
frozen1359 obstacles.py and passes with new planner. Original tests PASS:
regression33, tracking16 (incl216 equivalence cases and actual scene), verifier10,
original safety122 + obstacles. logs/tmp/preflight_search_entry_checks/ includes
before_regression.json. Development exploration in logs/tmp/replay_search_entries.py
and explore_offset_candidates.py / preflight_offset_exploration.json.

LATEST immutable source:
logs/tmp/preflight_search_20261110_1405/ (DO NOT EDIT)
QUEUED runner535634/toolsession10221, state preflight_search_results/state.json
unit+native25 PASSED. Waits for runner531034 fixed1359 screen to FINISH, then
follow/cross/shuttle/Q1/static007/static006, 3actual laps each.
Tags preflight_search1405_<case>. If all PASS, runner itself does fullstatic20.
Original runtime equals1405 now; only reports/handoff updated afterward.

ADDITIONAL finite diagnostic20 queued, to measure static performance even if
1405's dynamics fail (NOT qualification and never overrides failed screen):
runner PID printed by state logs/tmp/preflight_search_static_diagnostic_results/state.json
(toolsession79029), waits for535634 to FINISH, checks its tests+faults passed.
If535634 already ran static20, it SKIPS duplicate. Otherwise sequential seed1..20,
with SAME frozen1405 harness/code/artifact/config/shared lock and --debug-plans.
Tags preflight_search1405_diagstatic_00..19. CSV static20.csv and atomic state.
This avoids spending another hour only knowing2 static worlds. Do not launch a
fourth job: current simulation is1359;1405 screen and diagnostic20 wait in order.
Watch actual PIDs+lock before anything; phase=error requires manual inspection.

LATEST CHECKPOINT bundle (not qualified/final):
logs/tmp/preflight_checkpoint_1405/{source.tar.gz,changes.patch,SCOPE.json,PATCH_CHECK.json,SHA256SUMS}
All frozen hashes checked; full patch (including untracked sources AND binary
fixture) applies to cleanHEAD temporary copy;69 managed/new files byte-identical
to frozen1405. External .patch file's original whitespace context triggers only
nested patch-format whitespace warnings, not failed application; preserve it.
source.tar.gz SHA cde5fbeb55dce0188538d31121ccd5b4099649e47767743aa6ec5993620a3dec
changes.patch SHA12d78ceba67a4fcac9176db33001a96bed048b00e58a26fc807e669d8011c840
This checkpoint includes the separately prepared EXTERNAL driver stop patch kit
under real/diag/driver_patch and actual method test tool. Still NOT applied to
robot, NOT ARM tested; x86fullROS build+21sanitizer tests are prior verified.
No commit/push/tag/deployment or real vehicle motion. REPORT_0K stays IN PROGRESS.

Next after results: target selection guard alone regressed dynamics to0laps but
removed contact in those3 measured runs; now see if route candidate diversity
prevents getting trapped BEFORE dynamic stop. Don't relax stop/clearance. If no
improvement, replay failed actual inputs/route handoff, consider richer forward
route planning only with full PP execution validation. Experimental kinodynamic_v2
remains unused and not ready. Full final source and qualification not achieved;
automation limo remains ACTIVE for software work, not hardware-only remainder.

Last actual check 2026-11-10T14:09:45.162287 preflight_target_results pid531034 phase=static007

Last actual check 2026-11-10T14:09:45.162413 preflight_search_results pid535634 phase=waiting for fixed1359 screen

Last actual check 2026-11-10T14:09:45.162497 preflight_search_static_diagnostic_results pid537045 phase=waiting for fixed1405 screen

## 2026-11-10 16:23 KST — authoritative heading and raw-scan shield state

All earlier1405 batches FINISHED. Baseline-required1011 and commandguard states
also remain FINISHED. 1405 full static20:10 PASS/10 FAIL; PASS seeds
1,2,4,5,6,7,9,13,15,17. Seed3 completed3laps but maxstop7.343s =>FAIL unchanged.
Seed12 physical front-right-wheel contact =>FAIL. All20 physics+pose coverage
complete. Full CSV+summary.json in preflight_search_static_diagnostic_results.
Other failures seeds8,10,11,14,16,18,19,20 standstill/incomplete. Not qualified.
1405 dynamics follow0/no contact/7.842s; cross1/WITH contact/11.983s;
shuttle0/WITH contact/6.506s. Do not hide these by later trials.

NEW confirmed handoff defect and fix (original AFTER1405):
follow handoff at60.59s with only lateral error checked, heading~.9rad; speed
jump.3->.8, .77s later crossed to opposite error.368 and stuck. Added offset-path
TANGENT heading criterion (.25rad default) for returning to normal control.
No return for NaN/inf/degenerate tangent; small error alone not sufficient.
PRO/LIMO1/first_drive config + validator updated, regression includes large
heading while on-path, later aligned return. Wrap/cyclic indices handled.

IMMUTABLE heading1601 candidate:
logs/tmp/preflight_heading_20261110_1601/ (DO NOT EDIT)
ACTIVE runner568500/toolsession40975, state preflight_heading_results/state.json.
Eight-case screen follow,static012,static008,cross,shuttle,Q1,static007,static006.
follow VERIFIED PASS3actual laps, NO physics contact, maxstop1.46046s, complete4ms
contact coverage; body-box diagnostic min.42086m. One trial, not repeat proof.
static012 FAIL0/no contact/maxstop7.803; static008 FAIL0/no contact/7.823;
cross/shuttle FAIL (read their summaries); Q1 PASS3; static007 PASS3.
At16:21 phase final case static006. Let it finish unchanged. No second Gazebo.

NEW additional raw-scan shield (ORIGINAL after1601 freeze):
raw_scan_guard reads valid raw scan, mount TF, scan-time/current odom->base_link,
motion-compensates into CURRENT body frame; DOES NOT use map/AMCL/classification.
Missing/stale/invalid TF/data holds zero. Checks body reaction+braking tube using
max(actual,requested) speed, .15s reaction+odomTF age, v²/(2*a_long_max), existing
obs_clear_floor .06m. Tests commanded curvature, measured yaw-rate/speed, and
straight centred-wheel stop; no body-internal/contact points allowed. Initially
close side returns must not get closer. This is additional to ALL existing
plan/dynamic/estop/freshness guards. Does not protect against another mover
hitting a stationary car; .15s/.6decel still needs real braking measurement.
Positive speed candidates only checked and selected BEFORE final dynamic actual
rollout (nonmonotonic crossing safety preserved). No candidate revives a stop.
8ms raw guard/12ms selection deadlines incl long loops; records raw reasons and
raw_speed_reductions. No new runtime dependencies or hardware commands.

Original unit evidence: review34,tracking17,verifier10,original122+obstacles PASS:
preflight_raw_braking_frozen_checks / _order_checks. Includes curved brake tube,
no map TF, real odom displacement, invalid data, and final dynamic rollout at
RAW-REDUCED actual speed. Native ROS without /clock now27/27 PASS, including
valid near return stopping and clearing/recovery. Manual CSV shows5 raw_obstacle
rows and process.log explicit raw-scan guard; no model/classification needed.
Evidence logs/tmp/preflight_raw_braking_faults/ (DDS224 localhost only, no driver).

LATEST IMMUTABLE candidate to test:
logs/tmp/preflight_raw_20261110_1617/ (DO NOT EDIT).
QUEUED runner576939/toolsession23060, state preflight_raw_results/state.json.
Its own exact-source unit checks and native27 PASSED. Waits for568500 heading
screen to finish, then static012/Q1/follow/static008/cross/shuttle/static007/
static006, all3laps same physical/contact/standstill rules. Tags raw1617_<case>
with prefix preflight_. It only runs full20 automatically if ALL8 pass.
No raw1617 Gazebo verdict yet at16:21. Do not claim this source qualified.

ONE ORIGINAL post1617-freeze fix: raw guard optional config keys now safely
fall back to .6decel/.06margin instead of KeyError if absent. Full default configs
behave identically. Added empty-config regression PASS in
logs/tmp/preflight_raw_optional_keys_checks/. This tiny difference is NOT in
frozen1617 and must be included in eventual final source. Other original runtime
matches1617. Frozen source and runner were NEVER edited.

LATEST coherent checkpoint is of FROZEN1617 (not post-default fix, not final):
logs/tmp/preflight_checkpoint_raw1617/{source.tar.gz,changes.patch,SCOPE.json,PATCH_CHECK.json,SHA256SUMS}
Source hashes checked. Patch built DIRECTLY FROM frozen worktree, not mutable
original; cleanHEAD temp patch apply and managed69-file byte match verified.
source.tar.gz sha ded9c8b329517ce0dfa7a71f8d177ddfa29bc03cdf98d816475aea48ebf297df
changes.patch sha39bc395c5fdaee750df7c34248bd3269a2ba6562c894b2eb3b03d9e904251b63
External driver patch included but NOT deployed. Nested external.patch whitespace
context warnings only; no application failure. SCOPE explicitly NOT QUALIFIED.
REPORT_0K.md updated actual full20/contact/handoff proof/follow PASS/raw27.

Next: complete heading screen and raw screen. If raw shield causes long holds,
analyse actual raw reasons/velocity/TF, don't bypass it or shrink margins.
Static contact12 suggests map/track geometry alone insufficient; raw shield is
for that independent protection. Need repeat follow PASS and full static20 after
accepting final source; dynamics cross/shuttle still need route acquisition.
Potential future architecture: validated slow PP following of the complete offset
route during recovery, rather than repeatedly aiming at isolated close targets;
this is ONLY an idea, NOT implemented. Experimental kinodynamic_v2 remains unused.
Current timer/callbacks/caps/thread behavior otherwise preserved. No commit/push/
tag/deploy/real motion. Automation limo stays ACTIVE; objective not complete.

Actual last check 2026-11-10T16:22:44.334842 preflight_heading_results pid568500 phase=static006

Actual last check 2026-11-10T16:22:44.334957 preflight_raw_results pid576939 phase=waiting for fixed1601 screen


## 2026-11-10T17:43:53 KST — authoritative cache/trace/speed-pair state

Required baseline1011 and commandguard batches remain FINISHED. All heading1601,
raw1617 and rawcache1712 batches FINISHED. NEVER restart them or edit their sources.
Raw1617: ALL8 FAIL0/no contact (departure regression). Cache/geometry resolved that
regression in Q1 but1712 is still NOT QUALIFIED: PASS Q1/seed008/seed007; FAIL
seed012(1lap/8.044s),follow(0/7.822s),cross(0/WITH contact/7.847s),shuttle(0/WITH
contact/7.984s),seed006(2/17.166s). All physics coverage complete. Details REPORT0K.
Source logs/tmp/preflight_rawcache_20261110_1712 and its results unchanged.

ACTIVE immutable diagnostic1726:
source logs/tmp/preflight_trace_20261110_1726/ — DO NOT EDIT.
runner597877/toolsession67713, state logs/tmp/preflight_trace_results/state.json.
Own exact checks/native27 PASS; follow completed VERIFIED PASS3/no contact/maxstop
.300172s/full4ms coverage. This does NOT erase1712 follow failure or prove scalar
casts causal. Currently static012 running; no automatic20 in this diagnostic batch.
Offline follow15 control snapshots all find targets1.7~4.8ms; timing contention is
still a hypothesis. Outputs logs/tmp/preflight_trace1726_replays. Never infer
runtime qualification from offline full-profile alternatives (NOT integrated).

QUEUED immutable speed-pair1742 candidate:
source logs/tmp/preflight_speedpair_20261110_1742/ — DO NOT EDIT.
runner603083/toolsession43508; state logs/tmp/preflight_speedpair_results/state.json.
Its exact checks and native ROS27 PASSED. Waits for597877 diagnostics, then same8
Q1/seed012/follow/seed008/cross/shuttle/seed007/seed006 at3laps420s/stall8. Automatic
static20 ONLY if ALL8 pass. Shared original sim lock, one Gazebo at a time.

Confirmed defect fixed in1742: raw reduction selected speed but retained old PP
lookahead/target/curvature and old lookahead_speed for final dynamic rollout.
Regression .175m/s expected lookahead failed BEFORE fix. Now recompute each
candidate's entire target/steering pair using max(actual/requested speed,v_min),
check its arc speed cap, single slew from tick-start curvature, rawvalidate that
pair then finalmoving/rejoinvalidate samepair. No new stop override, speed raise,
margin/deadline change. Full checks PASS in preflight_speed_pair_checks. No
Gazebo benefit claimed yet. Current8 test is needed to assess behavioral effects.

ORIGINAL AFTER1742 freeze: diagnostic-only bounded16-file RING (.5Hz) replaces
first16-only raw/control captures; carries sequence/time, producer writes temp
npz then atomic replace. Late failures can now be replayed. Queue1/nonblocking
control preserved. Review35 and whole suite PASS in preflight_debug_ring_checks;
full-queue+35cycle targeted regression rerun PASS after improving fullqueue test.
This is NOT in immutable1742. No other runtime source changes after1742.
Source report docs necessarily differ as evidence arrives; don't call them
byte-identical. No final qualified source/bundle yet. Last coherent checkpoint
raw1617 is deliberately NOT QUALIFIED; manifests pin1712/1726/1742 newer sources.

Contact investigation:1712 cross firstcontact sim57.316 rear-right wheel, car
already~.018m/s1s before/.001m/s.5s before. Incoming object hits rear-side of
stationarycar. Shuttle sim58.892 rear-left contact, moving~.209m/s1s before.
Raw stop shield alone cannot solve either dynamic route acquisition problem.
Do not remove shields/shrink margins/enable unchecked reverse to pass them.

Next: complete1726 seed012, replay ACTUAL persistent blocked states (note old
first16 debug cap may miss late lap), then1742 eight-case evidence. If steering
consistency still stalls, reproduce planning/control budget failures with saved
snapshots before new fixes. Full static20 and dynamic repeats still required on
accepted source. Finish final REPORT0K/sourceSHA+apply-checkedpatch only honestly.
No hardware motion/commit/push/tag/deploy. Automation limo remains ACTIVE.


## 2026-11-10T17:55:05 KST — authoritative profile-recovery handoff

1726 diagnostics FINISHED. Follow PASS3/no contact/.300172s; seed012 FAIL1/no
contact/7.784356s/fullcoverage. Its last saved control input10 reproduces44 fixed
target rejects even without deadline; full-offset PP .3m/s has >=1.009m obstacle,
.45m wall clearances for both constant and measured-speed acceleration models.
Actual scene fixture preserved with original FAIL provenance + SHA in
real/race/tests/fixtures/static012_recovery.{npz,json}. No offline PASS qualification.

1742 screen RUNNING, DO NOT duplicate/edit. Already Q1PASS3/no contact/3.361s,
seed012FAIL0/no contact/7.764s,followFAIL1/no contact/7.804s,seed008FAIL0/no contact/
7.804s,crossFAIL0/WITH contact/7.583s. Results NOT improvements just because the
speed/steering consistency regression passes. Reassess changed control behavior
if recovery candidate still fails. Let remaining shuttle/007/006 finish unchanged.

NEW IMMUTABLE1750 candidate queued AFTER1742 (no parallel Gazebo):
logs/tmp/preflight_profile_20261110_1750/ — DO NOT EDIT.
runner608765/toolsession92659, state logs/tmp/preflight_profile_results/state.json.
Own exact-source review37/tracking18/verifier10/original122+obstacles PASS;
exact native ROS27/27 PASS. It waits for603083 screen to finish, then
seed012/seed006/follow/Q1/seed008/cross/shuttle/seed007, same3laps420s/stall8.
Only ALL8PASS triggers automaticstatic20. No qualification yet.

1750 includes verified full-route recovery FALLBACK when fixed-target search
finds none. At configuredrejoinspeed(.3), verifies5s whole offsetroute at constant
and measured-speed acceleration, existingstatic andmovingmargins. Rechecks each
tick with current capturedplan/pose, no previousproofreuse. Latches route mode
while it remains safe (avoids alternating isolatedtargets); failedproof tries
fixedtarget or stops. Same rawguard + FINAL selectedspeed/curvature full5s static/
movingverification. Recovery rollout integral off matches actualcontroller;
lookaheadfloor config honored in both rollout implementations(defaultdisabled).
An offsettarget in wallcell is rejected rather than substituted with a different
route target. No reverse enable/no margin or deadline relaxation/no forcedcreep.
Tests cover capturedscene, forbiddenobjects/NaN/deadline, freshsnapshot eachtick,
actualcallback reducedspeed/5shorizon/nointegral, finite queues/ring. REPORT0K details.

ORIGINAL AFTER1750 differs ONLY diagnostic stop trigger, replay tool and docs:
raw_obstacle/raw_guard_timeout/rejoin_guard_timeout/dynamic_actual_blocked/
dynamic_guard_timeout also queue exact control snapshot. This helps capture
cases where raw protection blocks a reachable fixedtarget, previously missing.
Replay now exports source/inputSHA and explicit current profile validator, no
longer says route recovery is unimplemented. Full checks PASS in
preflight_profile_postfreeze_diagnostics_checks. Comment-only followup also made.
No original runtime CONTROL/SAFETY change after1750; don't modify frozen sources.

NEW COHERENT checkpoint, explicitly NOT QUALIFIED:
logs/tmp/preflight_checkpoint_profile1750_v3/{source.tar.gz,changes.patch,PATCH_CHECK.json,SCOPE.json,SHA256SUMS}
sourceSHA620d07d68a7c16c22be515b5015f2c7e8fc85dbc9b6e57abd6edaf7ebb36591d
patchSHA8f5cd215827f9110bd3a511274aa232f288d3c8bcc675059c9a1b74c388e7479
CleanHEAD temp applycheck/apply and73 Git-managedsourcefile BYTE+execmode match.
Ignoredmaps/worlds/bytecode are archived as exactfreezeinputs, not Git patchscope.
AllSHA256SUMS checked. Earlier profile1750/v2 package attempts have FAILED.json,
only_v3 iscomplete. Driverpatch prepared/built/sanitizertested but NOT deployed.

ACTUAL process snapshots:
preflight_trace_results: pid597877 alive=False, phase=finished, finished=True, jobs=[{'name': 'checks', 'exit': 0}, {'name': 'faults', 'exit': 0}, {'name': 'follow', 'exit': 0}, {'name': 'static012', 'exit': 1}]
preflight_speedpair_results: pid603083 alive=True, phase=static007, finished=False, jobs=[{'name': 'checks', 'exit': 0}, {'name': 'faults', 'exit': 0}, {'name': 'q1', 'exit': 0}, {'name': 'static012', 'exit': 1}, {'name': 'follow', 'exit': 1}, {'name': 'static008', 'exit': 1}, {'name': 'cross', 'exit': 1}, {'name': 'shuttle', 'exit': 1}]
preflight_profile_results: pid608765 alive=True, phase=waiting for fixed1742 screen, finished=False, jobs=[{'name': 'checks', 'exit': 0}, {'name': 'faults', 'exit': 0}]

NEXT: inspect complete1742 and1750 outcomes and LATE actual control/raw snapshots.
If1750 still stalls while fixed target is reachable but rawguard blocks it, the
profile fallback currently only triggers on no fixedtarget; investigate verified
route-first recovery or other genuinely safe alternative, not rawguard bypass.
If timing-induced target misses recur, reproduce loaded same-process contention
with exact inputs before optimization; no invented causal proof. Source/behavior
still needs full20+dynamicrepeats after acceptance. Do not relabel contacts,
standstill or incomplete coverage. No real motion/commit/push/tag/deploy.
Automation limo remains ACTIVE; final objective has not been achieved.


## 2026-11-10T18:25:08 KST — authoritative UNIFIED1822 state

All1742/1750 batches FINISHED. Never rerun/edit. Bothonly2/8PASS(Q1+seed007).
1750: Q1PASS3/no contact/.300s; seed012FAIL0/no contact/7.803s;
seed006FAIL1/no contact/7.822s;followFAIL0/no contact/7.823s;
seed008FAIL0/no contact/7.764s;crossFAIL0/WITH contact/7.963s;
shuttleFAIL0/WITH contact/16.808s;seed007PASS3/no contact/.520s. Fullcoverageall8.
Full20 nottriggered.1750 seed012latecontrol07 has no fixedtarget and fullprofile
trajectory obstacleclearance0, evenoffline; can't blamebudget alone or forcego.
Actual replay logs/tmp/preflight_profile1750_static012_replay.json.

NEW ACTIVE IMMUTABLE unified1822:
source logs/tmp/preflight_unified_20261110_1822/ — DO NOT EDIT.
runner625460/toolsession93175; state logs/tmp/preflight_unified_results/state.json.
Own exact-source checks PASS(review40/tracking18/verifier10/original122+obs),
native actualROS27/27 PASS. One sharedlock Gazebo, sequential cases
Q1/seed012/follow/seed008/cross/shuttle/seed007/seed006(3laps420s/stall8).
Auto20 ONLYifALL8PASS. Current snapshot {'started': '2026-11-10T18:21:17.593293', 'pid': 625460, 'finished': False, 'jobs': [{'name': 'checks', 'exit': 0}, {'name': 'faults', 'exit': 0}, {'name': 'q1', 'exit': 0}], 'phase': 'static012', 'child_pid': 626970}. DO NOT duplicate.
Q1 stillrunningatlastcheck with brief raw/static timeouts; no verdict yet.

NEW safety/model changes INCLUDED1822 after1750:
1. planning_epoch: on quality-stop transition, TFhold transition and estop
engage/release invalidateplan+input. Producer input is7tuple(...,epoch); rejects
latepublication onmismatchedepoch underplan_lock. Healthy ordinaryticks doNOT
bump epoch. New healthyinput allowsnewplan/resume; no permanentno_planhold.
Estop sendszero BEFORE plan_lock acquisition whileout_lock held untilinvalidate.
Unit confirmszero despiteheldplanlock, oldproducer resultreject, newgencommit,
TF/qualityrecovery; native27 clear/recovery/go/SIGTERM allPASS.
Evidence preflight_plan_epoch_before.log red, preflight_plan_epoch_zero_order_checks,
preflight_plan_epoch_faults/SOURCE_BINDING.json.1803snapshot pins intermediate
EPOCH-only runtime, NOT a current Gazebo candidate.
2. Simulator alone actualcentersteer .42/wheelbase .24 =>kappamax~1.861; previous
model/controller2.0 exceeded it. Config sim_kappa_max1.8 onlyapplieswhen--sim.
Effectivecfg deepcopy leaves originalsession andREAL2.0 untouched. Invalidsimcap
rejected BEFORE Node creation. Node+checker+captured effectivecfg use samecap.
Newrun report configured/effective_kappa_max; newfreezealso pins ADAPTERsource
(actual installed symlink matches SHA2259b78a9ae46a8065acf7cb557ef639dd23a7f99c1b4044418b8144ae53abb0).
No simmodel/URDF/adapter mutation, only effectivecontroller/plannerbound.
3. Old finalguard onlydynamic/rejoin, so ordinary staticplan couldsendhighercap
than measuredv usedbyproducer. Regression checkerblocked stillsent.35 BEFOREfix
(preflight_static_command_before.log). Newunifiedloop checks EVERY actualspeed+
steeringpair atconstant+accel speeds against raw+STATIC+moving beforeselection.
Ifnominalfails try othercandidates independently; neverassumelowersafe.
Normalsameexistingstaticfloor.06/.02; rejoin .10/.03, moving.18 unchanged.
RawselectionCUM12ms, finalmotionCUM12ms, TOTALwall24ms acrossALLcandidates;
rawfunction8ms retained. No per-candidate budgetreset or forcedcreep. Guardfailure
stays0. Testsamecallback .35/.2625blocked =>.175safe selected; nonmonotonic
.35/.175blocked =>.2625safe selected. Sidechannel command_candidates trace+new
command_speed_reductions counter; rawcounteronlyraw-inducedreductions.
Profile_start/end events added for future proof of branch exercise.
All previous reverse/freshness/estop/shutdown protections retained.

NOT adopted: scalarfield/target/minArc microoptimization. Benchmarkexistingand
scalar both40/40inside12ms(preflight_pursuit_query_benchmark.json); faster scalar
isNOT demonstratedcause or fix. Do not revive causalclaim fromspeedupalone.

LATEST coherentcheckpoint NOT QUALIFIED:
logs/tmp/preflight_checkpoint_unified1822/ source.tar.gz,changes.patch,
PATCH_CHECK.json,SCOPE.json,SHA256SUMS.73 Git-managedfilesbyte+execmode identical
whenappliedtocleanHEADtemporarycopy. Archivealsohasexactignoredmaps/worldfixtures
andunchangedadapter. HASHESchecked; sourceSHA
b942d5e8907a3b8137685aba3cb86458ef3401395a8c2e5dc1ef39427f7d6ec7
patchSHA313ba9287669f200658801d610e5076589f04c4fc7b43f16fd7a2753650b1e28
Original runtimecurrently BYTEIDENTICAL1822; onlyevidence REPORT0K/status edits
followfreeze. Don't package mutableoriginal as1822. Old1750checkpointnotqualified.

NEXT: complete1822actual8screen, analyseactual candidate traces/sustainedholds.
If stillbudgetholds, benchmarkrelevant FULL collisionpredicate with real saved
input and concurrentplanner beforeoptimizing (staticvectoroperations nowpresent
onnormalpath). Neverextenddeadlines/shrinkmargins or treatphysicscontactaspass.
Ifstaticguardrejectscommandwhileplannerdeclaresroutefeasible, verifyproducer's
measuredv vsactualcaps/PPmode; speedselection nowaddressesit butneedactualevidence.
Need full20+dynamicrepeats for ACCEPTEDsource, driverpatch remainspreparedNOT
deployed, hardwarebrake/firmwaretimeoutstillrequireswheelsupfirstchecklater.
Userforbids realcommands/commit/push/tag/deploy; noneperformed. AutomationACTIVE,
objectiveNOTcomplete. REPORT0Kactualfailuretablesandrepairsupdatedbefore1822freeze.


## 2026-11-10T21:32:49 KST — USER STEERING: REGRESSION FIRST + PARALLEL

User explicitly challenged regressions: original drove well, why stop instead of
avoid? ACKNOWLEDGED our added safeguards/recovery changed formerly passing006/007
into failures. STOP adding broad driving features. Isolate changes against old
working behavior and make minimal corrections. User also requested parallel
execution; container/domain/master isolation is being built, not yet validated.

States1822 and1833 FINISHED.1833 onlyQ1PASS, ALL7Q2FAIL; no auto20.1847 half-speed
experiment (Q2.4 onlyinfrozenconfig) oldrunner640468 DEAD after followcompleted.
Original logs/tmp/preflight_half_speed_results/state.json wasSTALE; RECOVERY.json
records this, doNOTrestartoldrunner. ACTUAL follow completed VERIFIEDPASS3,
no physicscontact,maxstop2.580462s,full4ms coverage,minbodydiagdistance2.2666m:
no closeovertake encounter, so NOT close-avoidance qualification.
1847 static012FAIL0/no contact/7.80192s; static006FAIL2/no contact/7.84181s.
Bothcompletecoverage. 1847source manifest fullyrechecked no mismatches.

ACTIVE DETACHED RESUME runner660024 (not tied to PTY),
logs/tmp/preflight_half_speed_resume_results/state.json, runner.log.
ContinuesONLYremainingQ1/static008/cross/shuttle/static007, tags
preflight_halfspeed1847r_<case>. NO auto20 because original2staticfailures.
OriginalfollowPASS recovered rather than repeated. ResumeQ1FAIL1/duration420s,
no contact,maxstop2.5244s, medianv_cmd.16, medianRTF.999. Q1notjustslowclock:
older1822Q1PASS3/136.85s, medianv_cmd1.0,medianRTF1.0. Don'tclaimremainingonlyHW.
Atlastcheck resumephase static007, other4resume jobsFAIL. Readactualsummaries.
OneGazebo onoriginalcontainer stillrunning; doNOTstop/modifyfixedsource.

Changes AFTER1822 included in ORIGINAL and1847:
- profilefallbackspeedcandidates(.3,.225,.15,.1), shareTOTAL12msproofbudget;
  provenblocked1822seed12input .3/.2unsafe,.1safe, but1833/1847stillfail elsewhere.
  New actualfixture static012_slow_recovery.npz+provenance, review41 tests.
- motion_state: staticoccupancy frozen onocclusion, recentmotionhypothesis advanced
  fromlastobservedtime tocurrentscan BEFORE futurerollout age. Nonstatictracksalready
  predicted,currentstate NOT doubleadvected. No TTL/marginrelaxation(.5sexisting
  early-hint expiry unchanged). Counterexampleunit oldstate falselysafe/newstate
  conflict; tracking19 tests. Node planner/snapshot/DynamicGuardallusemotion_state.
OriginalQ2 configs remain.8; ONLY1847frozenPRO/LIMO1configs.4 experiment.
1833exactchecks41/18+native27;1847exactchecks41/19+native27PASS.

LATEST USER-DRIVEN SINGLE DRIVING CHANGE (ORIGINAL after1847):
Restore sim-v4's normal nominal lookahead-reference policy after command speed
reduction. Our1742change had shortened preview accordingtoeachcandidate speed,
changingoldcontrollerbehaviorandmaycausingsteeringregression. NEWcontrol uses
initial_pursuit for NORMAL/fixed-targetrecovery candidates; newPROFILEfallback
stillusesitscandidate-specificproofreference. Actualmotion/RAWguards stillcheck
ACTUALSPEED+SAMEsteeringreference,allprotections intact. Unit expectations corrected:
.175output must useoldnominalpreview, not arbitrarilyrequire.175preview; measured
speed above nominal still extends it (1.2test). ThisisHYPOTHESIS untilphysicsA/B.
Ownunitchecks PASS preflight_nominal_preview_checks; exactpinnednative27PASS
preflight_nominal_preview_faults. No new recovery/stop relaxation being added.

IMMUTABLE COMPARISON ARMS (allQ2.8/commonwholevehiclepath arrays/world fixtures):
A logs/tmp/preflight_legacy_v4_20261110_2112: unmodifiedTAG8a94256runtime,
  commonfixtures appended, legacy122+obstaclesPASS. Historical comparator,NOTrelease.
B logs/tmp/preflight_before_preview_20261110_2120:1847Python unchanged, configs
  restored.8 beforefreeze, exactfreeze_overrides.json. BEFOREnominalpolicyfix.
C logs/tmp/preflight_nominal_preview_20261110_2120: minimalpreviewcorrection,
  otherRACEsafetybehavior sameB. AFTERpolicyfix. Don'teditanyfrozenarm.
No comparisonGzbatch createdyet. Plan006/007 perarm, thenlegacy/afterfollow+cross.
Keepfullphysics/independentlaps/4.5s pass gate, no historic-body-only successclaim.

PARALLEL INFRA (explicit user request):
NEWtest-onlycontainer limo_preflight_parallel created fromsameoriginalIMAGEID,
ROS_DOMAIN_ID81,ROS_LOCALHOST_ONLY1,GAZEBO_MASTER_URIhttp://127.0.0.1:11481,
privateIPC,2CPU,no realdevices mapped,workspacebind+X11only. Maincontainer remains
originaldefaultROSdomain0/master11345. Only2Gazebototal whenapprovedisolation,
not3 (host14GBRAM/4GBavailable/swapnearlyfull, Morai/Claudeunrelatedprocesses
MUSTNOTkill/modify). NewcontainercurrentlySLEEPONLY, noGazebostartedyet.
Baseimage lackedNav2 (originalcontainer'swritablelayer hasit). MatchingEXACTROS
packageversions fromoriginal iscurrentlyrunning, toolsession41657; evidence
logs/tmp/preflight_parallel_dependency/apt.log,packages.json,ros2.sources.
Don'tclaimidenticalruntimeparity untildependencies/hashcheckcomplete.

Originaltoolsparameterized SIM_CONTAINER and SIM_LOCK_PATH; simctl'slogprivate
SIM_LAUNCH_LOG. Defaultmainlock remainslogs/tmp/sim_lock soactiveoldresume intact.
RACE_SCRIPT override source_manifest now hashes ACTUALruntime source, separate
harness_files andimage/container identity (oldharness wronglyhashedharnessRACE).
No oldfrozenscripts edited. Syntax/fullchecks PASS preflight_parallel_tools_checks.
NEWimmutableCOMMON harness logs/tmp/preflight_parallel_harness_20261110_2130/.
Useitforbothworkers; actualRACE_SCRIPTpointsA/B/C. MAINworkerwaitentireresumeDONE;
parallelworker canbeprobedwhilemainactive. Mustverifydomain/master/topicisolation,
stoponlyowncontainer, contactcoverage on5ssmoke (NOTqualification) beforelongruns.

Checkpoint1847: logs/tmp/preflight_checkpoint_halfspeed1847/,75managedsourcefiles
cleanHEADtempapply+byte/execmatch;sourceSHAaa307f9d63a4f52f5c6fd3423dcddc6b7a7694c14c28d07cfaf458cf77627411
patchSHAc2f1b39c3b268168806052a1381aed4befad45bf0f48b1a16c4ddb8f691ede29.
NOTQUALIFIED, .4configexperimentSCOPEexplicit, SHAchecked. Earlier1822checkpoint
stillcorrectforitsownoldsource. ORIGINALnowdiffers1847previewfix+infratools+docs;
doNOTclaimoriginalmatches1847. REPORT0K needslatest1833/1847/resume/results appended.

Extra offline:1847late006 .1profilevalidatesbutruntime rejoin_blocked, possible
12mscandidateordering starvation (lowesttriedlast). DO NOTimplementmorefeatures
beforecomparisonisolation; hypothesisstillunproven. Replays preflight_half_speed_
static006_replay.json/static012_replay.json. Former012allprofilesunsafe including.1.
ManufacturerprimarymanualconfirmsSTATICPROdimensions.322x.22; fullsteeredwheel
physicalenvelope/TF/brakingstillrequiresrealmeasurement. No speculativegeometry
change. Sourcehttps://global.agilex.ai/products/limo-pro-ros2-robot-education-platform
andagilexrobotics/limo_pro_doc ENmanual. Existingrealbodyconfigleftunchanged.

NEXT:finishparalleldependencyparity+isolation, launchpairedA/B/Csame-condition
REGRESSIONcomparisons, restoreexistingworkingdrivingwithMINIMALchanges preserving
safety gates. No new broad algorithms, no speculativecausalclaimfromunitpasses.
No realmotion/commit/push/tag/deploy. AutomationACTIVE, objectiveNOTcomplete.


## 2026-11-10T21:53:10 KST — AUTHORITATIVE TWO-WORKER REGRESSION RUNNING

ALLprevious1847resumeFINISHED. Nootherbatchshouldrestart. Actual follow1847PASS3/
no contact/maxstop2.580s (minbodydiag2.267m,no closeovertake). Other7casesFAIL incl
resumeQ1only1lap/duration420 despiteRTF~1; allactualnumbersappendedREPORT0K.
Currentsteeringuserwants originalworkingbehavior restored, minimalregressionfix,
andexplicitlyaskedPARALLELtests. Don'taddnewdrivingfeatures orrecoverymethods.

ACTIVE DETACHEDcoordinator PID678263:
logs/tmp/run_regression_parallel.py
state logs/tmp/preflight_regression_parallel_results/state.json
launch log logs/tmp/preflight_regression_parallel_launch/runner.log
Two independentcontainers/domains/masters/locks. DoNOTduplicate/stop them.
MAIN=limo_gazebo_humble domain82 GAZEBO_MASTER11482, globaloriginalsim_lock.
PARALLEL=limo_preflight_parallel domain81 GAZEBO_MASTER11481, ownsim_lock.
BothROS_LOCALHOST_ONLY1; originaldefaultdomain0/port11345notusedinnewcomparison.
OnlytwoGazeboTOTAL, noextra3rd (hostRAM14GB,swapfull; leaveunrelatedMorai/Claudealone).

Immutable SOURCES:
A legacy_v4_20261110_2112 = unmodifiedtag8a94256 historicalcomparator,NOTrelease;
B before_preview_20261110_2120 =1847runtime withonlyQ2cap restored.8;
C nominal_preview_20261110_2120 = minimalnormalpreviewpolicy restoration.
Allunderlogs/tmp/preflight_<name>. Don'teditfrozenanything.
B/Cconfigbytesandpatharraysequal; onlyruntimePythonchangedRaceNodepreviewselection
(testsupdatedtocorrectoldnominalspec). runtime_diff.json/preview_only.diff in
logs/tmp/preflight_preview_comparison. Cnative27PASS,unit41/tracking19+old+verifierPASS.
No static/dynamic/raw/estop/freshnessguard removed. Newprofilebranchunchanged.
No claimslookaheadcausaluntilphysicsbefore/afterevidence. Originalruntimecurrently
matchesC, plusnewinfra3toolsandupdateddocs. Existingtestsformerlyrequiredreduced
preview; thatwasourarbitrarynewbehavior,notusersafetyrequirement.

COMMONIMMUTABLEHARNESS:
logs/tmp/preflight_parallel_harness_20261110_2150/ (NOT2130or2140)
ParameterizedSIM_CONTAINER,SIM_ROS_DOMAIN,SIM_MASTER_URI,SIM_LOCK_PATH,
privateSIM_LAUNCH_LOG. ActualRACE_SCRIPTsourcehashesseparatefromharnesshashes.
SourceManifestrecordsactualcontainer/image/domain/master. All3armsuseSAMEharness,
worlds/patharrays/100Hzclock/3laps420s/stall8/fullphysics/independentlaps/maxstop<4.5.
Debug-plansOFF forall3arms (legacydoesn'tsupportflag), normalproductionflags.
A internallegacybodymodel differshistorically; actualsimvehicle+judgeunchanged.
No broadpassreinterpretationofoldbody-box-onlyclaims.

Workerparity: baseIMAGEsameac08ac98..., originalhad87added/upgradedpackages absent
inimage. Exactaptversionsunavailable,so copiedINSTALLEDPACKAGEPAYLOADS fromoriginal,
notnewversions.4847file/symlinkbyte+execmodechecked,no mismatches. Disposablenew
worker'sdpkgdatabaseNOTfaked; no servicesstarted/no sourceoriginalOSmutations.
Evidence logs/tmp/preflight_parallel_dependency/runtime_parity.json/package_files.json.
ManifestSHA5b15afea49b6ec9333117276951bf6586f079423f00998a96a89f47f8834d695.
Oldapt attemptfailed(preservedapt.log); don'tclaimaptinstallPASS.
Newworkerrecreatedwith--init/privateIPC/512mSHM,no realdevices, GPU+workspace+X11only.
Containeridentity logs/tmp/preflight_parallel_container.json. NoDockercommit/tag.
Coreimports/nav2AMCL/mapserver/stateplugin/lddvalidatedbothworkers.

Isolation/cleanupSMOKES completed, NOTdrivingqualification (5s vs3laprequirement,
pass_runFALSEpreserved). Both4msphysicscoverage/normaldurationexit/finalzero.
OldsmokePID1sleep hadzombieGz; newworker--initreapschildren; simctlfiltersZ-state
(nonexecuting zombies are not live robots). Mainoriginalunchanged. Workernewsmoke
andIMMEDIATErestartsuccessinsideactivecoordinator. ROS_ISOLATION.jsonconfirms
ownStringmarkerONLY,othermarkerabsent,onescanpublisherperdomain,differentGUIDs.
TwoLISTENports11481/11482andtwoactualGzprocessesconfirmed. No crosscommands/frames.
DoNOTusethe5ssmokeas3lapsPASS.

Runplan:
mainA:seed006,seed007,follow,cross.
parallel:smokeDONE, B006,C006,B007,C007,Cfollow,Ccross.
B/CsequentialSAMEworker toisolatetheonepreviewchange; originalA inparallel.
ThisisCAUSECOMPARISONonly,NOauto20. OnimprovementacceptcandidateTHEN full20+dynamic
repeats. Allresultsbadremainbad. Eachworkerstate/errorrecordatomic; sharedstatelock.
Useraskedwhen: firstcomparisonestimated20–30minfrom~21:43, NOTfinalcompletionpromise.
Remainingoverallstillhoursandunknownuntilregressionresolved; neverclaimHWonly.

LASTACTUALCOORDINATORSTATE:
{
  "pid": 678263,
  "started": "2026-11-10T21:48:39.374779",
  "finished": false,
  "workers": {
    "main": {
      "container": "limo_gazebo_humble",
      "domain": 82,
      "master": 11482,
      "phase": "legacy_seed006",
      "finished": false,
      "jobs": [],
      "tag": "preflight_regression2150_main_legacy_seed006",
      "child_pid": 678269
    },
    "parallel": {
      "container": "limo_preflight_parallel",
      "domain": 81,
      "master": 11481,
      "phase": "before_seed006",
      "finished": false,
      "jobs": [
        {
          "source": "after",
          "case": "worker_smoke",
          "tag": "preflight_regression2150_parallel_after_worker_smoke",
          "exit": 1,
          "summary": {
            "samples": 234,
            "coverage_ok": true,
            "max_sample_gap_s": 0.04976916313171387,
            "min_distance_by_obstacle": {},
            "any_contact_measured": false,
            "swept_clearance_lower_bound_m": null,
            "contact_free_certified": true,
            "max_standstill_s": 1.6427392959594727,
            "physics_contact_coverage_ok": true,
            "physics_contact_samples": 1216,
            "physics_max_sim_gap_s": 0.004000000000001336,
            "physics_obstacle_contact": false,
            "body_box_overlap_detected": false,
            "distance_geometry": "body box only; full-car contact from all-link Gazebo physics",
            "groundtruth_laps": {
              "progress_laps": 0.00375,
              "finish_allowance_m": 0.235,
              "completed": 0
            },
            "groundtruth_laps_ok": false,
            "lap_verification_error": null,
            "laps": 0,
            "exit_reason": "duration 5 s reached",
            "pass_run": false
          }
        }
      ],
      "tag": "preflight_regression2150_parallel_before_seed006",
      "child_pid": 680047
    }
  }
}

NEXT:analysefirstA/B/C006/007outcomes, preserveoldpassbehaviorandallrequiredsafety
checks. Ifminimalpreviewdoesn'thelp,sayso; isolateotherexistingchangesbefore
newfeatures. Currentold21:33notesaboutwaitingapt/domain0are supersededHERE.
REPORT0Kupdatedactual1847failures,sourcecomparisonandparallelmethod. No realmotion/
commit/push/tag/deploy. AutomationlimoACTIVE, finalobjectiveNOTachieved.


## 2026-11-10T22:11:43 KST — AUTHORITATIVE USER-SCOPED HANDOFF; NO MORE AUTOMATIC TUNING

User explicitly narrowed scope: stop excessive fixing, choose the best measured stable/time
compromise and provide the real-car work list. Do not resume the old open-ended objective or
launch matched/full20/dynamic batches on a heartbeat. This handoff does NOT mean race-qualified.
No current runner/Gazebo processes were found at inspection; old PID678263 finished. The attempted
matched-launch supervisor failed CPU assertions and is dead; matched retry was NEVER STARTED.
Parallel A/B/C comparison is EXCLUDED: original actual cpu.max unlimited vs worker2CPU,
incomplete physics sampling, legacy absolute timestamp missing. No inferred PASS from those runs.
New disposable worker is idle, recreated with unlimited cpu.max and exact payload parity.

SELECTED HISTORICAL PERFORMANCE REFERENCE, UNMODIFIED:
logs/tmp/preflight_frozen_20261110_1011/
Delivery logs/tmp/preflight_selected_1011_20261110/
Selection index real/race/SELECTED_BASELINE.json
Procedure real/race/REAL_CAR_HANDOFF.md
NOT current working tree; NOT tag sim-v4. No new control changes/backports/config tuning.
Q1 3 independent/controllerlaps, 131.085867s, maxstop .260425s, full physics/pose coverage.
Static20attempts:9PASS,19measured,0obstaclecontacts in measured static drives;
seed004 startup failure remains unmeasured/notPASS. Dynamic cross CONTACT/FAIL,
follow2laps/stallFAIL, shuttleFAIL. Full autonomous obstacle race NOT qualified.
Chosen over1405(10/20but1staticcontact),1045(4/20). No claim globallyoptimal/repeat reliability.
Baseline lacks later raw brake guard/plan epoch/unconditional final-speed guards; documented,
not silently removed from original tree. User gets a controlled low-speed/reference baseline,
not assurance that only hardware tuning remains. Later experimental work is preserved separately.

112frozenfilehashes verified. Patch applies to clean d4354fe temp and60managedbytes/modes match.
real-runtime.tar.gz:58files samebytes, no simmaps/paths; AST/YAML and .2allmode/reverseoff checks.
NativeROS25/25 from exactsource preserved; no new driving claims from package checks.
Driver-stop-kit external patch supplied separately, NOT applied. Jetson/device verification pending.
REPORT0K appended actual selection/limits/environment caveats; no commit/push/tag/deploy/realmotion.
This bounded selection/report task is complete. Pause the old limo automatic follow-up rather than
restarting fixes from older status paragraphs. Resume changes only on a new user instruction.

인계 파일 확정: `LIMO_selected_1011_handoff_20261110.tar.gz` (4,161,045 bytes), SHA256 `b298e71eb78b3cecde773ced85056efa16f1921e01f2d531c6f6e1b6804aa531`.
패키지 내부 파일 체크섬·내용을 대조했다. 자동 후속 `limo`는 도구 응답으로
**PAUSED 확인**. 이번 선정 이후 제어 코드 변경·추가 Gazebo 실행 없음.


## AUTHORITATIVE CORRECTION — 10:11 recommendation withdrawn

사용자가 기존 코드가 잘 주행했다는 점을 다시 지적했다. REPORT_0I section6에 원래
sim-v3 cross3/follow3, 리뷰 수정 후 cross0/follow2의 퇴행이 명시돼 있다.
후속 수정본의 실패와 새로운 접촉/독립랩 판정으로 원래 대표 주행까지 실패한 것처럼
일반화하면 안 된다. 원래 정적 랜덤20개 기록7/20도 대표 동적 주행과 별도 시험이다.
원래 대표 주행의 성공이 새 접촉 판정으로 재인증됐다는 주장도 하지 않는다.
10:11의 실차용 기준본 추천은 철회했다. 선정 JSON/README/실차 인계 문서에 정정했다.
기존 압축과 체크섬은 과거 측정자료로 그대로 보존하며 추천본으로 취급하지 않는다.
기존 정상 동작을 유지했는지 같은 조건의 검증 없이 수정본을 최종 선정하지 않는다.
새 코드 변경이나 시험을 시작하지 않았다. 자동 후속 PAUSED 유지. 사용자의 추가 수정
중단 요청은 계속 유효하며 이번 사실 확인을 대규모 재개로 해석하지 않는다.


## 최종 선정 재검토 — 원본 포함 비교 후16:01 기준본 인계

사용자는 추천 자체를 포기하라는 것이 아니라 지금까지 전체 중 균형이 좋은 하나를
선정하고 실차 준비를 정리하라고 재확인했다. 원본sim-v2/v3/v4와 후속 고정본을 확인하고,
preflight_heading_20261110_1601을 변경 없이 초기 실차 평가 기준으로 선정한다.
새 제어 튜닝·안전 해제·미검증 백포트는 없다. 이전10:11 추천 철회는 유지한다.

공통8종이 모두 측정된 후보 중16:01은Q1/static006/static007/follow4종을 통과했다.
10:11과17:12는3종이다. 다만16:01의cross/shuttle은 모두 접촉했고008/012는정체했다.
따라서 안정성의 절대 최고나 전체 장애물 경주 합격이라는 뜻은 아니다. 10:11에는
더 넓은 정적시험과 이8종에서 적은 접촉실패라는 장점이 있다.16:01선정은Q1페이스,
follow실측완주, 일부정적완주와기본정지회귀를함께보는공학적절충이다.
정적20종은 이소스로 실행하지 않았으므로 다른소스9/20,10/20을 가져오지 않는다.

실측3바퀴/총시간/최대정지:Q1 130.976/.279초,006172.272/.300초,
007192.446/2.801초,follow307.968/1.460초. 네 실행은 물리무접촉 및독립랩통과.
나머지4실패도전체보고서와함께공개했다.후속1617은이8종전부실패,1742/1750은
Q1/007만통과,1822/1833은Q1만통과라최신수정본을채택하지않는다.
이것은동일조건반복에의한통계적최적순위가아니며인과분리검증도아니다.

추가 정정:이전답변은REPORT0I의기존sim-v3동적3랩표만그대로인용했다.
하지만보존보고vb_dyn_cross는총46.56초/랩39.31,3.70,3.41초/최대추종오차509.57m,
vb_dyn_follow는총90.61초/랩79.66,5.00,5.80초/최대오차391.80m다.
이자료로물리적3랩완주를주장할수없다.보고서0H는GT비교이상만언급하고랩카운터는
영향없다고했지만그주장도원시랩시간과모순돼확인되지않는다.해당3랩은정상완주
선정근거에서제외한다.기존정상Q1과다른정상주행을부정하거나,이로써모든퇴행이
기존문제였다고설명하지않는다.자료의신뢰범위와수정퇴행은별개다.

전달:logs/tmp/preflight_selected_1601_20261110/.
122frozen해시확인,67real/docker런타임파일동일바이트/AST/YAML확인,
cleanHEAD임시적용후69관리파일바이트/실행권한확인.기존순수검사review33/tracking16/
verifier10및safety122+obstacles,실제ROS고장주입25통과.새물리시험은하지않았다.
외부드라이버정지패치는별도미적용.실차절차는REAL_CAR_HANDOFF.md로통일한다.
후속raw-scan/planepoch/무조건최종속도검사가이선정본에없음도명시했다.
기존후속작업트리·고정사본·기존압축은보존했다.커밋/푸시/태그/배포/실차명령없음.
자동후속PAUSED유지,이번인계후자동시험재개없음.

16:01 인계 묶음 확정: `LIMO_selected_1601_handoff_20261110.tar.gz`, SHA256 `8e9ae0ff0ce6511a44fe9d2d057a9e9d0a3ecef1c2dfc5d070499d03d55f7df6`.
8종 실행의 source_manifest와 선정 소스의 runtime 해시 일치 확인. 압축 내부 전체 파일
체크섬 대조 완료. 자동 limo PAUSED 유지, 현재 Gazebo/runner 실행 없음. 추가 주행 코드 변경 없음.
