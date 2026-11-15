#!/usr/bin/env bash
set -uo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RACE="$(cd "$HERE/.." && pwd)"
WS="${WORKSPACE_ROOT:-$(cd "$RACE/../.." && pwd)}"
C="${SIM_CONTAINER:-limo_gazebo_humble}"
TAG="${1:-session_detach_$(date +%Y%m%d_%H%M%S)}"
D="$WS/logs/tmp/$TAG"
PATH_NPZ="${PATH_NPZ:-$WS/logs/tmp/preflight_heading_20261110_1601/artifacts/path.npz}"
LAPS="${LAPS:-1}"
[ -e "$D" ] && { echo "refusing to overwrite $D" >&2; exit 2; }
mkdir -p "$D"
SUMMARY="$D/summary.md"
RESULT=0
note() { echo "$*" | tee -a "$SUMMARY"; }
inc() { timeout "${1}" docker exec "$C" bash -lc "cd $WS && source /opt/ros/humble/setup.bash && export SESSION_DIR=$D/sessions SESSION_SOURCE=/opt/ros/humble/setup.bash && ${2}"; }
check() { if [ "$2" = 1 ]; then note "- PASS: $1"; else note "- FAIL: $1"; RESULT=1; fi; }
wait_log() { local f="$1" pat="$2" n="$3" i; for i in $(seq 1 "$n"); do grep -q -- "$pat" "$f" 2>/dev/null && return 0; sleep 1; done; return 1; }

bash "$HERE/sim_lock.sh" acquire "test_session_detach:$TAG" "${LOCK_WAIT:-600}" || exit 3
cleanup() {
  inc 60 "bash $HERE/session.sh stop race; bash $HERE/session.sh stop amcl" >> "$D/cleanup.log" 2>&1 || true
  timeout 300 bash "$HERE/simctl.sh" stop >> "$D/cleanup.log" 2>&1 || true
  bash "$HERE/sim_lock.sh" release >/dev/null 2>&1 || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

echo "# session detach test $TAG" > "$SUMMARY"
note "- date $(date -Is), container $C, laps $LAPS"
timeout 300 bash "$HERE/simctl.sh" stop > "$D/sim_stop.log" 2>&1
timeout 300 bash "$HERE/simctl.sh" start > "$D/sim_start.log" 2>&1 || { note "- FAIL: simulator did not start"; exit 1; }
note "- simulator up"

inc 60 "bash $HERE/session.sh amcl --sim --yes --map-name sim_track --logdir $D/amcl" > "$D/amcl_start.log" 2>&1
cat "$D/amcl_start.log"
wait_log "$D/sessions/amcl.log" "localization is up" 60 || { note "- FAIL: AMCL session did not report localization"; cat "$D/sessions/amcl.log" | tail -20; exit 1; }
note "- AMCL running detached (pid $(cat "$D/sessions/amcl.pid"))"
inc 60 "python3 $HERE/set_initialpose.py --sim --map-name sim_track --logdir $D/initialpose" > "$D/initialpose.log" 2>&1
RC_IP=$?
cat "$D/initialpose.log"
check "set_initialpose.py re-seeds AMCL from start_pose.yaml (rc $RC_IP)" "$([ $RC_IP = 0 ] && grep -q '^PASS' "$D/initialpose.log" && echo 1 || echo 0)"
inc 60 "python3 $HERE/set_initialpose.py --sim --map-name sim_track --pose 0.3,0.0,0.0 --logdir $D/initialpose2" > "$D/initialpose2.log" 2>&1
check "set_initialpose.py accepts an explicit --pose (rc $?)" "$(grep -q 'from command line' "$D/initialpose2.log" && grep -q 'sent /initialpose' "$D/initialpose2.log" && echo 1 || echo 0)"
inc 60 "python3 $HERE/set_initialpose.py --sim --map-name sim_track --logdir $D/initialpose3" > "$D/initialpose3.log" 2>&1

timeout 60 docker exec -d "$C" bash -lc "cd $WS && source /opt/ros/humble/setup.bash && export SESSION_DIR=$D/sessions SESSION_SOURCE=/opt/ros/humble/setup.bash && echo \$\$ > $D/launcher_shell.pid && bash $HERE/session.sh race --sim --map-name sim_track --path-npz $PATH_NPZ ${RACE_EXTRA:-} --laps $LAPS --timeout 400 --logdir $D/race > $D/race_start.log 2>&1 && sleep 600"
wait_log "$D/sessions/race.log" "type  go" 90 || { note "- FAIL: race node did not reach the go prompt"; tail -30 "$D/sessions/race.log"; exit 1; }
RACE_PID="$(cat "$D/sessions/race.pid")"
SHELL_PID="$(cat "$D/launcher_shell.pid")"
note "- race node armed, pid $RACE_PID, launcher shell pid $SHELL_PID"

inc 20 "kill -9 $SHELL_PID; sleep 1; kill -0 $SHELL_PID 2>/dev/null && echo shell-alive || echo shell-dead; kill -0 $RACE_PID 2>/dev/null && echo race-alive || echo race-dead" > "$D/kill_shell.log" 2>&1
cat "$D/kill_shell.log"
check "launcher shell killed with SIGKILL, race node still alive" "$(grep -q shell-dead "$D/kill_shell.log" && grep -q race-alive "$D/kill_shell.log" && echo 1 || echo 0)"

inc 30 "python3 $HERE/racectl.py go" > "$D/go1.log" 2>&1; cat "$D/go1.log"
wait_log "$D/sessions/race.log" "GO from /race/go" 15
check "go accepted from racectl after the shell died" "$(grep -q 'GO from /race/go' "$D/sessions/race.log" && echo 1 || echo 0)"
sleep 8
inc 30 "python3 $HERE/racectl.py status" > "$D/status_run.log" 2>&1; cat "$D/status_run.log"
check "node drives after go (state=run, started=1)" "$(grep -q 'state=run started=1 estop=0' "$D/status_run.log" && echo 1 || echo 0)"

T_ESTOP=$(date +%s.%N)
inc 30 "python3 $HERE/racectl.py estop" > "$D/estop.log" 2>&1; cat "$D/estop.log"
wait_log "$D/sessions/race.log" "estop ENGAGED from /race/estop" 10
sleep 2
inc 30 "python3 $HERE/racectl.py status" > "$D/status_estop.log" 2>&1; cat "$D/status_estop.log"
check "estop from racectl engages, zero command, disarmed" "$(grep -q 'estop ENGAGED from /race/estop' "$D/sessions/race.log" && grep -q 'started=0 estop=1' "$D/status_estop.log" && grep -q 'cmd=0.00,0.00' "$D/status_estop.log" && echo 1 || echo 0)"
inc 30 "python3 $HERE/racectl.py go" > "$D/go_from_estop.log" 2>&1; cat "$D/go_from_estop.log"
sleep 5
inc 30 "python3 $HERE/racectl.py status" > "$D/status_go_estop.log" 2>&1; cat "$D/status_go_estop.log"
check "go alone restarts a car that is held by estop" "$(grep -q 'started=1 estop=0' "$D/status_go_estop.log" && echo 1 || echo 0)"
inc 30 "python3 $HERE/racectl.py estop" > "$D/estop2.log" 2>&1
sleep 2
inc 30 "python3 $HERE/racectl.py release" > "$D/release.log" 2>&1
wait_log "$D/sessions/race.log" "estop released from /race/estop" 10
sleep 3
inc 30 "python3 $HERE/racectl.py status" > "$D/status_release.log" 2>&1; cat "$D/status_release.log"
check "after release the car stays stopped until go" "$(grep -q 'state=wait started=0 estop=0' "$D/status_release.log" && grep -q 'cmd=0.00,0.00' "$D/status_release.log" && echo 1 || echo 0)"
inc 30 "python3 $HERE/racectl.py go" > "$D/go2.log" 2>&1
sleep 5
inc 30 "python3 $HERE/racectl.py status" > "$D/status_go2.log" 2>&1; cat "$D/status_go2.log"
check "second go restarts the run" "$(grep -q 'started=1 estop=0' "$D/status_go2.log" && echo 1 || echo 0)"

for i in $(seq 1 300); do
  kill_alive="$(inc 10 "kill -0 $RACE_PID 2>/dev/null && echo alive || echo dead" 2>/dev/null)"
  [ "$kill_alive" = dead ] && break
  sleep 1
done
check "race node exited on its own after $LAPS lap(s)" "$([ "$kill_alive" = dead ] && echo 1 || echo 0)"
LAPS_DONE="$(python3 -c "import json,sys; print(json.load(open(sys.argv[1])).get('lap_count',0))" "$D/race/race_node_real.json" 2>/dev/null || echo 0)"
check "report shows $LAPS lap(s) completed (got $LAPS_DONE)" "$([ "$LAPS_DONE" -ge "$LAPS" ] && echo 1 || echo 0)"
check "final command in the log is zero" "$(grep -q 'last published command: (0.0, 0.0)' "$D/sessions/race.log" && echo 1 || echo 0)"
grep -E "GO from|estop|lap [0-9]|run ended|last published" "$D/sessions/race.log" | sed 's/^/    /' | tee -a "$SUMMARY"
note "- result: $([ $RESULT = 0 ] && echo PASS || echo FAIL), evidence $D"
exit $RESULT
