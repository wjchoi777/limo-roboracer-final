#!/usr/bin/env bash
set -uo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RACE="$(cd "$HERE/.." && pwd)"
WS="${WORKSPACE_ROOT:-$(cd "$RACE/../.." && pwd)}"
LOCKER="${SIM_LOCKER:-$HERE/sim_lock.sh}"
SIMCTL="${SIMCTL:-$HERE/simctl.sh}"
TAG="${1:-}"; [ $# -gt 0 ] && shift
[[ "$TAG" =~ ^[[:alnum:]_-]+$ ]] || { echo 'tag must contain only letters, digits, _ or -'; exit 2; }
WORLD="${WORLD:-$WS/src/limo_ros2/limo_car/worlds/roboracer/ifac_roboracer.world}"
LOCK_WAIT="${LOCK_WAIT:-1800}"
MOVER="${MOVER:-}"
MOVER_SCRIPT="${MOVER_SCRIPT:-$RACE/sim_worlds/vehicle_obstacle.py}"
MOVER_ARGS="${MOVER_ARGS:-}"
MOVER_DURATION="${MOVER_DURATION:-900}"
RACE_SCRIPT="${RACE_SCRIPT:-$RACE/race_node_real.py}"
RACE_TIMEOUT="${RACE_TIMEOUT:-700}"
SCAN_FILTER="${SCAN_FILTER:-}"
SCAN_FILTER_ARGS="${SCAN_FILTER_ARGS:-}"
SCAN_FILTER_SCRIPT="${SCAN_FILTER_SCRIPT:-$RACE/sim_worlds/scan_real_like.py}"
LOC_ARGS="${LOC_ARGS:-}"
PRE_RACE_CMD="${PRE_RACE_CMD:-}"
EXTRA_NODE_CMD="${EXTRA_NODE_CMD:-}"
D="$WS/logs/tmp/$TAG"
SCRIPT="$RACE/localization/launch_amcl.py"; LOC_JSON=launch_amcl.json

bash "$LOCKER" acquire "run_sim:$TAG" "$LOCK_WAIT" || exit 3
CLEANED=0
run_pre_race() {
  [ -z "$PRE_RACE_CMD" ] && return 0
  timeout 120 docker exec limo_gazebo_humble bash -lc \
    "cd $WS && source /opt/ros/humble/setup.bash && $PRE_RACE_CMD" \
    > "$D/pre_race.log" 2>&1 || return 1
  tail -2 "$D/pre_race.log"
  return 0
}
start_extra() {
  [ -z "$EXTRA_NODE_CMD" ] && return 0
  timeout 60 docker exec -d limo_gazebo_humble bash -lc \
    "cd $WS && source /opt/ros/humble/setup.bash && echo \$\$ > $D/extra.pid && exec $EXTRA_NODE_CMD > $D/extra.log 2>&1" || return 1
  sleep 3
  return 0
}
stop_extra() {
  local pid
  [ -f "$D/extra.pid" ] || return 0
  pid="$(cat "$D/extra.pid" 2>/dev/null)"
  [[ "$pid" =~ ^[0-9]+$ ]] || return 0
  timeout 30 docker exec limo_gazebo_humble bash -lc \
    "kill -INT $pid 2>/dev/null; for i in 1 2 3 4 5; do kill -0 $pid 2>/dev/null || exit 0; sleep 1; done; kill -TERM $pid 2>/dev/null; true" >/dev/null 2>&1 || true
}
stop_filter() {
  local pid
  [ -f "$D/scan_filter.pid" ] || return 0
  pid="$(cat "$D/scan_filter.pid" 2>/dev/null)"
  [[ "$pid" =~ ^[0-9]+$ ]] || return 0
  timeout 30 docker exec limo_gazebo_humble bash -lc \
    "kill -INT $pid 2>/dev/null; for i in 1 2 3 4 5; do kill -0 $pid 2>/dev/null || exit 0; sleep 1; done; kill -TERM $pid 2>/dev/null; true" >/dev/null 2>&1 || true
}
stop_mover() {
  local pid
  [ -f "$D/mover.pid" ] || return 0
  pid="$(cat "$D/mover.pid" 2>/dev/null)"
  [[ "$pid" =~ ^[0-9]+$ ]] || return 0
  timeout 30 docker exec limo_gazebo_humble bash -lc \
    "kill -TERM $pid 2>/dev/null; for i in 1 2 3 4 5; do kill -0 $pid 2>/dev/null || exit 0; sleep 1; done; kill -KILL $pid 2>/dev/null; true" >/dev/null 2>&1 || true
}
cleanup() {
  [ "$CLEANED" -eq 1 ] && return
  CLEANED=1
  stop_mover
  stop_filter
  stop_extra
  timeout 300 bash "$SIMCTL" stop >/dev/null 2>&1 || true
  if [ -f "$D/groundtruth.csv" ] && [ -f "$D/race_node_real.json" ]; then
    python3 "$HERE/sim_groundtruth.py" --outdir "$D" --summarize > "$D/verification.log" 2>&1 || true
  fi
  bash "$LOCKER" release >/dev/null 2>&1 || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
if [ -e "$D" ]; then
  echo "refusing to overwrite existing evidence: $D" >&2
  bash "$LOCKER" release >/dev/null 2>&1 || true
  CLEANED=1
  exit 2
fi
mkdir -p "$D"
python3 - "$RACE" "$D" "$WORLD" "$@" <<'PY'
import hashlib,json,sys
from pathlib import Path
race,out,world=map(str,sys.argv[1:4])
root=Path(race).parents[1]
files=[p for folder in ('race','diag','config') for p in (Path(race).parent/folder).rglob('*')
       if p.is_file() and p.suffix in ('.py','.yaml','.sh') and 'maps' not in p.parts
       and '__pycache__' not in p.parts and 'sim_worlds' not in p.parts and 'tests' not in p.parts]
hashes={str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(files)}
Path(out,'source_manifest.json').write_text(json.dumps(dict(files=hashes,world=world,
    world_sha256=hashlib.sha256(Path(world).read_bytes()).hexdigest(),
    arguments=sys.argv[4:]),indent=2))
PY
[ $? -eq 0 ] || exit 2
# Add only the state-observation plugin to a private copy; leave course geometry intact.
python3 - "$WORLD" "$D/observed.world" <<'PY'
from pathlib import Path
import sys
text=Path(sys.argv[1]).read_text()
if 'libgazebo_ros_state.so' not in text:
    plugin='<plugin name="preflight_state" filename="libgazebo_ros_state.so"><ros><namespace>/gazebo</namespace></ros><update_rate>50.0</update_rate></plugin>'
    if '</world>' not in text: raise ValueError('not a world file')
    text=text.replace('</world>',plugin+'</world>',1)
Path(sys.argv[2]).write_text(text)
PY
[ $? -eq 0 ] || exit 2
export SIM_WORLD="$D/observed.world"
cat > "$D/clock.yaml" <<'YAML'
/gazebo:
  ros__parameters:
    publish_rate: 100.0
YAML
export SIM_PARAMS_FILE="$D/clock.yaml"

start_sim() {
  timeout 300 bash "$SIMCTL" stop >/dev/null || return 1
  timeout 300 bash "$SIMCTL" start >/dev/null || return 1
  # This parameter must be supplied at Gazebo creation. Changing its declared
  # value at runtime does not recreate the publisher's existing timer.
  for attempt in $(seq 1 8); do
    timeout 5 docker exec limo_gazebo_humble bash -lc \
      'source /opt/ros/humble/setup.bash && ros2 param get /gazebo publish_rate' > "$D/clock_rate.log" 2>&1 || true
    grep -qx 'Double value is: 100[.]0' "$D/clock_rate.log" && return 0
    sleep 1
  done
  return 1
}
start_loc() {
  timeout 60 docker exec -d limo_gazebo_humble bash -lc "cd $WS && source /opt/ros/humble/setup.bash && exec python3 -u $SCRIPT --sim --yes --hold --map-name sim_track --logdir $D --timeout 1500 $LOC_ARGS > $D/$1 2>&1" || return 1
  for i in $(seq 1 14); do
    if grep -q "localization is up" "$D/$1" 2>/dev/null; then
      python3 - "$D/$LOC_JSON" <<'PY'
import json,sys
raise SystemExit(0 if json.load(open(sys.argv[1])).get('ok') else 1)
PY
      return $?
    fi
    sleep 1
  done
  return 1
}
start_filter() {
  [ -z "$SCAN_FILTER" ] && return 0
  stop_filter
  timeout 60 docker exec -d limo_gazebo_humble bash -lc "cd $WS && source /opt/ros/humble/setup.bash && echo \$\$ > $D/scan_filter.pid && exec python3 -u $SCAN_FILTER_SCRIPT $SCAN_FILTER_ARGS > $D/scan_filter.log 2>&1" || return 1
  for i in $(seq 1 20); do
    if grep -q "no-return as 0.0" "$D/scan_filter.log" 2>/dev/null; then
      for j in $(seq 1 15); do
        n=$(timeout 20 docker exec limo_gazebo_humble bash -lc 'source /opt/ros/humble/setup.bash && ros2 topic list 2>/dev/null' | grep -cx "${SCAN_FILTER}")
        [ "$n" = "1" ] && echo "  scan filter publishing $SCAN_FILTER" && return 0
        sleep 2
      done
      return 1
    fi
    sleep 1
  done
  return 1
}
start_monitor() {
  timeout 60 docker exec -d limo_gazebo_humble bash -lc "cd $WS && source /opt/ros/humble/setup.bash && exec python3 -u $HERE/sim_groundtruth.py --world $D/observed.world --outdir $D > $D/groundtruth.log 2>&1" || return 1
  for i in $(seq 1 15); do
    grep -q "ground truth monitor ready" "$D/groundtruth.log" 2>/dev/null && return 0
    sleep 1
  done
  return 1
}
start_mover() {
  [ -z "$MOVER" ] && return 0
  stop_mover
  timeout 60 docker exec -d limo_gazebo_humble bash -lc "cd $WS && source /opt/ros/humble/setup.bash && echo \$\$ > $D/mover.pid && exec python3 -u $MOVER_SCRIPT --pattern $MOVER --duration $MOVER_DURATION $MOVER_ARGS > $D/mover.log 2>&1" || return 1
  for i in $(seq 1 20); do
    if grep -q "service is up" "$D/mover.log" 2>/dev/null; then sleep 8; return 0; fi
    sleep 1
  done
  return 1
}
run_race() {
  local race_line ws_quoted
  if [ -n "${RACE_CMD:-}" ]; then
    race_line="LIMO_LOGDIR=$D $RACE_CMD"
  else
    printf -v race_line '%q ' python3 -u "$RACE_SCRIPT" --sim --yes --map-name sim_track --logdir "$D" "$@" --timeout "$RACE_TIMEOUT"
  fi
  printf -v ws_quoted '%q' "$WS"
  timeout $((RACE_TIMEOUT + 90)) docker exec limo_gazebo_humble bash -lc "cd $ws_quoted && source /opt/ros/humble/setup.bash && $race_line" > "$D/run.log" 2>&1
  echo "race exit=$?"
}
start_sim || { echo 'sim failed'; exit 1; }
echo "sim up (world $(basename "$WORLD"))${MOVER:+ mover=$MOVER}${SCAN_FILTER:+ scan=$SCAN_FILTER}"
start_filter || { echo 'scan filter failed'; exit 1; }
start_extra || { echo 'extra node failed'; exit 1; }
run_pre_race || { echo 'pre-race command failed'; exit 1; }
if [ -z "${SKIP_LOC:-}" ]; then
  start_loc loc.log || { echo 'localization failed'; exit 1; }
else
  echo 'SKIP_LOC: the run brings up localization itself'
fi
start_monitor || { echo 'ground truth recorder failed'; exit 1; }
start_mover || { echo 'mover failed'; exit 1; }
run_race "$@"
if grep -q 'REFUSING TO START' "$D/run.log" 2>/dev/null; then
  echo 'self check refused - one retry'
  cp "$D/run.log" "$D/run_refused.log"
  start_sim || exit 1
  start_filter || exit 1
  start_extra || exit 1
  run_pre_race || exit 1
  if [ -z "${SKIP_LOC:-}" ]; then start_loc loc2.log || exit 1; fi
  start_monitor || exit 1
  start_mover || exit 1
  run_race "$@"
fi
cleanup
tail -4 "$D/run.log"
cat "$D/verification.log" 2>/dev/null || true
python3 - "$D/groundtruth_summary.json" <<'PY'
import json,sys
try: ok=json.load(open(sys.argv[1])).get('pass_run',False)
except (OSError,ValueError): ok=False
raise SystemExit(0 if ok else 1)
PY
