#!/usr/bin/env bash
set -uo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RACE="$(cd "$HERE/.." && pwd)"
WS="$(cd "$RACE/../.." && pwd)"
LOCKER="$HERE/sim_lock.sh"
SIMCTL="${SIMCTL:-$HERE/simctl.sh}"
TAG="$1"; shift
WORLD="${WORLD:-}"
LOC="${LOC:-amcl}"
MOVER="${MOVER:-}"
LOCK_WAIT="${LOCK_WAIT:-1800}"
D="logs/tmp/$TAG"
if [ "$LOC" = carto ]; then SCRIPT=real/race/localization/launch_carto_loc.py
else SCRIPT=real/race/localization/launch_amcl.py; fi

bash "$LOCKER" acquire "run_sim:$TAG" "$LOCK_WAIT" || exit 3
cleanup() {
  timeout 300 bash "$SIMCTL" stop >/dev/null 2>&1 || true
  bash "$LOCKER" release >/dev/null 2>&1 || true
}
trap cleanup EXIT INT TERM

start_sim() {
  timeout 300 bash "$SIMCTL" stop >/dev/null || return 1
  if [ -n "$WORLD" ]; then export SIM_WORLD="$WORLD"; fi
  timeout 300 bash "$SIMCTL" start >/dev/null || return 1
}
start_loc() {
  timeout 60 docker exec limo_gazebo_humble bash -lc "cd $WS && source /opt/ros/humble/setup.bash && exec python3 -u $SCRIPT --sim --yes --hold --map-name sim_track --logdir $D --timeout 1500 > $D/$1 2>&1"
  for i in $(seq 1 14); do
    grep -q "localization is up" "$D/$1" 2>/dev/null && return 0
    sleep 5
  done
  return 1
}
start_mover() {
  [ -z "$MOVER" ] && return 0
  timeout 60 docker exec limo_gazebo_humble bash -lc "cd $WS && source /opt/ros/humble/setup.bash && exec python3 -u real/race/sim_worlds/dynamic_obstacle.py --pattern $MOVER --duration 900 > $D/mover.log 2>&1"
  sleep 8
}
run_race() {
  timeout 1200 docker exec limo_gazebo_humble bash -lc "cd $WS && source /opt/ros/humble/setup.bash && python3 -u real/race/race_node_real.py --sim --yes --map-name sim_track --logdir $D $* --timeout 700" > "$D/run.log" 2>&1
  echo "race exit=$?"
}

start_sim || { echo "sim failed"; exit 1; }
echo "sim up${WORLD:+ (world $(basename "$WORLD"))}${MOVER:+ mover=$MOVER}"
rm -rf "$D"; mkdir -p "$D"
start_loc loc.log || echo "localization bring-up did not confirm, continuing"
start_mover
run_race "$@"
if grep -q "REFUSING TO START" "$D/run.log" 2>/dev/null; then
  echo "self check refused - one retry"
  cp "$D/run.log" "$D/run_refused.log"
  start_sim || { echo "sim failed on retry"; exit 1; }
  start_loc loc2.log || true
  start_mover
  run_race "$@"
fi
tail -4 "$D/run.log"
