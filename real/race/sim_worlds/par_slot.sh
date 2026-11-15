#!/usr/bin/env bash
# Runs one simulation inside the container on an isolated slot: its own
# ROS_DOMAIN_ID and GAZEBO_MASTER_URI, its own process groups, its own log dir.
# Started only by par_run.sh. Screening tool: timings measured here share 16
# cores with the other slots, so final verdicts still come from run_sim.sh.
set -uo pipefail
WS=/home/wj/LIMO_GAZEBO/ws_limo_humble
RACE=$WS/real/race
TAG="${TAG:?}"; SLOT="${SLOT:?}"
D=$WS/logs/tmp/$TAG
WORLD="${WORLD:-$WS/src/limo_ros2/limo_car/worlds/roboracer/ifac_roboracer.world}"
STRESS_CFG="${STRESS_CFG:-}"
STRESS_SEED="${STRESS_SEED:-7}"
MOVER="${MOVER:-}"
MOVER_SCRIPT="${MOVER_SCRIPT:-$RACE/sim_worlds/dynamic_obstacle.py}"
MOVER_ARGS="${MOVER_ARGS:-}"
MOVER_DURATION="${MOVER_DURATION:-900}"
RACE_SCRIPT="${RACE_SCRIPT:-$RACE/race_node_real.py}"
RACE_TIMEOUT="${RACE_TIMEOUT:-700}"
MAP_NAME="${MAP_NAME:-sim_track}"

export ROS_DOMAIN_ID=$((40 + SLOT))
export GAZEBO_MASTER_URI=http://127.0.0.1:$((11345 + SLOT))
export ROS_LOCALHOST_ONLY=0
set +u
source /opt/ros/humble/setup.bash
source $WS/install/setup.bash
set -u
cd "$WS"

[ -e "$D" ] && { echo "refusing to overwrite evidence: $D"; exit 2; }
mkdir -p "$D"
echo "slot $SLOT domain $ROS_DOMAIN_ID master $GAZEBO_MASTER_URI tag $TAG" > "$D/slot.txt"

python3 - "$RACE" "$D" "$WORLD" "$MOVER" "$@" <<'MANIFEST'
import hashlib,json,sys
from pathlib import Path
race,out,world,mover=map(str,sys.argv[1:5])
root=Path(race).parents[1]
files=[p for folder in ('race','diag','config') for p in (Path(race).parent/folder).rglob('*')
       if p.is_file() and p.suffix in ('.py','.yaml','.sh') and 'maps' not in p.parts
       and '__pycache__' not in p.parts and 'sim_worlds' not in p.parts and 'tests' not in p.parts]
hashes={str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(files)}
Path(out,'source_manifest.json').write_text(json.dumps(dict(files=hashes,world=world,
    world_sha256=hashlib.sha256(Path(world).read_bytes()).hexdigest(),mover=mover,
    arguments=sys.argv[5:]),indent=2))
MANIFEST
[ $? -eq 0 ] || exit 2

python3 - "$WORLD" "$D/observed.world" <<'PY'
from pathlib import Path
import sys
text = Path(sys.argv[1]).read_text()
if 'libgazebo_ros_state.so' not in text:
    plugin = ('<plugin name="preflight_state" filename="libgazebo_ros_state.so">'
              '<ros><namespace>/gazebo</namespace></ros><update_rate>50.0</update_rate></plugin>')
    if '</world>' not in text:
        raise ValueError('not a world file')
    text = text.replace('</world>', plugin + '</world>', 1)
Path(sys.argv[2]).write_text(text)
PY
[ $? -eq 0 ] || exit 2
cat > "$D/clock.yaml" <<'YAML'
/gazebo:
  ros__parameters:
    publish_rate: 100.0
YAML
FAULT_ARG=""
if [ -n "$STRESS_CFG" ]; then
  cp "$STRESS_CFG" "$D/fault_config.json"
  FAULT_ARG="fault_config:=$D/fault_config.json fault_seed:=$STRESS_SEED"
fi

PGIDS=()
cleanup() {
  for g in "${PGIDS[@]:-}"; do
    [ -n "$g" ] || continue
    kill -INT -"$g" 2>/dev/null
  done
  sleep 6
  for g in "${PGIDS[@]:-}"; do
    [ -n "$g" ] || continue
    kill -TERM -"$g" 2>/dev/null
  done
  sleep 3
  for g in "${PGIDS[@]:-}"; do
    [ -n "$g" ] || continue
    kill -KILL -"$g" 2>/dev/null
  done
  left=$(ps -eo pid,args --no-headers | grep -F "$D" | grep -v ' grep ' | awk '{print $1}' | tr '\n' ' ')
  if [ -n "${left// /}" ]; then
    kill -KILL $left 2>/dev/null
  fi
  if [ -f "$D/groundtruth.csv" ] && [ -f "$D/race_node_real.json" ]; then
    python3 "$RACE/tools/sim_groundtruth.py" --outdir "$D" --summarize > "$D/verification.log" 2>&1
  fi
  chown -R "${HOST_UID:-1000}:${HOST_GID:-1000}" "$D" 2>/dev/null
}
trap cleanup EXIT

NGROUP=0
start_group() {
  NGROUP=$((NGROUP + 1))
  local pf="$D/pg_$NGROUP.pid"
  setsid bash -lc "echo \$\$ > $pf; $1" > "$2" 2>&1 &
  for i in 1 2 3 4 5 6 7 8 9 10; do
    [ -s "$pf" ] && break
    sleep 0.3
  done
  PGIDS+=("$(cat "$pf" 2>/dev/null)")
}

start_group "export ROS_DOMAIN_ID=$ROS_DOMAIN_ID GAZEBO_MASTER_URI=$GAZEBO_MASTER_URI; \
  source /opt/ros/humble/setup.bash && source $WS/install/setup.bash && cd $WS && \
  exec ros2 launch $RACE/sim_worlds/stress_sim.launch.py gui:=false \
    world:=$D/observed.world params_file:=$D/clock.yaml $FAULT_ARG" "$D/sim.log" >/dev/null
for i in $(seq 1 24); do
  n=$(timeout 10 ros2 topic list 2>/dev/null | grep -xE '/scan_raw|/odom_raw' | wc -l)
  [ "$n" = "2" ] && break
  sleep 5
done
[ "$n" = "2" ] || { echo "sim failed to come up"; exit 1; }
rate=""
for i in 1 2 3 4 5 6 7 8; do
  rate=$(timeout 10 ros2 param get /gazebo publish_rate 2>/dev/null)
  [ "$rate" = "Double value is: 100.0" ] && break
  sleep 2
done
echo "clock $rate" >> "$D/slot.txt"
[ "$rate" = "Double value is: 100.0" ] || { echo "clock rate not 100 Hz: $rate"; exit 1; }

start_group "export ROS_DOMAIN_ID=$ROS_DOMAIN_ID GAZEBO_MASTER_URI=$GAZEBO_MASTER_URI; \
  source /opt/ros/humble/setup.bash && cd $WS && \
  exec python3 -u $RACE/localization/launch_amcl.py --sim --yes --hold \
    --map-name $MAP_NAME --logdir $D --timeout 1500" "$D/loc.log" >/dev/null
ok=0
for i in $(seq 1 40); do
  grep -q "localization is up" "$D/loc.log" 2>/dev/null && { ok=1; break; }
  sleep 2
done
[ "$ok" = 1 ] || { echo "localization failed"; exit 1; }

start_group "export ROS_DOMAIN_ID=$ROS_DOMAIN_ID GAZEBO_MASTER_URI=$GAZEBO_MASTER_URI; \
  source /opt/ros/humble/setup.bash && cd $WS && \
  exec python3 -u $RACE/tools/sim_groundtruth.py --world $D/observed.world \
    --outdir $D" "$D/groundtruth.log" >/dev/null
ok=0
for i in $(seq 1 30); do
  grep -q "ground truth monitor ready" "$D/groundtruth.log" 2>/dev/null && { ok=1; break; }
  sleep 2
done
[ "$ok" = 1 ] || { echo "ground truth recorder failed"; exit 1; }

if [ -n "$MOVER" ]; then
  start_group "export ROS_DOMAIN_ID=$ROS_DOMAIN_ID GAZEBO_MASTER_URI=$GAZEBO_MASTER_URI; \
    source /opt/ros/humble/setup.bash && cd $WS && \
    exec python3 -u $MOVER_SCRIPT --pattern $MOVER --duration $MOVER_DURATION $MOVER_ARGS" \
    "$D/mover.log" >/dev/null
  ok=0
  for i in $(seq 1 30); do
    grep -q "service is up" "$D/mover.log" 2>/dev/null && { ok=1; break; }
    sleep 2
  done
  [ "$ok" = 1 ] || { echo "mover failed"; exit 1; }
  sleep 8
fi

timeout $((RACE_TIMEOUT + 90)) python3 -u "$RACE_SCRIPT" --sim --yes --map-name "$MAP_NAME" \
  --logdir "$D" "$@" --timeout "$RACE_TIMEOUT" > "$D/run.log" 2>&1
echo "race exit=$?"
tail -3 "$D/run.log"
