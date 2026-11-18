#!/usr/bin/env bash
set -uo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
CFG="$REPO/real/config/robot.yaml"
LOGDIR="${LIMO_LOGDIR:-$REPO/logs/bringup_$(date +%Y%m%d_%H%M%S)}"
TELEOP_LAUNCH="${TELEOP_LAUNCH:-wego teleop_launch.py}"
ACK_LAUNCH="${ACK_LAUNCH:-limo_base limo_base_ackerman.launch.py}"
WAIT_S="${WAIT_S:-25}"
YES=0
KEEP_CAMERA=0

usage() {
  cat <<USAGE
bringup_switch.sh - class teleop_launch, then swap limo_base for limo_ackerman_base

usage: bringup_switch.sh [--yes] [--keep-camera] [--help]

  --yes          do not ask before terminating the limo_base PIDs it found
  --keep-camera  leave the camera nodes of teleop_launch running

It starts "$TELEOP_LAUNCH", terminates only the limo_base process IDs it printed
(never limo_ackerman_base, never a pattern kill), starts "$ACK_LAUNCH", then the
/cmd_vel -> /limo/ack_cmd relay. Ctrl+C stops the relay, the Ackermann driver and
the teleop launch, in that order. Turn the remote control OFF before running it.
Logs: \$LIMO_LOGDIR or $REPO/logs/bringup_<stamp>
USAGE
}

while [ $# -gt 0 ]; do
  case "$1" in
    --yes) YES=1; shift ;;
    --keep-camera) KEEP_CAMERA=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "unknown argument: $1" >&2; usage >&2; exit 2 ;;
  esac
done

mkdir -p "$LOGDIR"
echo "logs: $LOGDIR"
echo "user: $(whoami), HOME=$HOME, ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-unset (0)}"

TELEOP_PID=""
ACK_PID=""
RELAY_PID=""

stop_pid() {
  local pid="$1" name="$2"
  [ -n "$pid" ] || return 0
  kill -0 "$pid" 2>/dev/null || return 0
  echo "stopping $name (pid $pid)"
  kill -INT "$pid" 2>/dev/null
  for _ in $(seq 1 50); do
    kill -0 "$pid" 2>/dev/null || return 0
    sleep 0.2
  done
  kill -TERM "$pid" 2>/dev/null
  for _ in $(seq 1 25); do
    kill -0 "$pid" 2>/dev/null || return 0
    sleep 0.2
  done
  echo "warning: $name (pid $pid) is still alive; stop it by hand" >&2
}

cleanup() {
  trap - INT TERM EXIT
  echo ""
  stop_pid "$RELAY_PID" "relay"
  stop_pid "$ACK_PID" "ackermann driver"
  stop_pid "$TELEOP_PID" "teleop launch"
  echo "bringup stopped. logs: $LOGDIR"
}
trap cleanup INT TERM EXIT

wait_topic() {
  local topic="$1" secs="$2" i
  for i in $(seq 1 "$secs"); do
    if timeout 10 ros2 topic list 2>/dev/null | grep -qx "$topic"; then
      return 0
    fi
    sleep 1
  done
  return 1
}

topic_hz() {
  timeout 20 ros2 topic hz "$1" --window 20 2>/dev/null \
    | sed -n 's/^average rate: \([0-9.]*\).*/\1/p' | head -1
}

echo "== 1/5 teleop_launch =="
# shellcheck disable=SC2086
setsid ros2 launch $TELEOP_LAUNCH > "$LOGDIR/teleop_launch.log" 2>&1 &
TELEOP_PID=$!
if ! wait_topic /scan "$WAIT_S"; then
  echo "FAIL: /scan did not appear in ${WAIT_S}s. see $LOGDIR/teleop_launch.log" >&2
  exit 1
fi
echo "/scan is up"

echo "== 2/5 limo_base PIDs =="
mapfile -t PIDS < <(ps -eo pid=,args= \
  | awk '{pid=$1; $1=""; line=$0;
          if (line ~ /limo_base/ && line !~ /limo_ackerman/ && line !~ /awk/) print pid}')
if [ "${#PIDS[@]}" -eq 0 ]; then
  echo "no limo_base process found - teleop_launch may name it differently."
  echo "next step: run  ps -eo pid,args | grep -i limo  and terminate that PID by hand," \
       "then start the Ackermann driver yourself."
else
  for pid in "${PIDS[@]}"; do
    echo "  pid $pid: $(tr -d '\0' < /proc/$pid/cmdline 2>/dev/null | head -c 200)"
  done
  if [ "$YES" -eq 0 ] && [ -t 0 ]; then
    read -r -t 60 -p "terminate these PIDs? [y/N] " ans || ans=""
    case "$ans" in y|Y|yes) ;; *) echo "left running; exiting"; exit 3 ;; esac
  fi
  for pid in "${PIDS[@]}"; do
    stop_pid "$pid" "limo_base"
  done
fi

if [ "$KEEP_CAMERA" -eq 0 ]; then
  echo "== camera (optional) =="
  mapfile -t CAMPIDS < <(ps -eo pid=,args= \
    | awk '{pid=$1; $1=""; line=$0;
            if (line ~ /component_container|orbbec|astra_camera/ && line !~ /awk/) print pid}')
  for pid in "${CAMPIDS[@]:-}"; do
    [ -n "${pid:-}" ] || continue
    echo "  camera pid $pid: $(tr -d '\0' < /proc/$pid/cmdline 2>/dev/null | head -c 160)"
    if [ "$YES" -eq 1 ] || { [ -t 0 ] && read -r -t 60 -p "terminate it? [y/N] " a && \
        case "$a" in y|Y|yes) true ;; *) false ;; esac; }; then
      stop_pid "$pid" "camera"
    fi
  done
fi

echo "== 3/5 ackermann driver =="
# shellcheck disable=SC2086
setsid ros2 launch $ACK_LAUNCH > "$LOGDIR/ackermann_launch.log" 2>&1 &
ACK_PID=$!
if ! wait_topic /odom "$WAIT_S"; then
  echo "FAIL: /odom did not appear in ${WAIT_S}s. see $LOGDIR/ackermann_launch.log" >&2
  exit 1
fi
HZ="$(topic_hz /odom)"
echo "/odom is up at ${HZ:-unknown} Hz"

echo "== 4/5 relay =="
setsid python3 -u "$REPO/real/race/ack_bridge.py" --config "$CFG" \
  > "$LOGDIR/ack_bridge.log" 2>&1 &
RELAY_PID=$!
sleep 2
if ! kill -0 "$RELAY_PID" 2>/dev/null; then
  echo "FAIL: the relay exited. see $LOGDIR/ack_bridge.log" >&2
  exit 1
fi
if ! wait_topic /limo/ack_cmd 10; then
  echo "warning: /limo/ack_cmd is not listed yet; see $LOGDIR/ack_bridge.log" >&2
fi

echo "== 5/5 ready =="
cat <<DONE
bringup is up: lidar, EKF, URDF/TF from teleop_launch, limo_ackerman_base for
motion, relay /cmd_vel -> /limo/ack_cmd. The remote control must stay OFF.
next step, in another shell:
  python3 $REPO/real/diag/handover_check.py
leave this shell open (tmux). Ctrl+C here stops the relay and the driver.
DONE
while kill -0 "$ACK_PID" 2>/dev/null && kill -0 "$RELAY_PID" 2>/dev/null; do
  sleep 2
done
echo "a bringup process exited; cleaning up" >&2
