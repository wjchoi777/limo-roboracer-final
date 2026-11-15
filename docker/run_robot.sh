#!/usr/bin/env bash
set -euo pipefail

IMAGE="${IMAGE:-wj7777/limo_race:latest}"
NAME="${NAME:-limo_race}"
WORKDIR_HOST="${WORKDIR_HOST:-/home/agilex/Documents}"
WORKDIR_CONT="$WORKDIR_HOST"

usage() {
  cat <<USAGE
run_robot.sh - create or re-enter the limo_race container on the real robot

usage: run_robot.sh [--model LIMO1|PRO] [--image NAME] [--name NAME]
                    [--recreate] [--cmd "..."] [--help]

  --model M     container flavour (default PRO: no device mapping, topics only)
  --image NAME  image to run (default $IMAGE)
  --name NAME   container name (default $NAME)
  --recreate    remove an existing container of that name first
  --cmd "..."   run one command in the container instead of a shell

The default is PRO for every robot: bringup stays outside this container and we
only share topics. Pass --model LIMO1 only when bringup must run inside this
container; it then maps /dev/ttyTHS1, /dev/ttyUSB0 and /dev/bus/usb.
PRO (Jetson Orin Nano): bringup is expected on the host, so this container only
shares topics - it inherits the host ROS_DOMAIN_ID / RMW_IMPLEMENTATION over
host networking and maps no serial device.
USAGE
}

MODEL=""
RECREATE=0
CMD=""
while [ $# -gt 0 ]; do
  case "$1" in
    --model) MODEL="$2"; shift 2 ;;
    --image) IMAGE="$2"; shift 2 ;;
    --name) NAME="$2"; shift 2 ;;
    --recreate) RECREATE=1; shift ;;
    --cmd) CMD="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "unknown argument: $1" >&2; usage >&2; exit 2 ;;
  esac
done

detect_model() {
  local m=""
  [ -r /proc/device-tree/model ] && m="$(tr -d '\0' < /proc/device-tree/model)"
  case "$m" in
    *Orin*) echo PRO ;;
    *Nano*) echo LIMO1 ;;
    *) echo UNKNOWN ;;
  esac
}

[ -n "$MODEL" ] || MODEL=PRO
RAW_MODEL="$( [ -r /proc/device-tree/model ] && tr -d '\0' < /proc/device-tree/model || echo unknown )"

echo "model=$MODEL hostname=$(hostname) device-tree=\"$RAW_MODEL\" image=$IMAGE container=$NAME"

OVERLAY_FUNCTIONS_ONLY=1 source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../real/race/tools/overlay.sh"
DRIVER_WS="$(limo_driver_ws "$WORKDIR_HOST")" || DRIVER_WS=""
if [ -n "$DRIVER_WS" ]; then
  echo "driver workspace: $DRIVER_WS (sourced in the container with: source real/race/tools/overlay.sh)"
else
  echo "warning: no driver workspace found under $WORKDIR_HOST - /limo_status checks will report it missing" >&2
fi

if [[ "$MODEL" != "PRO" && "$MODEL" != "LIMO1" ]]; then
  echo "could not tell the model from /proc/device-tree/model - pass --model LIMO1 or --model PRO" >&2
  exit 1
fi

TTY_FLAGS=()
[ -t 0 ] && TTY_FLAGS=(-i -t)

if [ "$RECREATE" -eq 1 ] && docker ps -a --format '{{.Names}}' | grep -qx "$NAME"; then
  echo "removing the existing container $NAME"
  docker rm -f "$NAME" >/dev/null
fi

if docker ps -a --format '{{.Names}}' | grep -qx "$NAME"; then
  MISMATCH=""
  CUR_ID="$(docker inspect -f '{{.Image}}' "$NAME")"
  WANT_ID="$(docker image inspect -f '{{.Id}}' "$IMAGE" 2>/dev/null || echo '')"
  if [ -z "$WANT_ID" ] || [ "$CUR_ID" != "$WANT_ID" ]; then
    MISMATCH="$MISMATCH\n  image ID:     container '$CUR_ID', requested local image '$WANT_ID'"
  fi
  CUR_MODEL="$(docker inspect -f '{{range .Config.Env}}{{println .}}{{end}}' "$NAME" 2>/dev/null | sed -n 's/^LIMO_MODEL=//p' | head -1)"
  if [ "$CUR_MODEL" != "$MODEL" ]; then
    MISMATCH="$MISMATCH\n  LIMO_MODEL:   running '$CUR_MODEL' but asked for '$MODEL'"
  fi
  CUR_DOMAIN="$(docker inspect -f '{{range .Config.Env}}{{println .}}{{end}}' "$NAME" 2>/dev/null | sed -n 's/^ROS_DOMAIN_ID=//p' | head -1)"
  WANT_DOMAIN="${ROS_DOMAIN_ID:-0}"
  if [ "$CUR_DOMAIN" != "$WANT_DOMAIN" ]; then
    MISMATCH="$MISMATCH\n  ROS_DOMAIN_ID: running '$CUR_DOMAIN' but asked for '$WANT_DOMAIN'"
  fi
  for KEY in RMW_IMPLEMENTATION ROS_LOCALHOST_ONLY; do
    CUR_VALUE="$(docker inspect -f '{{range .Config.Env}}{{println .}}{{end}}' "$NAME" | sed -n "s/^${KEY}=//p" | head -1)"
    if [ "$KEY" = "RMW_IMPLEMENTATION" ]; then
      WANT_VALUE="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
    else
      WANT_VALUE="${ROS_LOCALHOST_ONLY:-0}"
    fi
    if [ "$CUR_VALUE" != "$WANT_VALUE" ]; then
      MISMATCH="$MISMATCH\n  $KEY: running '$CUR_VALUE' but asked for '$WANT_VALUE'"
    fi
  done
  CUR_MOUNT="$(docker inspect -f '{{range .Mounts}}{{if eq .Destination "'"$WORKDIR_CONT"'"}}{{.Source}}{{end}}{{end}}' "$NAME" 2>/dev/null || echo '')"
  if [ "$CUR_MOUNT" != "$WORKDIR_HOST" ]; then
    MISMATCH="$MISMATCH\n  workspace:    mounted from '$CUR_MOUNT' but asked for '$WORKDIR_HOST'"
  fi
  if [ -n "$MISMATCH" ]; then
    echo "ERROR: the existing container $NAME does not match what you asked for:"
    printf '%b\n' "$MISMATCH"
    echo ""
    echo "re-create it so the new settings take effect:"
    echo "  docker rm -f $NAME && $0 $*"
    echo "or pass --recreate to do that automatically"
    exit 3
  fi
  if ! docker ps --format '{{.Names}}' | grep -qx "$NAME"; then
    echo "starting the existing container $NAME"
    docker start "$NAME" >/dev/null
  fi
  if [ -n "$CMD" ]; then
    exec docker exec "${TTY_FLAGS[@]}" -w "$WORKDIR_CONT" "$NAME" bash -lc "$CMD"
  fi
  exec docker exec "${TTY_FLAGS[@]}" -w "$WORKDIR_CONT" "$NAME" bash
fi

ARGS=(
  --name "$NAME"
  --network host
  --privileged
  --restart no
  -v "$WORKDIR_HOST:$WORKDIR_CONT:rw"
  -v /etc/localtime:/etc/localtime:ro
  -w "$WORKDIR_CONT"
  -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"
  -e "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
  -e "ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-0}"
  -e "LIMO_MODEL=$MODEL"
  -e "LIMO_DOCUMENTS=$WORKDIR_CONT"
  -e "LIMO_DRIVER_WS=$DRIVER_WS"
)

if [ "$MODEL" = "LIMO1" ]; then
  for d in /dev/ttyTHS1 /dev/ttyUSB0; do
    if [ -e "$d" ]; then
      ARGS+=(--device "$d:$d")
    else
      echo "warning: $d is missing on the host, skipping that mapping" >&2
    fi
  done
  ARGS+=(-v /dev/bus/usb:/dev/bus/usb)
fi

echo "creating $NAME"
if [ -n "$CMD" ]; then
  exec docker run "${TTY_FLAGS[@]}" "${ARGS[@]}" "$IMAGE" bash -lc "$CMD"
fi
exec docker run "${TTY_FLAGS[@]}" "${ARGS[@]}" "$IMAGE" bash
