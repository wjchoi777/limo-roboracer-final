#!/usr/bin/env bash
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"

usage() {
  cat <<USAGE
record_bag.sh - insurance recording for a run that went wrong

usage: record_bag.sh [--duration SEC] [--outdir DIR] [--topics "A B"] [--help]

  --duration SEC  stop after SEC seconds (default: run until Ctrl+C)
  --outdir DIR    parent directory for the bag (default logs/bags)
  --topics "A B"  record these topics instead of the default set

Default topics: /scan /odom /odom/filtered /imu /tf /tf_static /cmd_vel /limo_status
Storage: sqlite3. Bags are gitignored - keep them on the robot, not in git.
Not part of the normal routine; use it only to debug a specific bad run.
USAGE
}

DURATION=""
OUTDIR=""
TOPICS="/scan /odom /odom/filtered /imu /tf /tf_static /cmd_vel /limo_status"
while [ $# -gt 0 ]; do
  case "$1" in
    --duration) DURATION="$2"; shift 2 ;;
    --outdir) OUTDIR="$2"; shift 2 ;;
    --topics) TOPICS="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "unknown argument: $1" >&2; usage >&2; exit 2 ;;
  esac
done

RAW_MODEL="unknown"
[ -r /proc/device-tree/model ] && RAW_MODEL="$(tr -d '\0' < /proc/device-tree/model)"
case "$RAW_MODEL" in
  *Orin*) MODEL=PRO ;;
  *Nano*|*Jetson*) MODEL=LIMO1 ;;
  *) MODEL=SIM ;;
esac
HOST="$(hostname)"
CONFIG="$REPO/real/config/default_${MODEL}.yaml"
[ -f "$CONFIG" ] || CONFIG="$REPO/real/config/default_PRO.yaml"
[ -n "$OUTDIR" ] || OUTDIR="$REPO/logs/bags"
mkdir -p "$OUTDIR"
BAG="$OUTDIR/${MODEL}_${HOST}_$(date +%Y%m%d_%H%M%S)"

echo "model=$MODEL hostname=$HOST config=$CONFIG"
echo "bag=$BAG"
echo "topics: $TOPICS"

if ! command -v ros2 >/dev/null 2>&1; then
  echo "ros2 is not on PATH - source /opt/ros/humble/setup.bash first" >&2
  exit 1
fi

MISSING=""
AVAIL="$(timeout 30 ros2 topic list 2>/dev/null)"
REC=""
for t in $TOPICS; do
  if echo "$AVAIL" | grep -qx "$t"; then
    REC="$REC $t"
  else
    MISSING="$MISSING $t"
  fi
done
[ -n "$MISSING" ] && echo "missing, not recorded:$MISSING"
if [ -z "$REC" ]; then
  echo "none of the requested topics exist - nothing to record" >&2
  exit 1
fi

CMD=(ros2 bag record --storage sqlite3 -o "$BAG")
[ -n "$DURATION" ] && CMD+=(--max-cache-size 104857600)
CMD+=($REC)

echo "recording${DURATION:+ for ${DURATION}s} - Ctrl+C to stop"
if [ -n "$DURATION" ]; then
  timeout --signal=INT "$DURATION" "${CMD[@]}"
else
  "${CMD[@]}"
fi
rc=$?
echo "bag closed (rc=$rc): $BAG"
du -sh "$BAG" 2>/dev/null || true
