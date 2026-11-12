#!/usr/bin/env bash
# usage: sim_lock.sh acquire <owner> [wait_s] | release <owner> | status | steal <owner>
set -uo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RACE="$(cd "$HERE/.." && pwd)"
REPO="$(cd "$RACE/../.." && pwd)"
if [ -n "${SIM_LOCK_PATH:-}" ]; then
  LOCK="$SIM_LOCK_PATH"
elif [ -n "${SIM_CONTAINER:-}" ] && [ "$SIM_CONTAINER" != limo_gazebo_humble ]; then
  [[ "$SIM_CONTAINER" =~ ^[[:alnum:]][[:alnum:]_.-]*$ ]] || exit 2
  LOCK="$REPO/logs/tmp/sim_lock_$SIM_CONTAINER"
else
  LOCK="$REPO/logs/tmp/sim_lock"
fi
PIDDIR="$REPO/logs/tmp/pids"
mkdir -p "$(dirname "$LOCK")" "$PIDDIR"

holder_alive() {
  [ -f "$LOCK" ] || return 1
  local pid
  pid="$(awk 'NR==1{print $1}' "$LOCK" 2>/dev/null)"
  [ -n "${pid:-}" ] || return 1
  kill -0 "$pid" 2>/dev/null
}

case "${1:-status}" in
  acquire)
    OWNER="${2:-unknown}"
    WAIT="${3:-0}"
    T0=$(date +%s)
    while true; do
      if holder_alive; then
        if [ "$(( $(date +%s) - T0 ))" -ge "$WAIT" ]; then
          echo "sim_lock: held by $(cat "$LOCK")"
          exit 1
        fi
        sleep 5
        continue
      fi
      if [ -f "$LOCK" ]; then
        echo "sim_lock: clearing stale lock from $(cat "$LOCK")"
        rm -f "$LOCK"
      fi
      printf '%d %s %s\n' "$PPID" "$OWNER" "$(date -Is)" > "$LOCK"
      sleep 0.3
      if [ "$(awk 'NR==1{print $1}' "$LOCK")" = "$PPID" ]; then
        echo "sim_lock: acquired by $OWNER (pid $PPID)"
        exit 0
      fi
    done
    ;;
  release)
    if [ -f "$LOCK" ]; then
      HOLD="$(awk 'NR==1{print $1}' "$LOCK")"
      if [ "$HOLD" = "$PPID" ] || [ "${2:-}" = "force" ]; then
        rm -f "$LOCK"
        echo "sim_lock: released"
      else
        echo "sim_lock: not ours (held by $HOLD, we are $PPID), leaving it"
        exit 1
      fi
    else
      echo "sim_lock: nothing to release"
    fi
    ;;
  status)
    if holder_alive; then
      echo "held: $(cat "$LOCK")"
    elif [ -f "$LOCK" ]; then
      echo "stale: $(cat "$LOCK")"
    else
      echo "free"
    fi
    ;;
  steal)
    rm -f "$LOCK"
    printf '%d %s %s\n' "$PPID" "${2:-unknown}" "$(date -Is)" > "$LOCK"
    echo "sim_lock: stolen by ${2:-unknown} (pid $PPID)"
    ;;
  *)
    echo "usage: sim_lock.sh acquire <owner> [wait_s] | release <owner> | status | steal <owner>" >&2
    exit 2
    ;;
esac
