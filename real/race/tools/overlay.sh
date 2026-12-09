#!/usr/bin/env bash
_OVERLAY_HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
_OVERLAY_REPO="$(cd "$_OVERLAY_HERE/../../.." && pwd)"

limo_overlay_model() {
  if [ -n "${LIMO_MODEL:-}" ]; then
    echo "$LIMO_MODEL"
    return
  fi
  local f board=""
  for f in /proc/device-tree/model /sys/firmware/devicetree/base/model; do
    [ -r "$f" ] && board="$(tr -d '\0' < "$f")" && break
  done
  case "$board" in
    *Orin*) echo PRO ;;
    *Nano*) echo LIMO1 ;;
    *) echo PRO ;;
  esac
}

limo_overlay_names() {
  if [ "$(limo_overlay_model)" = LIMO1 ]; then
    echo "limo_basic_ws limo_ws wego_ws"
  else
    echo "wego_ws limo_basic_ws limo_ws"
  fi
}

limo_driver_ws() {
  local docs ws found="" cand
  local -a roots=()
  for cand in "${1:-}" "${LIMO_DOCUMENTS:-}" "$(dirname "$_OVERLAY_REPO")" \
              "${HOME:-/root}/Documents" "${HOME:-/root}"; do
    [ -n "$cand" ] || continue
    case " ${roots[*]:-} " in *" $cand "*) continue ;; esac
    roots+=("$cand")
  done
  if [ -n "${LIMO_DRIVER_WS:-}" ] && [ -f "$LIMO_DRIVER_WS/install/setup.bash" ]; then
    echo "$LIMO_DRIVER_WS"
    return 0
  fi
  for docs in "${roots[@]}"; do
    for ws in $(limo_overlay_names); do
      if [ -f "$docs/$ws/install/setup.bash" ]; then
        echo "$docs/$ws"
        return 0
      fi
    done
  done
  echo "driver overlay: none of $(limo_overlay_names) has install/setup.bash under: ${roots[*]}" >&2
  for docs in "${roots[@]}"; do
    [ -d "$docs" ] || continue
    found="$(find "$docs" -maxdepth 3 -path '*/install/setup.bash' 2>/dev/null)"
    if [ -n "$found" ]; then
      echo "candidates under $docs (pass one as LIMO_DRIVER_WS=<dir without /install/setup.bash>):" >&2
      printf '  %s\n' $found >&2
    fi
  done
  return 1
}

limo_source_overlay() {
  local ws had_u=0
  [[ $- == *u* ]] && had_u=1
  set +u
  if [ -z "${ROS_DISTRO:-}" ] && [ -f /opt/ros/humble/setup.bash ]; then
    source /opt/ros/humble/setup.bash
  fi
  ws="$(limo_driver_ws "${1:-}")" || { [ "$had_u" = 1 ] && set -u; return 1; }
  if [ "${LIMO_OVERLAY_SOURCED:-}" = "$ws" ]; then
    [ "$had_u" = 1 ] && set -u
    export LIMO_DRIVER_WS="$ws"
    echo "driver overlay: $ws (already sourced)"
    return 0
  fi
  source "$ws/install/setup.bash"
  [ "$had_u" = 1 ] && set -u
  export LIMO_DRIVER_WS="$ws"
  export LIMO_OVERLAY_SOURCED="$ws"
  echo "driver overlay: $ws"
}

if [ "${BASH_SOURCE[0]}" != "$0" ] && [ "${OVERLAY_FUNCTIONS_ONLY:-0}" != 1 ]; then
  limo_source_overlay "${1:-}"
fi
