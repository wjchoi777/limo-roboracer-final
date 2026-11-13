#!/usr/bin/env bash
_OVERLAY_HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
_OVERLAY_REPO="$(cd "$_OVERLAY_HERE/../../.." && pwd)"

limo_driver_ws() {
  local docs ws found="" cand
  local -a roots=()
  for cand in "${1:-}" "${LIMO_DOCUMENTS:-}" "$(dirname "$_OVERLAY_REPO")" "${HOME:-/root}/Documents"; do
    [ -n "$cand" ] || continue
    case " ${roots[*]:-} " in *" $cand "*) continue ;; esac
    roots+=("$cand")
  done
  if [ -n "${LIMO_DRIVER_WS:-}" ] && [ -f "$LIMO_DRIVER_WS/install/setup.bash" ]; then
    echo "$LIMO_DRIVER_WS"
    return 0
  fi
  for docs in "${roots[@]}"; do
    for ws in "$docs/limo_basic_ws" "$docs/limo_ws"; do
      if [ -f "$ws/install/setup.bash" ]; then
        echo "$ws"
        return 0
      fi
    done
  done
  echo "driver overlay: none of limo_basic_ws / limo_ws has install/setup.bash under: ${roots[*]}" >&2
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
  source "$ws/install/setup.bash"
  [ "$had_u" = 1 ] && set -u
  export LIMO_DRIVER_WS="$ws"
  echo "driver overlay: $ws"
}

if [ "${BASH_SOURCE[0]}" != "$0" ] && [ "${OVERLAY_FUNCTIONS_ONLY:-0}" != 1 ]; then
  limo_source_overlay "${1:-}"
fi
