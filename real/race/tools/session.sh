#!/usr/bin/env bash
set -uo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RACE="$(cd "$HERE/.." && pwd)"
REPO="$(cd "$RACE/../.." && pwd)"
SESSION_DIR="${SESSION_DIR:-$REPO/logs/tmp/sessions}"
mkdir -p "$SESSION_DIR"

usage() {
  cat <<USAGE
session.sh - run mapping / AMCL / race_node on the robot so that an ssh drop does not stop them

usage: session.sh start <name> -- <command...>   start <command> detached under <name>
       session.sh amcl|mapping|race [args...]     presets (see below), args go to the python tool
       session.sh status [name]                   alive? pid, backend, last log lines
       session.sh logs <name>                     follow the log (Ctrl+C leaves the node running)
       session.sh attach <name>                   tmux attach when tmux runs it, otherwise logs
       session.sh stop <name>                     SIGINT, then SIGTERM, then SIGKILL by pid
       session.sh send <name> <text>              tmux only: type a line into the session
       session.sh list

Backend: tmux when it is installed (attach to type go / e / q), otherwise setsid with stdin
from /dev/null, output to $SESSION_DIR/<name>.log. In both cases go / estop / release / status
are sent with real/race/tools/racectl.py, which needs no terminal.

Presets (every extra argument is appended; --model/--config/--map-name come from the caller):
  amcl     python3 -u real/race/localization/launch_amcl.py --hold --timeout 7200 ...
  mapping  python3 -u real/race/mapping_real.py --timeout 1800 ...
  race     python3 -u real/race/race_node_real.py ...
Environment: SESSION_DIR (default logs/tmp/sessions), SESSION_SOURCE (a file to source first,
default /opt/ros/humble/setup.bash plus real/race/tools/overlay.sh when it finds a driver workspace).
USAGE
}

backend() {
  if [ "${SESSION_BACKEND:-auto}" = setsid ]; then echo setsid; return; fi
  if [ "${SESSION_BACKEND:-auto}" = tmux ] || command -v tmux >/dev/null 2>&1; then echo tmux; else echo setsid; fi
}

pid_of() { cat "$SESSION_DIR/$1.pid" 2>/dev/null; }
alive() { local p; p="$(pid_of "$1")"; [ -n "$p" ] && kill -0 "$p" 2>/dev/null; }

prelude() {
  local src="${SESSION_SOURCE:-}"
  if [ -n "$src" ]; then printf 'source %q; ' "$src"; return; fi
  printf 'source /opt/ros/humble/setup.bash; '
  printf 'OVERLAY_FUNCTIONS_ONLY=1 source %q; limo_source_overlay >/dev/null 2>&1 || true; ' "$HERE/overlay.sh"
}

start() {
  local name="$1"; shift
  [[ "$name" =~ ^[[:alnum:]_-]+$ ]] || { echo "name must be letters, digits, _ or -" >&2; return 2; }
  [ "${1:-}" = "--" ] && shift
  [ $# -gt 0 ] || { echo "start needs a command after --" >&2; return 2; }
  if alive "$name"; then
    echo "session $name is already running (pid $(pid_of "$name")); stop it first" >&2
    return 1
  fi
  local log="$SESSION_DIR/$name.log" pidf="$SESSION_DIR/$name.pid" cmd be inner
  printf -v cmd '%q ' "$@"
  be="$(backend)"
  inner="cd $(printf '%q' "$REPO") && $(prelude)echo \$\$ > $(printf '%q' "$pidf") && exec $cmd"
  echo "== $(date -Is) start $name [$be]: $*" >> "$log"
  echo "$be" > "$SESSION_DIR/$name.backend"
  rm -f "$pidf"
  if [ "$be" = tmux ]; then
    tmux kill-session -t "$name" 2>/dev/null || true
    tmux new-session -d -s "$name" -x 200 -y 50 "bash -c $(printf '%q' "$inner")" || return 1
    tmux pipe-pane -o -t "$name" "cat >> $(printf '%q' "$log")"
  else
    setsid -f bash -c "$inner" < /dev/null >> "$log" 2>&1
  fi
  local i
  for i in $(seq 1 50); do
    [ -s "$pidf" ] && break
    sleep 0.1
  done
  if ! alive "$name"; then
    echo "session $name did not start; log tail:" >&2
    tail -n 20 "$log" >&2
    return 1
  fi
  echo "started $name [$be] pid $(pid_of "$name"), log $log"
  if [ "$be" = tmux ]; then
    echo "  attach: tmux attach -t $name   (detach with Ctrl+b d; typing go/e/q works there)"
  else
    echo "  follow: bash $HERE/session.sh logs $name"
  fi
  echo "  control: python3 $HERE/racectl.py go|estop|release|status"
}

status_one() {
  local name="$1" p be
  p="$(pid_of "$name")"; be="$(cat "$SESSION_DIR/$name.backend" 2>/dev/null || echo '?')"
  if alive "$name"; then
    echo "$name: RUNNING pid $p [$be] log $SESSION_DIR/$name.log"
  else
    echo "$name: not running [$be] (last pid ${p:-none}) log $SESSION_DIR/$name.log"
  fi
  [ -f "$SESSION_DIR/$name.log" ] && tail -n "${TAIL:-5}" "$SESSION_DIR/$name.log" | sed 's/^/    /'
}

stop_one() {
  local name="$1" p sig i
  p="$(pid_of "$name")"
  if ! alive "$name"; then
    echo "$name: not running"
    [ "$(cat "$SESSION_DIR/$name.backend" 2>/dev/null)" = tmux ] && tmux kill-session -t "$name" 2>/dev/null
    return 0
  fi
  for sig in INT TERM KILL; do
    echo "$name: kill -$sig $p"
    kill -"$sig" "$p" 2>/dev/null
    for i in $(seq 1 "${STOP_WAIT:-100}"); do
      alive "$name" || break
      sleep 0.1
    done
    alive "$name" || break
  done
  if alive "$name"; then echo "$name: pid $p still alive" >&2; return 1; fi
  [ "$(cat "$SESSION_DIR/$name.backend" 2>/dev/null)" = tmux ] && tmux kill-session -t "$name" 2>/dev/null
  echo "$name: stopped"
}

cmd="${1:-}"; [ $# -gt 0 ] && shift
case "$cmd" in
  start) start "$@" ;;
  amcl) start amcl -- python3 -u "$RACE/localization/launch_amcl.py" --hold --timeout 7200 "$@" ;;
  mapping) start mapping -- python3 -u "$RACE/mapping_real.py" --timeout 1800 "$@" ;;
  race) start race -- python3 -u "$RACE/race_node_real.py" "$@" ;;
  status)
    if [ $# -gt 0 ]; then status_one "$1"; else
      ls "$SESSION_DIR"/*.pid >/dev/null 2>&1 || { echo "no sessions in $SESSION_DIR"; exit 0; }
      for f in "$SESSION_DIR"/*.pid; do status_one "$(basename "$f" .pid)"; done
    fi ;;
  list) for f in "$SESSION_DIR"/*.pid; do [ -e "$f" ] && basename "$f" .pid; done ;;
  logs) [ -n "${1:-}" ] || { usage >&2; exit 2; }; exec tail -n "${TAIL:-40}" -F "$SESSION_DIR/$1.log" ;;
  attach)
    [ -n "${1:-}" ] || { usage >&2; exit 2; }
    if [ "$(cat "$SESSION_DIR/$1.backend" 2>/dev/null)" = tmux ] && command -v tmux >/dev/null 2>&1; then
      exec tmux attach -t "$1"
    fi
    echo "no tmux for $1: following the log; send commands with racectl.py" >&2
    exec tail -n "${TAIL:-40}" -F "$SESSION_DIR/$1.log" ;;
  send)
    [ $# -ge 2 ] || { usage >&2; exit 2; }
    [ "$(cat "$SESSION_DIR/$1.backend" 2>/dev/null)" = tmux ] || { echo "send works only with the tmux backend; use racectl.py" >&2; exit 1; }
    name="$1"; shift; tmux send-keys -t "$name" "$*" Enter ;;
  stop) [ -n "${1:-}" ] || { usage >&2; exit 2; }; stop_one "$1" ;;
  -h|--help|help|'') usage; [ -n "$cmd" ] || exit 2 ;;
  *) echo "unknown command: $cmd" >&2; usage >&2; exit 2 ;;
esac
