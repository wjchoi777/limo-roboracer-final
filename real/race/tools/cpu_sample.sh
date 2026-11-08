#!/usr/bin/env bash
set -uo pipefail
C="${CONTAINER:-limo_gazebo_humble}"
OUT="${1:-/dev/stdout}"
INTERVAL="${INTERVAL:-2}"
DURATION="${DURATION:-600}"
PAT='gzserver|nav2_amcl/amcl|race_node_real|cartographer_node'
read_stat() {
  docker exec "$C" bash -c '
    for p in $(ps -eo pid,args --no-headers | grep -E "'"$PAT"'" | grep -v grep | awk "{print \$1}"); do
      if [ -r /proc/$p/stat ]; then
        n=$(tr -d "\0" < /proc/$p/cmdline | head -c 60)
        t=$(awk "{print \$14+\$15}" /proc/$p/stat)
        echo "$p|$t|$n"
      fi
    done' 2>/dev/null
}
HZ=$(docker exec "$C" getconf CLK_TCK 2>/dev/null || echo 100)
NCPU=$(docker exec "$C" nproc 2>/dev/null || echo 1)
echo "t,proc,pid,cpu_pct" > "$OUT"
declare -A prev
T0=$(date +%s)
while [ $(( $(date +%s) - T0 )) -lt "$DURATION" ]; do
  now=$(read_stat)
  [ -z "$now" ] && { sleep "$INTERVAL"; continue; }
  while IFS='|' read -r pid ticks name; do
    [ -z "${pid:-}" ] && continue
    key="$pid"
    if [ -n "${prev[$key]:-}" ]; then
      d=$(( ticks - ${prev[$key]} ))
      pct=$(awk -v d="$d" -v hz="$HZ" -v iv="$INTERVAL" 'BEGIN{printf "%.1f", 100.0*d/hz/iv}')
      short=$(echo "$name" | grep -oE "gzserver|amcl|race_node_real|cartographer_node" | head -1)
      echo "$(( $(date +%s) - T0 )),${short:-other},$pid,$pct" >> "$OUT"
    fi
    prev[$key]=$ticks
  done <<< "$now"
  sleep "$INTERVAL"
done
echo "# cores=$NCPU clk_tck=$HZ" >> "$OUT"
