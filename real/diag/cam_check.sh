#!/usr/bin/env bash
# What does the class bringup run, and what would switching the camera off save?
# Reads only: ros2 node/topic lists and /proc. Changes nothing.
# usage: cam_check.sh [seconds]
set -uo pipefail
SECS="${1:-20}"
PAT='camera|astra|realsense|depth|rgbd|usb_cam|image|dabai|color|infra'
echo "== nodes"
timeout 20 ros2 node list 2>/dev/null | sort | sed 's/^/  /'
echo "== camera-looking nodes"
timeout 20 ros2 node list 2>/dev/null | grep -Ei "$PAT" | sed 's/^/  /' || echo "  none"
echo "== camera-looking topics (and their rate if any)"
for t in $(timeout 20 ros2 topic list 2>/dev/null | grep -Ei "$PAT" | head -8); do
  hz="$(timeout 6 ros2 topic hz "$t" 2>/dev/null | grep -m1 'average rate' || echo 'no messages in 6 s')"
  printf '  %-46s %s\n' "$t" "$hz"
done
echo "== per-process CPU for $SECS s (see real/diag/jetson_load.sh for the full table)"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
bash "$HERE/jetson_load.sh" "${TMPDIR:-/tmp}/cam_check_load.csv" "$SECS" 2 | tail -15
cat <<'TXT'

If the camera nodes take CPU you need and the bringup is yours to restart:
  1. cp <their bringup launch file> ~/limo_bringup_nocam.launch.py
  2. edit the COPY by hand: comment out the camera Node / IncludeLaunchDescription
     entries and remove their names from the LaunchDescription([...]) list.
     Never edit the installed package.
  3. python3 -m py_compile ~/limo_bringup_nocam.launch.py
  4. stop their bringup the way its owner starts it, then: ros2 launch ~/limo_bringup_nocam.launch.py
  5. check /scan /odom /tf /limo_status are still there, then re-measure with jetson_load.sh
If the bringup is not yours to restart, ask its owner; as a last resort stop the
camera node by its PID (kill -TERM <pid>), never by pattern.
TXT
