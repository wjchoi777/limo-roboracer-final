#!/usr/bin/env bash
# usage: bash real/race/cpp/build.sh      (inside the robot container)
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CXX="${CXX:-g++}"
"$CXX" -O2 -shared -fPIC -std=c++14 -o "$HERE/libscan_align.so" "$HERE/scan_align.cpp"
echo "built $HERE/libscan_align.so"
