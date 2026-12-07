#!/usr/bin/env bash
# usage: bash real/race/cpp/build.sh      (inside the robot container)
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CXX="${CXX:-g++}"
BUILD_DIR="$(mktemp -d "$HERE/.scan_align.XXXXXXXX")"
trap 'rm -rf -- "$BUILD_DIR"' EXIT
trap 'exit 143' TERM
"$CXX" -O2 -shared -fPIC -std=c++14 -o "$BUILD_DIR/libscan_align.so" "$HERE/scan_align.cpp"
mv -fT -- "$BUILD_DIR/libscan_align.so" "$HERE/libscan_align.so"
echo "built $HERE/libscan_align.so"
