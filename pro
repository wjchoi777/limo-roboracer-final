#!/usr/bin/env bash
set -eo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")"

case "$#:${1:-}" in
  1:setup)
    exec timeout 900s sudo docker build -t "${LIMO_PRO_IMAGE:-limo-race-pro:humble}" \
      -f docker/Dockerfile.pro docker
    ;;
  1:up|1:rviz)
    source "$HOME/wego_ws/install/setup.bash"
    if [[ "$1" == up ]]; then
      exec ros2 launch real/launch/bringup.launch.py
    fi
    exec rviz2 -d real/launch/real.rviz
    ;;
  1:race)
    exec bash docker/pro.sh ros2 launch real/launch/race.launch.py map_name:=exam
    ;;
  4:race)
    shift
    exec bash docker/pro.sh bash --norc -c '
      timeout 300s python3 real/race/precompute_real.py --map-name exam --official-start "$@" &&
      exec ros2 launch real/launch/race.launch.py map_name:=exam
    ' _ "$@"
    ;;
  *)
    printf '%s\n' '사용법: ./pro setup | up | race [X Y YAW] | rviz' >&2
    exit 2
    ;;
esac
