#!/usr/bin/env bash
set -eo pipefail

repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
image="${LIMO_PRO_IMAGE:-limo-race-pro:humble}"
release=wj7777/limo_race:real-v3.6
driver="$HOME/wego_ws/install/setup.bash"

if [[ ! -r "$driver" ]]; then
  printf 'PRO 드라이버 설정을 읽을 수 없습니다: %s\n' "$driver" >&2
  exit 1
fi

if (( $# == 0 )); then
  if [[ ! -t 0 || ! -t 1 ]]; then
    printf '%s\n' '로봇의 tmux 터미널에서 bash docker/pro.sh를 실행하세요.' >&2
    exit 2
  fi
  set -- bash --norc -i
fi

source "$driver"
if [[ -z "${RMW_IMPLEMENTATION:-}" ]]; then
  RMW_IMPLEMENTATION="$(timeout 5s python3 -c 'from rclpy.utilities import get_rmw_implementation_identifier; print(get_rmw_implementation_identifier())')"
fi

tty=()
if [[ -t 0 && -t 1 ]]; then
  tty=(-it)
fi

if ! timeout 15s sudo docker image inspect "$image" >/dev/null 2>&1; then
  if [[ -z "${LIMO_PRO_IMAGE:-}" ]] && timeout 15s sudo docker image inspect "$release" >/dev/null 2>&1; then
    image="$release"
  else
    printf '%s\n' "로컬에 이미지가 없습니다: $image" \
      '시험용 경량 이미지는 RUNBOOK.md의 최초 준비 명령으로 빌드하세요.' >&2
    exit 1
  fi
fi

exec sudo docker run --rm --pull=never "${tty[@]}" --network host --ipc host --privileged \
  --user "$(id -u):$(id -g)" -v "$HOME:$HOME" -w "$repo" \
  -e "HOME=$HOME" -e "ROS_LOG_DIR=$HOME/.ros/log" \
  -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}" -e "ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-0}" \
  -e "RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION" --entrypoint /bin/bash "$image" \
  --norc -c 'source /opt/ros/humble/setup.bash &&
    source "$HOME/wego_ws/install/setup.bash" && exec "$@"' _ "$@"
