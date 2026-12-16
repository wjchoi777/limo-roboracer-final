#!/usr/bin/env bash
set -uo pipefail

EXAM_REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
EXAM_STAGE=init
EXAM_MAP="${1:-track}"
EXAM_PATH_ONLY=0
[ "${2:-}" = path ] && EXAM_PATH_ONLY=1
EXAM_BRINGUP_PID=""
EXAM_RVIZ_PID=""
EXAM_CONTAINER=limo_race
EXAM_WAIT_S="${LIMO_EXAM_WAIT_S:-120}"
EXAM_LOGS="${LIMO_EXAM_LOGS:-$EXAM_REPO/logs/exam_$(date +%Y%m%d_%H%M%S)_$$}"

die() {
  printf 'rr 실패: [%s] %s\n' "$EXAM_STAGE" "$1" >&2
  exit 1
}

say() {
  printf '== rr [%s] %s\n' "$EXAM_STAGE" "$1"
}

sudo_warmup() {
  [ "$(id -u)" = 0 ] && return 0
  [ -f /.dockerenv ] && return 0
  command -v sudo >/dev/null 2>&1 || return 0
  sudo -n true 2>/dev/null && return 0
  say 'sudo 비밀번호를 지금 받는다 (docker 명령에 필요하다)'
  sudo -v || die '비밀번호 확인이 안 됐다 — 같은 명령을 다시 실행한다'
}

dk() {
  if [ "$(id -u)" = 0 ]; then
    timeout 120 docker "$@"
  else
    timeout 120 sudo docker "$@"
  fi
}

model_of() {
  if [ -n "${LIMO_MODEL:-}" ]; then
    printf '%s\n' "$LIMO_MODEL"
    return
  fi
  local f board=""
  for f in /proc/device-tree/model /sys/firmware/devicetree/base/model; do
    [ -r "$f" ] && board="$(tr -d '\0' < "$f")" && break
  done
  case "$board" in
    *Orin*) echo PRO ;;
    *Nano*) echo LIMO1 ;;
    *) echo "" ;;
  esac
}

board_string() {
  local f
  for f in /proc/device-tree/model /sys/firmware/devicetree/base/model; do
    [ -r "$f" ] && tr -d '\0' < "$f" && return
  done
  echo "읽을 수 없음"
}

image_of() {
  if [ -n "${LIMO_SC_IMAGE:-}" ]; then
    printf '%s\n' "$LIMO_SC_IMAGE"
    return
  fi
  case "$1" in
    LIMO1) echo wj7777/limo_race:limo1-humble ;;
    *) echo wj7777/limo_race:pro-humble ;;
  esac
}

fallback_images() {
  case "$1" in
    LIMO1) echo "yspark98/limo1_humble:latest" ;;
    *) echo "limo-race-pro:humble wj7777/limo_race:real-v3.6" ;;
  esac
}

kill_pattern() {
  local pattern="$1" pid pids
  pids="$(pgrep -f -- "$pattern" 2>/dev/null | grep -v "^$$\$" || true)"
  for pid in $pids; do
    [ "$pid" = "$$" ] && continue
    kill -INT "$pid" 2>/dev/null || true
  done
  printf '%s' "$pids"
}

cleanup() {
  local pid
  printf '\n== rr 정리\n'
  dk rm -f "$EXAM_CONTAINER" >/dev/null 2>&1 || true
  for pid in $EXAM_RVIZ_PID $EXAM_BRINGUP_PID; do
    kill -INT -"$pid" 2>/dev/null || kill -INT "$pid" 2>/dev/null || true
  done
  for pid in $EXAM_BRINGUP_PID; do
    local waited=0
    while kill -0 "$pid" 2>/dev/null && [ "$waited" -lt 20 ]; do
      sleep 0.5
      waited=$((waited + 1))
    done
    kill -0 "$pid" 2>/dev/null && { kill -KILL -"$pid" 2>/dev/null || kill -KILL "$pid" 2>/dev/null; } || true
  done
  printf '== rr 정리 완료. 로그: %s\n' "$EXAM_LOGS"
}

EXAM_STAGE=기종
EXAM_MODEL="$(model_of)"
[ -n "$EXAM_MODEL" ] || die "보드를 판별하지 못했다 ($(board_string)). 이 터미널에서 export LIMO_MODEL=PRO 또는 LIMO1 뒤 다시 rr"
EXAM_STAGE=맵이름
case "$EXAM_MAP" in
  exam|track) : ;;
  *) die "맵 이름은 exam 또는 track 이다 (받은 값: $EXAM_MAP)" ;;
esac
EXAM_STAGE=기종
mkdir -p "$EXAM_LOGS" || die "로그 폴더를 만들 수 없다: $EXAM_LOGS"
say "$EXAM_MODEL, 보드 \"$(board_string)\", 맵 $EXAM_MAP"
EXAM_STAGE=전송
EXAM_RMW=rmw_fastrtps_cpp
EXAM_LOCALHOST=1
EXAM_CYCLONE=
EXAM_FASTDDS=
case "${LIMO_RR_TRANSPORT:-}" in
  '') : ;;
  cyclone_lo)
    EXAM_RMW=rmw_cyclonedds_cpp
    EXAM_LOCALHOST=0
    EXAM_CYCLONE="file://$EXAM_REPO/real/config/dds/cyclonedds_lo.xml"
    EXAM_FASTDDS="$EXAM_REPO/real/config/dds/fastdds_lo.xml"
    ;;
  *) die "모르는 LIMO_RR_TRANSPORT: ${LIMO_RR_TRANSPORT}. 쓸 수 있는 값은 cyclone_lo 하나다 (RUNBOOK 3-A)" ;;
esac
EXAM_DDS_ENV=()
EXAM_DDS_UNSET=()
if [ -n "$EXAM_CYCLONE" ]; then
  EXAM_DDS_ENV+=("CYCLONEDDS_URI=$EXAM_CYCLONE")
else
  EXAM_DDS_UNSET+=(-u CYCLONEDDS_URI)
fi
if [ -n "$EXAM_FASTDDS" ]; then
  EXAM_DDS_ENV+=("FASTRTPS_DEFAULT_PROFILES_FILE=$EXAM_FASTDDS")
else
  EXAM_DDS_UNSET+=(-u FASTRTPS_DEFAULT_PROFILES_FILE)
fi
say "전송: ROS_LOCALHOST_ONLY=$EXAM_LOCALHOST, RMW=$EXAM_RMW — 셸 환경과 무관하게 고정, 와이파이 상태는 보지 않는다"

EXAM_STAGE=sudo
sudo_warmup
EXAM_STAGE=정리
dk rm -f "$EXAM_CONTAINER" >/dev/null 2>&1 || true
EXAM_LEFT=""
for pattern in 'real/launch/bringup.launch.py' 'real/launch/race.launch.py' \
               'real/launch/mapping.launch.py' 'race_node_real.py' 'launch_amcl.py' \
               'ack_bridge.py' 'limo_ackerman_base' 'limo_base' 'ydlidar_ros2_driver_node' \
               'ekf_node' 'robot_state_publisher' 'joint_state_publisher' \
               'nav2_map_server' 'map_server' 'nav2_amcl' 'lifecycle_manager' \
               'cartographer_node' 'rviz2'; do
  EXAM_LEFT="$EXAM_LEFT $(kill_pattern "$pattern")"
done
EXAM_LEFT="$(printf '%s' "$EXAM_LEFT" | tr ' ' '\n' | sed '/^$/d' | sort -u | tr '\n' ' ')"
if [ -n "$EXAM_LEFT" ]; then
  waited=0
  while [ "$waited" -lt 16 ]; do
    still=""
    for pid in $EXAM_LEFT; do
      kill -0 "$pid" 2>/dev/null && still="$still $pid"
    done
    [ -z "$still" ] && break
    sleep 0.5
    waited=$((waited + 1))
  done
  for pid in $EXAM_LEFT; do
    kill -0 "$pid" 2>/dev/null && kill -KILL "$pid" 2>/dev/null || true
  done
  say "남아 있던 프로세스 정리: $EXAM_LEFT"
fi
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* >/dev/null 2>&1 \
  || sudo rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* >/dev/null 2>&1 || true
say '컨테이너 · 드라이버 · /dev/shm 정리'

EXAM_STAGE=이미지
EXAM_IMAGE="$(image_of "$EXAM_MODEL")"
if ! dk image inspect "$EXAM_IMAGE" >/dev/null 2>&1; then
  for alt in $(fallback_images "$EXAM_MODEL"); do
    if dk image inspect "$alt" >/dev/null 2>&1; then
      say "$EXAM_IMAGE 가 없어 $alt 로 간다"
      EXAM_IMAGE="$alt"
      break
    fi
  done
fi
dk image inspect "$EXAM_IMAGE" >/dev/null 2>&1 \
  || die "로컬에 이미지가 없다: $EXAM_IMAGE. 와이파이를 켜고 sp 를 한 번 실행한다"
say "이미지 $EXAM_IMAGE"

trap cleanup EXIT INT TERM

EXAM_RVIZ_IN_CONTAINER=0
if [ "$EXAM_MODEL" = PRO ]; then
  EXAM_STAGE=bringup
  EXAM_BRINGUP_LOG="$EXAM_LOGS/bringup.log"
  OVERLAY_FUNCTIONS_ONLY=1 source "$EXAM_REPO/real/race/tools/overlay.sh"
  EXAM_DRIVER_WS="$(LIMO_MODEL=PRO limo_driver_ws 2>/dev/null)" \
    || die "드라이버 워크스페이스를 못 찾았다 (wego_ws/install/setup.bash). LIMO_DRIVER_WS=<경로> 를 주고 다시 rr"
  setsid env -u ROS_DISTRO -u AMENT_PREFIX_PATH "${EXAM_DDS_UNSET[@]+"${EXAM_DDS_UNSET[@]}"}" \
    LIMO_MODEL=PRO LIMO_DRIVER_WS="$EXAM_DRIVER_WS" \
    ROS_LOCALHOST_ONLY="$EXAM_LOCALHOST" RMW_IMPLEMENTATION="$EXAM_RMW" \
    "${EXAM_DDS_ENV[@]+"${EXAM_DDS_ENV[@]}"}" \
    bash -c 'source "$LIMO_DRIVER_WS/install/setup.bash" && exec ros2 launch "$1" ' \
      _ "$EXAM_REPO/real/launch/bringup.launch.py" > "$EXAM_BRINGUP_LOG" 2>&1 &
  EXAM_BRINGUP_PID=$!
  sleep 3
  kill -0 "$EXAM_BRINGUP_PID" 2>/dev/null \
    || die "호스트 bringup 이 바로 죽었다 — $EXAM_BRINGUP_LOG 의 마지막 줄을 본다"
  say "호스트 bringup PID $EXAM_BRINGUP_PID, 로그 $EXAM_BRINGUP_LOG"
  if [ "$EXAM_MAP" = exam ] && { [ "$EXAM_PATH_ONLY" = 1 ] || [ ! -f "$EXAM_REPO/real/race/maps/exam/global_path.npz" ]; }; then
    EXAM_STAGE=RViz
    if command -v rviz2 >/dev/null 2>&1 && [ -n "${DISPLAY:-}" ]; then
      setsid env "${EXAM_DDS_UNSET[@]+"${EXAM_DDS_UNSET[@]}"}" LIMO_DRIVER_WS="$EXAM_DRIVER_WS" \
        ROS_LOCALHOST_ONLY="$EXAM_LOCALHOST" RMW_IMPLEMENTATION="$EXAM_RMW" \
        "${EXAM_DDS_ENV[@]+"${EXAM_DDS_ENV[@]}"}" \
        bash -c 'source "$LIMO_DRIVER_WS/install/setup.bash" && exec rviz2 -d "$1"' \
          _ "$EXAM_REPO/real/launch/real.rviz" > "$EXAM_LOGS/rviz.log" 2>&1 &
      EXAM_RVIZ_PID=$!
      say "RViz PID $EXAM_RVIZ_PID — 2D Pose Estimate 로 출발점을 찍는다"
    else
      say 'rviz2 나 DISPLAY 가 없다 — 경로 계산이 출발점을 기다리면 다른 창에서 rv 를 띄운다'
    fi
  fi
else
  EXAM_RVIZ_IN_CONTAINER=1
fi

EXAM_STAGE=컨테이너
EXAM_TTY=()
[ -t 0 ] && [ -t 1 ] && EXAM_TTY=(-it)
EXAM_ARGS=(--model "$EXAM_MODEL" --map "$EXAM_MAP" --wait "$EXAM_WAIT_S" --logs "$EXAM_LOGS")
[ "$EXAM_MODEL" = LIMO1 ] && EXAM_ARGS+=(--bringup)
[ "$EXAM_RVIZ_IN_CONTAINER" = 1 ] && EXAM_ARGS+=(--rviz)
[ "$EXAM_PATH_ONLY" = 1 ] && EXAM_ARGS+=(--path-only)
EXAM_RUN=(run --rm --pull=never "${EXAM_TTY[@]}" --name "$EXAM_CONTAINER"
          --network host --ipc host --privileged
          -v "$HOME:$HOME" -v /tmp/.X11-unix:/tmp/.X11-unix -w "$EXAM_REPO"
          -e "HOME=$HOME" -e "ROS_LOG_DIR=$HOME/.ros/log" -e "DISPLAY=${DISPLAY:-:0}"
          -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"
          -e "ROS_LOCALHOST_ONLY=$EXAM_LOCALHOST"
          -e "RMW_IMPLEMENTATION=$EXAM_RMW"
          -e "LIMO_MODEL=$EXAM_MODEL")
for EXAM_PAIR in "${EXAM_DDS_ENV[@]+"${EXAM_DDS_ENV[@]}"}"; do
  EXAM_RUN+=(-e "$EXAM_PAIR")
done
if [ "$EXAM_MODEL" = PRO ]; then
  EXAM_RUN+=(--user "$(id -u):$(id -g)")
fi
EXAM_RUN+=(--entrypoint /bin/bash "$EXAM_IMAGE" --norc
           "$EXAM_REPO/real/race/tools/exam_drive.sh" "${EXAM_ARGS[@]}")
say '주행 컨테이너 시작 — 출발 준비 완료 뒤 이 창에 go 를 치고 Enter'
if [ "$(id -u)" = 0 ]; then
  docker "${EXAM_RUN[@]}"
else
  sudo docker "${EXAM_RUN[@]}"
fi
EXAM_RC=$?
EXAM_STAGE=주행
[ "$EXAM_RC" = 0 ] || [ "$EXAM_RC" = 130 ] \
  || die "주행 컨테이너가 $EXAM_RC 로 끝났다 — 위 마지막 줄과 $EXAM_LOGS 를 본다"
exit 0
