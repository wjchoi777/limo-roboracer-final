LIMO_SC_REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
case "$LIMO_SC_REPO" in
  "$HOME"/*) LIMO_SC_HOME="$HOME" ;;
  *) LIMO_SC_HOME="$(cd "$LIMO_SC_REPO/../.." && pwd)" ;;
esac
LIMO_SC_IMAGE="${LIMO_SC_IMAGE:-wj7777/limo_race:real-v3.6}"
LIMO_SC_TA_IMAGE="${LIMO_SC_TA_IMAGE:-yspark98/limo1_humble:latest}"
LIMO_SC_DDS="$LIMO_SC_REPO/real/config/dds"

limo_sc_model() {
  if [ -n "${LIMO_MODEL:-}" ]; then
    echo "$LIMO_MODEL"
    return
  fi
  local board=""
  for f in /proc/device-tree/model /sys/firmware/devicetree/base/model; do
    [ -r "$f" ] && board="$(tr -d '\0' < "$f")" && break
  done
  case "$board" in
    *Orin*) echo PRO ;;
    *Nano*) echo LIMO1 ;;
    *) echo PRO ;;
  esac
}

limo_sc_driver_ws() {
  local ws
  for ws in "$LIMO_SC_HOME/wego_ws" "$LIMO_SC_HOME/Documents/limo_basic_ws" \
            "$LIMO_SC_HOME/limo_basic_ws"; do
    if [ -f "$ws/install/setup.bash" ]; then
      echo "$ws"
      return 0
    fi
  done
  return 1
}

limo_sc_source_ros() {
  if [ -f /opt/ros/humble/setup.bash ]; then
    source /opt/ros/humble/setup.bash
  fi
  local ws
  ws="$(limo_sc_driver_ws)" && source "$ws/install/setup.bash"
}

limo_sc_in_container() {
  [ -f /.dockerenv ]
}

limo_sc_docker() {
  if [ "$(id -u)" = "0" ]; then
    docker "$@"
  else
    sudo docker "$@"
  fi
}

bu() {
  if [ "$(limo_sc_model)" = "LIMO1" ]; then
    limo_sc_docker run -it --rm --network host --privileged \
      -v "$LIMO_SC_HOME:$LIMO_SC_HOME" -w "$LIMO_SC_REPO" "$LIMO_SC_TA_IMAGE" \
      bash -lc "source $LIMO_SC_HOME/Documents/limo_basic_ws/install/setup.bash && ros2 launch real/launch/bringup.launch.py"
    return
  fi
  ( limo_sc_source_ros
    ros2 launch "$LIMO_SC_REPO/real/launch/bringup.launch.py" )
}

ct() {
  limo_sc_docker rm -f limo_race >/dev/null 2>&1
  limo_sc_docker run -it --rm --name limo_race --network host --privileged \
    -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e ROS_LOCALHOST_ONLY=0 \
    -e "CYCLONEDDS_URI=file://$LIMO_SC_DDS/cyclonedds_lo.xml" \
    -e "FASTRTPS_DEFAULT_PROFILES_FILE=$LIMO_SC_DDS/fastdds_lo.xml" \
    -e "LIMO_MODEL=$(limo_sc_model)" \
    -v "$LIMO_SC_HOME:$LIMO_SC_HOME" -w "$LIMO_SC_REPO" "$LIMO_SC_IMAGE" \
    bash --rcfile "$LIMO_SC_REPO/sc.sh" -i
}

dc() {
  ( cd "$LIMO_SC_REPO" && python3 real/diag/dds_check.py --seconds "${1:-10}" )
}

mp() {
  ( cd "$LIMO_SC_REPO" && ros2 launch real/launch/mapping.launch.py "$@" )
}

pt() {
  ( cd "$LIMO_SC_REPO" && ros2 launch real/launch/mapping.launch.py path_only:=true "$@" )
}

rc() {
  ( cd "$LIMO_SC_REPO" && ros2 launch real/launch/race.launch.py "$@" )
}

ep() {
  ( cd "$LIMO_SC_REPO" && python3 real/race/precompute_real.py --map-name exam --rviz-start "$@" )
}

er() {
  ( cd "$LIMO_SC_REPO" && ros2 launch real/launch/race.launch.py map_name:=exam "$@" )
}

rv() {
  (
    limo_sc_source_ros || return
    if ! command -v rviz2 >/dev/null 2>&1; then
      echo 'rviz2 가 없다. 로봇 호스트 터미널에서 실행한다' >&2
      return 1
    fi
    rviz2 -d "$LIMO_SC_REPO/real/launch/real.rviz" "$@" )
}

mc() {
  if [ $# -lt 1 ]; then
    echo '쓰는 법: mc <받은맵폴더>   (또는 mc <맵.yaml>)' >&2
    return 2
  fi
  ( cd "$LIMO_SC_REPO" && python3 real/race/tools/exam_map.py "$@" )
}

wf() {
  limo_sc_wifi off
}

wn() {
  limo_sc_wifi on
}

limo_sc_wifi() {
  if limo_sc_in_container || ! command -v nmcli >/dev/null 2>&1; then
    echo '와이파이는 로봇 호스트 터미널에서 끈다: nmcli radio wifi '"$1" >&2
    return 1
  fi
  nmcli radio wifi "$1" || sudo nmcli radio wifi "$1" || return 1
  nmcli radio wifi
}

sc() {
  cat <<'HELP'
bu  호스트 bringup (리모컨 끈 상태)
ct  limo_race 컨테이너 (로봇 내부 통신, 안에서 자동 source)
dc  통신 확인 10초 (/scan /tf /odometry/filtered)
mc  받은 맵 폴더를 maps/exam/map.yaml + map.pgm 으로 복사
mp  매핑        pt  경로만 다시 계산        rc  주행 (track)
ep  시험 맵 경로 (--rviz-start)            er  시험 맵 주행 (map_name:=exam)
rv  RViz (2D Pose Estimate 로 출발점 지정)
wf  와이파이 끄기        wn  와이파이 켜기
주행 창: go 로 출발, stop 비상정지, clear 해제, pose 위치 재설정
HELP
}

if limo_sc_in_container; then
  limo_sc_source_ros
  [ -n "${PS1:-}" ] && PS1='limo_race:\w\$ '
fi
