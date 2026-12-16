LIMO_SC_REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
case "$LIMO_SC_REPO" in
  "$HOME"/*) LIMO_SC_HOME="$HOME" ;;
  *) LIMO_SC_HOME="$(cd "$LIMO_SC_REPO/../.." && pwd)" ;;
esac
LIMO_SC_IMAGE_PRO="${LIMO_SC_IMAGE_PRO:-wj7777/limo_race:pro-humble}"
LIMO_SC_IMAGE_LIMO1="${LIMO_SC_IMAGE_LIMO1:-wj7777/limo_race:limo1-humble}"
LIMO_SC_FALLBACK_IMAGE="${LIMO_SC_FALLBACK_IMAGE:-wj7777/limo_race:real-v3.6}"
LIMO_SC_TA_IMAGE="${LIMO_SC_TA_IMAGE:-yspark98/limo1_humble:latest}"
LIMO_SC_DDS="$LIMO_SC_REPO/real/config/dds"
LIMO_SC_MARK='# limo-roboracer-final sc.sh'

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

limo_sc_image() {
  if [ -n "${LIMO_SC_IMAGE:-}" ]; then
    echo "$LIMO_SC_IMAGE"
    return
  fi
  if [ "$(limo_sc_model)" = LIMO1 ]; then
    echo "$LIMO_SC_IMAGE_LIMO1"
  else
    echo "$LIMO_SC_IMAGE_PRO"
  fi
}

limo_sc_dockerfile() {
  if [ "$(limo_sc_model)" = LIMO1 ]; then
    echo "$LIMO_SC_REPO/docker/Dockerfile.limo1"
  else
    echo "$LIMO_SC_REPO/docker/Dockerfile.pro"
  fi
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

limo_sc_sudo_warmup() {
  [ "$(id -u)" = "0" ] && return 0
  limo_sc_in_container && return 0
  command -v sudo >/dev/null 2>&1 || return 0
  sudo -n true 2>/dev/null && return 0
  echo '== sudo 비밀번호를 지금 받는다 (docker 명령에 필요하다)'
  sudo -v || {
    echo '실패: [sudo] 비밀번호 확인이 안 됐다 — 같은 명령을 다시 실행한다' >&2
    return 1
  }
  return 0
}

limo_sc_docker_t() {
  local seconds="$1"
  shift
  if [ "$(id -u)" = "0" ]; then
    timeout "$seconds" docker "$@"
  else
    timeout "$seconds" sudo docker "$@"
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
    -v "$LIMO_SC_HOME:$LIMO_SC_HOME" -w "$LIMO_SC_REPO" "$LIMO_SC_FALLBACK_IMAGE" \
    bash --rcfile "$LIMO_SC_REPO/sc.sh" -i
}

dc() {
  ( cd "$LIMO_SC_REPO"
    local map
    for map in exam track; do
      if [ -f "real/race/maps/$map/map.yaml" ]; then
        python3 real/diag/dds_check.py --seconds "${1:-10}" \
          --map-server "real/race/maps/$map/map.yaml"
        return
      fi
    done
    python3 real/diag/dds_check.py --seconds "${1:-10}" )
}

sp() {
  ( set -o pipefail
    cd "$LIMO_SC_REPO" || return 1
    local model image file map rc=0
    model="$(limo_sc_model)"
    image="$(limo_sc_image)"
    file="$(limo_sc_dockerfile)"
    echo "== sp [기종] $model, 이미지 $image"
    limo_sc_sudo_warmup || return 1
    echo '== sp [git] git pull --ff-only'
    timeout 300 git pull --ff-only || echo '   sp 경고: git pull 이 안 됐다 — 지금 체크아웃 그대로 간다'
    echo '== sp [이미지] docker pull'
    if ! limo_sc_docker_t 2700 pull "$image"; then
      if limo_sc_docker_t 60 image inspect "$image" >/dev/null 2>&1; then
        echo "   sp: pull 실패 — 로컬에 있는 $image 를 그대로 쓴다"
      else
        echo "   sp: pull 실패 — $file 로 빌드한다"
        limo_sc_docker_t 3600 build -t "$image" -f "$file" "$LIMO_SC_REPO/docker" || {
          echo "sp 실패: [이미지] pull 과 빌드가 모두 실패했다 ($image)" >&2
          return 1
        }
      fi
    fi
    if [ $# -ge 1 ]; then
      map="$1"
    else
      echo '== sp [맵] USB(/media) 와 ~/Downloads 에서 YAML + PGM 짝을 찾는다'
      map="$(timeout 120 python3 real/race/tools/find_exam_map.py)" || {
        echo 'sp 실패: [맵] 쓸 맵을 하나로 정하지 못했다 — 위 후보 중 하나를 sp <경로> 로 준다' >&2
        return 1
      }
      echo "   찾았다: $map"
    fi
    echo "== sp [맵] $map -> real/race/maps/exam"
    mc "$map" || { echo 'sp 실패: [맵] 맵 설치가 안 됐다 — 위 줄의 이유를 본다' >&2; return 1; }
    limo_sc_docker_t 60 image inspect "$image" >/dev/null 2>&1 || rc=1
    [ "$rc" = 0 ] || { echo "sp 실패: [이미지] 로컬에 $image 가 없다" >&2; return 1; }
    echo '== sp 완료. 다음: rr'
    return 0 )
}

rr() {
  ( cd "$LIMO_SC_REPO" || return 1
    bash real/race/tools/exam_host.sh "${1:-exam}" "${2:-}" )
}

xp() {
  rr exam path
}

xm() {
  ( cd "$LIMO_SC_REPO" || return 1
    local map
    if [ $# -ge 1 ]; then
      map="$1"
    else
      echo '== xm [맵] USB(/media) 와 ~/Downloads 에서 YAML + PGM 짝을 찾는다 (네트워크 안 씀)'
      map="$(timeout 60 python3 real/race/tools/find_exam_map.py)" || {
        echo 'xm 실패: [맵] 쓸 맵을 하나로 정하지 못했다 — 위 후보 중 하나를 xm <경로> 로 준다' >&2
        return 1
      }
    fi
    echo "== xm [맵] $map -> real/race/maps/exam"
    timeout 60 python3 real/race/tools/exam_map.py "$map" || {
      echo 'xm 실패: [맵] 맵 설치가 안 됐다 — 위 줄의 이유를 본다' >&2
      return 1
    }
    echo '== xm 완료' )
}

xr() {
  xm "$@" || return 1
  rr exam
}

bye() {
  limo_sc_sudo_warmup || return 1
  ( cd "$HOME" || return 1
    local rc=0
    echo '== bye [컨테이너] limo_race 제거'
    limo_sc_docker_t 120 rm -f limo_race >/dev/null 2>&1 || true
    echo '== bye [.bashrc] 추가했던 한 줄 제거'
    if [ -f "$HOME/.bashrc" ] && grep -Fq "$LIMO_SC_MARK" "$HOME/.bashrc"; then
      timeout 60 python3 - "$HOME/.bashrc" "$LIMO_SC_MARK" <<'PYEOF'
import sys
path, mark = sys.argv[1], sys.argv[2]
with open(path) as fh:
    lines = fh.readlines()
out, skip = [], 0
for line in lines:
    if skip:
        skip = 0
        if line.strip().startswith('source ') and 'sc.sh' in line:
            continue
    if line.strip() == mark:
        skip = 1
        while out and out[-1].strip() == '':
            out.pop()
        continue
    out.append(line)
with open(path, 'w') as fh:
    fh.writelines(out)
PYEOF
      rc=$?
      [ "$rc" = 0 ] || { echo 'bye 실패: [.bashrc] 한 줄을 지우지 못했다' >&2; return 1; }
    else
      echo '   그 줄이 없다'
    fi
    if [ ! -f "$LIMO_SC_REPO/real/race/race_node_real.py" ]; then
      echo "bye 실패: [저장소] $LIMO_SC_REPO 가 이 저장소가 아니다 — 지우지 않았다" >&2
      return 1
    fi
    echo "== bye [저장소] $LIMO_SC_REPO 삭제 (로그도 함께 사라진다)"
    rm -rf "$LIMO_SC_REPO" 2>/dev/null || sudo rm -rf "$LIMO_SC_REPO" || {
      echo 'bye 실패: [저장소] 폴더를 지우지 못했다' >&2; return 1; }
    echo '== bye 완료. 이미지는 그대로 남겨 두었다'
    return 0 )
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
    if [ "${LIMO_RR_TRANSPORT:-}" = cyclone_lo ]; then
      export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOCALHOST_ONLY=0
      export CYCLONEDDS_URI="file://$LIMO_SC_REPO/real/config/dds/cyclonedds_lo.xml"
      export FASTRTPS_DEFAULT_PROFILES_FILE="$LIMO_SC_REPO/real/config/dds/fastdds_lo.xml"
    else
      export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=1
      unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
    fi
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
xr [맵폴더]  시험장: USB 맵 설치 -> rr (RViz 에서 출발점 클릭 -> 경로 PASS -> 주행 창에 go)
xp           경로만: RViz 에서 출발점 클릭 -> PASS 저장 후 끝 (차는 트랙 밖이어도 된다)
xm [맵폴더]  맵 설치만 (네트워크 안 씀, 맵이 바뀌면 이전 경로를 old/ 로 치운다)
sp [맵폴더]  와이파이 켠 상태 1회: git pull + 기종 이미지 pull/빌드 + 맵 설치
             (폴더를 안 주면 USB·Downloads 에서 YAML+PGM 짝을 찾는다)
rr [맵이름]  터미널 하나: 정리 -> bringup -> 통신 점검 -> 주행 (기본 exam)
bye          컨테이너 제거 + .bashrc 한 줄 제거 + 저장소 폴더 삭제 (이미지는 남긴다)
bu  호스트 bringup (리모컨 끈 상태)
ct  limo_race 컨테이너 (로봇 내부 통신, 안에서 자동 source)
dc  통신 확인 10초 (/scan /tf /odometry/filtered + map_server/get_state)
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
