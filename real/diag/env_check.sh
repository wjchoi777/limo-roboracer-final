#!/usr/bin/env bash
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"

usage() {
  cat <<USAGE
env_check.sh - check the host and the ROS environment before a practice run

usage: env_check.sh [--pull] [--image NAME] [--model M] [--logdir DIR] [--help]

  --pull         also time 'docker pull' of the race image
  --image NAME   image for --pull (default wj7777/limo_race:latest)
  --model M      force the model instead of reading /proc/device-tree/model
  --logdir DIR   write into DIR instead of logs/<model>_<host>_<stamp>

Writes <logdir>/env.txt. Missing packages are only reported with the install
command - nothing is installed.
USAGE
}

PULL=0
IMAGE="wj7777/limo_race:latest"
MODEL=""
LOGDIR=""
while [ $# -gt 0 ]; do
  case "$1" in
    --pull) PULL=1; shift ;;
    --image) IMAGE="$2"; shift 2 ;;
    --model) MODEL="$2"; shift 2 ;;
    --logdir) LOGDIR="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "unknown argument: $1" >&2; usage >&2; exit 2 ;;
  esac
done

RAW_MODEL="unknown"
[ -r /proc/device-tree/model ] && RAW_MODEL="$(tr -d '\0' < /proc/device-tree/model)"
if [ -z "$MODEL" ]; then
  case "$RAW_MODEL" in
    *Orin*) MODEL=PRO ;;
    *Nano*|*Jetson*) MODEL=LIMO1 ;;
    *) MODEL=SIM ;;
  esac
fi
HOST="$(hostname)"
CONFIG="$REPO/real/config/default_${MODEL}.yaml"
[ -f "$CONFIG" ] || CONFIG="$REPO/real/config/default_PRO.yaml"

if [ -z "$LOGDIR" ]; then
  LOGDIR="$REPO/logs/${MODEL}_${HOST}_$(date +%Y%m%d_%H%M%S)"
fi
mkdir -p "$LOGDIR"
OUT="$LOGDIR/env.txt"

echo "model=$MODEL hostname=$HOST config=$CONFIG"
echo "writing $OUT"

{
  echo "model=$MODEL hostname=$HOST config=$CONFIG"
  echo "device-tree=\"$RAW_MODEL\""
  echo "date=$(date -Is)"
  echo
  echo "== host =="
  echo "arch:        $(uname -m)"
  echo "kernel:      $(uname -r)"
  echo "nproc:       $(nproc 2>/dev/null || echo n/a)"
  echo "memory:      $(free -h 2>/dev/null | awk '/^Mem:/{print $2" total, "$7" available"}' || echo n/a)"
  echo "disk (/):    $(df -h / 2>/dev/null | awk 'NR==2{print $2" total, "$4" free"}' || echo n/a)"
  if [ -r /etc/nv_tegra_release ]; then
    echo "L4T:         $(head -1 /etc/nv_tegra_release)"
  else
    echo "L4T:         not a Tegra board (/etc/nv_tegra_release missing)"
  fi
  if command -v docker >/dev/null 2>&1; then
    echo "docker:      $(docker --version 2>&1 | head -1)"
    echo "docker info: $(timeout 20 docker info --format '{{.ServerVersion}} storage={{.Driver}}' 2>&1 | head -1)"
  else
    echo "docker:      MISSING"
  fi
  if [ -d /opt/ros ]; then
    echo "host ROS:    $(ls /opt/ros 2>/dev/null | tr '\n' ' ')"
  else
    echo "host ROS:    none under /opt/ros (ROS runs in the container)"
  fi
  echo
  echo "== ROS environment =="
  for v in ROS_DISTRO ROS_DOMAIN_ID RMW_IMPLEMENTATION ROS_LOCALHOST_ONLY ROS_VERSION AMENT_PREFIX_PATH; do
    echo "$v=${!v:-<unset>}"
  done
  echo
  echo "== ROS packages =="
  if command -v ros2 >/dev/null 2>&1; then
    PKGS="$(timeout 60 ros2 pkg list 2>/dev/null)"
    for p in cartographer_ros nav2_amcl nav2_map_server nav2_lifecycle_manager ackermann_msgs; do
      if echo "$PKGS" | grep -qx "$p"; then
        echo "$p: ok"
      else
        deb="ros-${ROS_DISTRO:-humble}-$(echo "$p" | tr '_' '-')"
        echo "$p: MISSING   ->   sudo apt-get install -y $deb"
      fi
    done
  else
    echo "ros2 CLI not on PATH - source /opt/ros/humble/setup.bash inside the container first"
    echo "   ->   sudo apt-get install -y ros-humble-cartographer-ros ros-humble-nav2-amcl ros-humble-nav2-map-server ros-humble-nav2-lifecycle-manager ros-humble-ackermann-msgs"
  fi
  echo
  echo "== python =="
  echo "python3: $(python3 -V 2>&1)"
  for m in numpy yaml rclpy; do
    if python3 -c "import $m" 2>/dev/null; then
      echo "$m: ok"
    else
      echo "$m: MISSING   ->   sudo apt-get install -y python3-$m"
    fi
  done
  if [ "$PULL" -eq 1 ]; then
    echo
    echo "== docker pull $IMAGE =="
    t0=$(date +%s)
    if timeout 3600 docker pull "$IMAGE" >/dev/null 2>&1; then
      echo "pull ok in $(( $(date +%s) - t0 )) s"
      docker image inspect "$IMAGE" --format 'arch={{.Architecture}}/{{.Os}} size={{.Size}} bytes' 2>/dev/null
    else
      echo "pull FAILED after $(( $(date +%s) - t0 )) s"
    fi
  fi
} 2>&1 | tee "$OUT"

echo "done: $OUT"
