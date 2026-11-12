#!/usr/bin/env bash
C="${SIM_CONTAINER:-limo_gazebo_humble}"
[[ "$C" =~ ^[[:alnum:]][[:alnum:]_.-]*$ ]] || { echo 'invalid simulator container'; exit 2; }
WS="${WORKSPACE_ROOT:-/home/wj/LIMO_GAZEBO/ws_limo_humble}"
SIM_LOG="${SIM_LAUNCH_LOG:-$WS/logs/tmp/sim_launch_${C}.log}"
printf -v SIM_LOG_QUOTED '%q' "$SIM_LOG"
EXEC_ENV=(-e ROS_LOCALHOST_ONLY=1)
[ -z "${SIM_ROS_DOMAIN:-}" ] || EXEC_ENV+=(-e "ROS_DOMAIN_ID=$SIM_ROS_DOMAIN")
[ -z "${SIM_MASTER_URI:-}" ] || EXEC_ENV+=(-e "GAZEBO_MASTER_URI=$SIM_MASTER_URI")
DEXEC=(docker exec "${EXEC_ENV[@]}" "$C")
DEXECD=(docker exec -d "${EXEC_ENV[@]}" "$C")
WORLD_ARG="${SIM_WORLD:+world:=$SIM_WORLD}"
PARAMS_ARG="${SIM_PARAMS_FILE:+params_file:=$SIM_PARAMS_FILE}"
PAT='gzserver|gzclient|ros2 launch|ackermann_twist_adapter|robot_state_publisher|limo_ackermann|gazebo_ros|launch_amcl|launch_carto_loc|nav2_map_server|map_server|nav2_amcl/amcl|lifecycle_manager|cartographer_node|cartographer_occupancy|race_node_real|mapping_real|dynamic_obstacle.py|sim_groundtruth.py|gz topic -e /gazebo/.*/physics/contacts -u'

list_pids() {
  "${DEXEC[@]}" ps -eo pid,stat,args --no-headers 2>/dev/null \
    | grep -E "$PAT" | grep -v ' grep ' | awk '$2 !~ /^Z/ {print $1}'
}

case "$1" in
  stop)
    for sig in TERM TERM KILL; do
      pids=$(list_pids | tr '\n' ' ')
      [ -z "${pids// /}" ] && break
      "${DEXEC[@]}" bash -c "kill -$sig $pids 2>/dev/null; true"
      sleep 4
    done
    "${DEXEC[@]}" bash -c 'ros2 daemon stop >/dev/null 2>&1; true'
    left=$(list_pids | tr '\n' ' ')
    if [ -z "${left// /}" ]; then echo "stop: no sim process remains"; else
      echo "stop: STILL RUNNING: $left"; "${DEXEC[@]}" ps -eo pid,args --no-headers | grep -E "$PAT" | grep -v ' grep '; exit 1
    fi
    ;;
  check)
    left=$(list_pids | tr '\n' ' ')
    if [ -z "${left// /}" ]; then echo "check: clean"; else echo "check: running: $left"; fi
    ;;
  start)
    left=$(list_pids | tr '\n' ' ')
    if [ -n "${left// /}" ]; then echo "start refused: processes already running: $left"; exit 1; fi
    "${DEXECD[@]}" bash -lc "cd $WS && source /opt/ros/humble/setup.bash && source install/setup.bash && exec ros2 launch limo_car roboracer_sim.launch.py rviz:=false gui:=false ${WORLD_ARG} ${PARAMS_ARG} > $SIM_LOG_QUOTED 2>&1"
    for i in $(seq 1 11); do
      n=$("${DEXEC[@]}" bash -lc 'source /opt/ros/humble/setup.bash && ros2 topic list 2>/dev/null' | grep -xE '/scan|/odom' | wc -l)
      echo "  wait $i: /scan+/odom = $n"
      [ "$n" = "2" ] && echo "  sim up" && exit 0
      sleep 8
    done
    echo "  sim did not come up within 90s"
    exit 1
    ;;
esac
