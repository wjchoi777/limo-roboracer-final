#!/usr/bin/env bash
C=limo_gazebo_humble
WS=/home/wj/LIMO_GAZEBO/ws_limo_humble
WORLD_ARG="${SIM_WORLD:+world:=$SIM_WORLD}"
PARAMS_ARG="${SIM_PARAMS_FILE:+params_file:=$SIM_PARAMS_FILE}"
SPAWN_ARG=""
if [ -n "${SIM_SPAWN:-}" ]; then
  read -r sx sy syaw <<< "$SIM_SPAWN"
  SPAWN_ARG="spawn_x:=$sx spawn_y:=$sy spawn_yaw:=$syaw"
fi
PAT='gzserver|gzclient|ros2 launch|ackermann_twist_adapter|robot_state_publisher|limo_ackermann|gazebo_ros|launch_amcl|nav2_map_server|map_server|nav2_amcl/amcl|lifecycle_manager|cartographer_node|cartographer_occupancy|race_node_real|mapping_real|sim_groundtruth.py|gz topic -e /gazebo/.*/physics/contacts -u'

list_pids() {
  docker exec "$C" ps -eo pid,args --no-headers 2>/dev/null \
    | grep -E "$PAT" | grep -v ' grep ' | awk '{print $1}'
}

case "$1" in
  stop)
    for sig in TERM TERM KILL; do
      pids=$(list_pids | tr '\n' ' ')
      [ -z "${pids// /}" ] && break
      docker exec "$C" bash -c "kill -$sig $pids 2>/dev/null; true"
      sleep 4
    done
    docker exec "$C" bash -c 'ros2 daemon stop >/dev/null 2>&1; true'
    left=$(list_pids | tr '\n' ' ')
    if [ -z "${left// /}" ]; then echo "stop: no sim process remains"; else
      echo "stop: STILL RUNNING: $left"; docker exec "$C" ps -eo pid,args --no-headers | grep -E "$PAT" | grep -v ' grep '; exit 1
    fi
    ;;
  check)
    left=$(list_pids | tr '\n' ' ')
    if [ -z "${left// /}" ]; then echo "check: clean"; else echo "check: running: $left"; fi
    ;;
  start)
    left=$(list_pids | tr '\n' ' ')
    if [ -n "${left// /}" ]; then echo "start refused: processes already running: $left"; exit 1; fi
    docker exec -d "$C" bash -lc "cd $WS && source /opt/ros/humble/setup.bash && source install/setup.bash && exec ros2 launch limo_car roboracer_sim.launch.py rviz:=false gui:=false ${WORLD_ARG} ${PARAMS_ARG} ${SPAWN_ARG} > logs/tmp/sim_launch.log 2>&1"
    for i in $(seq 1 11); do
      n=$(docker exec "$C" bash -lc 'source /opt/ros/humble/setup.bash && ros2 topic list 2>/dev/null' | grep -xE '/scan|/odom' | wc -l)
      echo "  wait $i: /scan+/odom = $n"
      [ "$n" = "2" ] && echo "  sim up" && exit 0
      sleep 8
    done
    echo "  sim did not come up within 90s"
    exit 1
    ;;
esac
