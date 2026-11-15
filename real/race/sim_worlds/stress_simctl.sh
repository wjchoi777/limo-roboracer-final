#!/usr/bin/env bash
# Drop-in replacement for real/race/tools/simctl.sh that brings the simulator up
# through stress_sim.launch.py, so the error injector sits between Gazebo and
# the stack. Used as SIMCTL=real/race/sim_worlds/stress_simctl.sh with run_sim.sh.
C=limo_gazebo_humble
WS=/home/wj/LIMO_GAZEBO/ws_limo_humble
LAUNCH=$WS/real/race/sim_worlds/stress_sim.launch.py
WORLD_ARG="${SIM_WORLD:+world:=$SIM_WORLD}"
PARAMS_ARG="${SIM_PARAMS_FILE:+params_file:=$SIM_PARAMS_FILE}"
FAULT_ARG="${STRESS_CFG:+fault_config:=$STRESS_CFG}"
SEED_ARG="${STRESS_SEED:+fault_seed:=$STRESS_SEED}"
PAT='gzserver|gzclient|ros2 launch|ackermann_twist_adapter|robot_state_publisher|limo_ackermann|gazebo_ros|launch_amcl|launch_carto_loc|nav2_map_server|map_server|nav2_amcl/amcl|lifecycle_manager|cartographer_node|cartographer_occupancy|race_node_real|mapping_real|dynamic_obstacle.py|vehicle_obstacle.py|qual_sequence.py|fault_inject.py|sim_groundtruth.py|gz topic -e /gazebo/.*/physics/contacts -u'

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
    docker exec -d "$C" bash -lc "cd $WS && source /opt/ros/humble/setup.bash && source install/setup.bash && exec ros2 launch $LAUNCH gui:=false ${WORLD_ARG} ${PARAMS_ARG} ${FAULT_ARG} ${SEED_ARG} > logs/tmp/sim_launch.log 2>&1"
    for i in $(seq 1 11); do
      n=$(docker exec "$C" bash -lc 'source /opt/ros/humble/setup.bash && ros2 topic list 2>/dev/null' | grep -xE '/scan_raw|/odom_raw' | wc -l)
      echo "  wait $i: /scan_raw+/odom_raw = $n"
      [ "$n" = "2" ] && echo "  sim up" && exit 0
      sleep 8
    done
    echo "  sim did not come up within 90s"
    exit 1
    ;;
esac
