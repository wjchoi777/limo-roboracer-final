#!/bin/bash
# usage: run_trial.sh <q1|q2> <tag> [rviz] [duration]
set +u
WS=/home/wj/LIMO_GAZEBO/ws_limo_humble
MODE=$1; TAG=$2; RVIZ=${3:-false}; DUR=${4:-150}
LOG=$WS/tune/logs/$TAG
rm -rf $LOG; mkdir -p $LOG
source /opt/ros/humble/setup.bash
cd $WS
source install/setup.bash
if [ -n "$NETBLOCK" ]; then
  export GAZEBO_MODEL_DATABASE_URI=""
  export http_proxy=http://127.0.0.1:9 https_proxy=http://127.0.0.1:9
  export ROS_DOMAIN_ID=0
fi
if [ -n "$UDP_ONLY" ]; then export FASTRTPS_DEFAULT_PROFILES_FILE=$WS/tune/fastdds_udp.xml; fi
WARG=""; MARG=""
case "$MODE" in
  q1) ;;
  q2) WARG="world:=$WS/worlds_q2/ifac_roboracer_obstacles_1.world"; MARG="--q2 --world $WS/worlds_q2/ifac_roboracer_obstacles_1.world" ;;
  *)  WARG="world:=$WS/worlds_q2/$MODE.world"; MARG="--world $WS/worlds_q2/$MODE.world" ;;
esac
pkill -9 -f gzserver; pkill -9 -f gzclient; pkill -9 -f rviz2; pkill -9 -f race_node.py; pkill -9 -f monitor_trial.py
for i in $(seq 1 20); do pgrep -f gzserver > /dev/null || break; sleep 1; done
if pgrep -f gzserver > /dev/null; then echo "ABORT: stray gzserver"; exit 2; fi
ros2 launch limo_car roboracer_sim.launch.py rviz:=$RVIZ $WARG $SPAWN > $LOG/sim.log 2>&1 &
SIM=$!
for i in $(seq 1 90); do
  if ros2 topic list 2>/dev/null | grep -q '^/scan$'; then break; fi
  sleep 1
done
sleep 5
python3 $WS/tune/monitor_trial.py $MARG --duration $DUR --out $LOG/result.json > $LOG/monitor.log 2>&1 &
MON=$!
START_WALL=$(date +%s)
FIFO=$LOG/go.fifo; rm -f $FIFO; mkfifo $FIFO
RACE_DBG=$RACE_DBG AVOID_DBG=$AVOID_DBG FASTRTPS_DEFAULT_PROFILES_FILE=${NODE_UDP:+$WS/tune/fastdds_udp.xml} python3 ${NODEPY:-$WS/complete/race_node.py} $NODEARGS < $FIFO > $LOG/node.log 2>&1 &
NODE=$!
exec 3> $FIFO
sleep 4
echo go >&3
wait $MON
exec 3>&-
kill -INT $NODE 2>/dev/null
sleep 1
pkill -9 -f race_node.py; pkill -9 -f monitor_trial.py
kill $SIM 2>/dev/null
pkill -9 -f gzserver; pkill -9 -f gzclient; pkill -9 -f rviz2; pkill -f robot_state_publisher; pkill -f ackermann_twist_adapter; pkill -f 'ros2 launch'
rm -f $FIFO
sleep 3
chown -R 1000:1000 $WS/tune/logs 2>/dev/null
grep TRIAL_JSON $LOG/monitor.log
echo "--- node ---"
grep -E "loaded global path|param .*!=|path ready|node startup|lap [0-9]|obstacle|DBG|READY|GO" $LOG/node.log | tail -70
exit 0
