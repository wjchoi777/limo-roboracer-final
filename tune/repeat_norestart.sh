#!/bin/bash
MODE=$1; N=$2; PFX=$3; RVIZ=${4:-true}
WS=/home/wj/LIMO_GAZEBO/ws_limo_humble
docker exec limo_gazebo_humble bash -lc "pkill -9 -f gzserver; pkill -9 -f gzclient; pkill -9 -f rviz2; sleep 2; rm -f /dev/shm/fastrtps_*" >/dev/null 2>&1
for i in $(seq 1 $N); do
  echo "### $MODE run $i (no container restart)"
  docker exec limo_gazebo_humble bash -lc "$WS/tune/run_trial.sh $MODE ${PFX}_$i $RVIZ" 2>&1 | grep -E 'TRIAL_JSON'
  docker exec limo_gazebo_humble bash -lc "rm -f /dev/shm/fastrtps_*" >/dev/null 2>&1
  sleep 5
done
