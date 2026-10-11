#!/bin/bash
# host-side: usage repeat.sh <q1|q2> <n> <prefix> [rviz]
MODE=$1; N=$2; PFX=$3; RVIZ=${4:-true}
WS=/home/wj/LIMO_GAZEBO/ws_limo_humble
i=1
while [ $i -le $N ]; do
  for attempt in 1 2 3; do
    docker exec limo_gazebo_humble bash -lc "pkill -9 -f gzserver; pkill -9 -f gzclient; pkill -9 -f rviz2" >/dev/null 2>&1
    docker restart limo_gazebo_humble >/dev/null
    sleep 8
    docker exec limo_gazebo_humble bash -lc "rm -f /dev/shm/fastrtps_*; ls /dev/shm | wc -l" >/dev/null 2>&1
    sleep 4
    OUT=$(docker exec -e UDP_ONLY=$UDP_ONLY -e NODE_UDP=$NODE_UDP -e NODEARGS="$NODEARGS" -e NODEPY="$NODEPY" -e NETBLOCK="$NETBLOCK" -e RACE_DBG="$RACE_DBG" -e SPAWN="$SPAWN" limo_gazebo_humble bash -lc "$WS/tune/run_trial.sh $MODE ${PFX}_$i $RVIZ" 2>&1)
    L=$WS/tune/logs/${PFX}_$i
    if grep -q 'gzserver-3.*process has died' $L/sim.log 2>/dev/null; then
      echo "### $MODE run $i attempt $attempt: SIM PROCESS DIED -> retry"
      continue
    fi
    echo "### $MODE run $i (attempt $attempt)"
    echo "$OUT" | grep -E 'TRIAL_JSON|param .*!='
    break
  done
  i=$((i+1))
done
