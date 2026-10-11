#!/bin/bash
set +u
source /opt/ros/humble/setup.bash
cd /home/wj/LIMO_GAZEBO/ws_limo_humble
source install/setup.bash
while IFS='|' read -r name args; do
  [ -z "$name" ] && continue
  python3 complete/precompute_path.py $args --out tune/$name.npz > /dev/null 2>&1 || echo "FAIL $name"
  python3 tune/score.py tune/$name.npz
done < "$1"
chown -R 1000:1000 tune
