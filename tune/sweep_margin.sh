#!/bin/bash
set +u
source /opt/ros/humble/setup.bash
cd /home/wj/LIMO_GAZEBO/ws_limo_humble
source install/setup.bash
for m in "$@"; do
  out=tune/gp_m${m}.npz
  python3 complete/precompute_path.py --race_margin $m --out $out 2>&1 | grep -E 'ideal lap|build time|min wall|speed min'
  python3 tune/path_clear.py $out 2>&1
  echo "-----"
done
