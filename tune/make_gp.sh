#!/bin/bash
set +u
source /opt/ros/humble/setup.bash
cd /home/wj/LIMO_GAZEBO/ws_limo_humble
source install/setup.bash
python3 complete/precompute_path.py "$@" --out complete/global_path.npz
python3 tune/score.py complete/global_path.npz
chown -R 1000:1000 complete tune
