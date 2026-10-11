# 시험 당일 순서

WS=/home/wj/LIMO_GAZEBO/ws_limo_humble
글로벌 패스는 complete/global_path.npz 에 이미 계산돼 있습니다. 시험장에서는 계산하지 않습니다.

## 0) 호스트 터미널 (컨테이너 밖) — 1회
xhost +SI:localuser:root
docker restart limo_gazebo_humble
sleep 10
docker exec limo_gazebo_humble bash -lc 'rm -f /dev/shm/fastrtps_*'

## 1) 터미널 A — 시뮬레이터
docker exec -it limo_gazebo_humble bash
source /opt/ros/humble/setup.bash && cd /home/wj/LIMO_GAZEBO/ws_limo_humble && source install/setup.bash
# Q1
ros2 launch limo_car roboracer_sim.launch.py spawn_y:=0.48
# Q2 (위 대신)
ros2 launch limo_car roboracer_sim.launch.py spawn_y:=0.48 world:=/home/wj/LIMO_GAZEBO/ws_limo_humble/worlds_q2/ifac_roboracer_obstacles_1.world

## 2) 터미널 B — 주행 (Q1, Q2 동일)
docker exec -it limo_gazebo_humble bash
source /opt/ros/humble/setup.bash && cd /home/wj/LIMO_GAZEBO/ws_limo_humble && source install/setup.bash
python3 complete/race_node.py
go

# 정상 출력 예시
#   loaded global path from .../complete/global_path.npz
#   path ready: 800 points, length 43.28 m, max speed 1.00 m/s, ...
#   global path ready in 0.05 s, node startup 0.20 s
#   READY - type go and press Enter
#   GO
#   lap 1 time: 43.9~45.2 s

## 3) Ctrl+C 후 재시도 — 시뮬도 반드시 재시작
# 노드를 Ctrl+C 로 끄면 Gazebo 플러그인이 마지막 속도 명령을 유지해서 차가 계속 달립니다.
# 터미널 A, B 에서 Ctrl+C 를 누른 뒤, 호스트 터미널에서:
docker exec limo_gazebo_humble bash -lc 'pkill -9 -f gzserver; pkill -9 -f gzclient; pkill -9 -f rviz2; pkill -9 -f race_node.py'
docker restart limo_gazebo_humble
sleep 10
docker exec limo_gazebo_humble bash -lc 'rm -f /dev/shm/fastrtps_*'
# 그 다음 1) 과 2) 만 다시

## 4) 점검 포인트
# - Gazebo 창 하단 real time factor 가 1.0 근처인지 (배터리면 전원 연결)
# - race_node 로그 첫 줄이 'loaded global path from ...' 인지
#   -> 'GLOBAL PATH FILE NOT USABLE' 배너가 뜨면 global_path.npz 가 없거나 깨진 것.
#      그 경우 노드가 40~60초 동안 직접 계산하고 나서 정상 주행합니다. 급하지 않으면 그대로 기다리면 됩니다.
#      복구 명령: python3 complete/precompute_path.py
# - race_node 로그에 'param ... != file' 경고가 없는지
# - race_node 로그에 'odom stale' 경고가 없는지
# - Q2 에서 장애물마다 'obstacle on path idx ...: pass left/right' 가 뜨는지
