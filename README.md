# limo-roboracer-midterm

LIMO / RoboRacer Gazebo (ROS 2 Humble) 중간시험 워크스페이스.
전체 절차와 점검 포인트는 [tune/EXAM_STEPS.md](tune/EXAM_STEPS.md) 참고.

## 시험 실행 순서

글로벌 패스는 `complete/global_path.npz` 에 미리 계산돼 있습니다. 시험장에서는 계산하지 않습니다.

0. 호스트 터미널 (1회)

   ```bash
   xhost +SI:localuser:root
   docker restart limo_gazebo_humble
   sleep 10
   docker exec limo_gazebo_humble bash -lc 'rm -f /dev/shm/fastrtps_*'
   ```

1. 터미널 A — 시뮬레이터

   ```bash
   docker exec -it limo_gazebo_humble bash
   source /opt/ros/humble/setup.bash && cd /home/wj/LIMO_GAZEBO/ws_limo_humble && source install/setup.bash
   # Q1
   ros2 launch limo_car roboracer_sim.launch.py spawn_y:=0.48
   # Q2 (위 대신)
   ros2 launch limo_car roboracer_sim.launch.py spawn_y:=0.48 \
     world:=/home/wj/LIMO_GAZEBO/ws_limo_humble/worlds_q2/ifac_roboracer_obstacles_1.world
   ```

2. 터미널 B — 주행 (Q1, Q2 동일)

   ```bash
   docker exec -it limo_gazebo_humble bash
   source /opt/ros/humble/setup.bash && cd /home/wj/LIMO_GAZEBO/ws_limo_humble && source install/setup.bash
   python3 complete/race_node.py
   go
   ```

3. 재시도할 때는 시뮬레이터도 반드시 재시작 (노드만 Ctrl+C 하면 Gazebo 플러그인이 마지막 속도 명령을 유지합니다)

   ```bash
   docker exec limo_gazebo_humble bash -lc 'pkill -9 -f gzserver; pkill -9 -f gzclient; pkill -9 -f rviz2; pkill -9 -f race_node.py'
   docker restart limo_gazebo_humble
   sleep 10
   docker exec limo_gazebo_humble bash -lc 'rm -f /dev/shm/fastrtps_*'
   ```

   그 다음 1), 2) 만 다시.

## 기록

### Q1 — 장애물 없는 트랙 1랩

- 글로벌 패스 800 points, 길이 43.28 m, max speed 1.00 m/s
- 랩 타임 43.9 ~ 45.2 s
- 패스 로드 0.05 s, 노드 기동 0.20 s
- 실행: `complete/race_node.py` + `roboracer_sim.launch.py spawn_y:=0.48`

### Q2 — 장애물 월드

- 월드: `worlds_q2/ifac_roboracer_obstacles_1.world` (장애물 배치 변형들은 `worlds_q2/test_*.world`)
- 주행 노드는 Q1 과 동일 (`complete/race_node.py`)
- 정상 동작 확인: 장애물마다 `obstacle on path idx ...: pass left/right` 로그가 떠야 함

## 주요 파일

- `complete/race_node.py` — 시험용 주행 노드
- `complete/global_path.npz` — 미리 계산된 글로벌 패스
- `complete/precompute_path.py` — 패스 재생성 (npz 가 깨졌을 때만)
- `complete/fastdds_udp.xml` — Fast DDS UDP 전용 프로파일
- `maps/`, `worlds_q2/` — 맵과 Q2 월드
- `src/limo_ros2/limo_car/rviz/race.rviz` — 주행용 RViz 설정
- `tune/` — 파라미터 스윕 / 평가 스크립트

## 저장소에서 빠진 것

- `build/`, `install/`, `log/` — 컨테이너에서 재빌드
- `src/limo_ros2/**/meshes/` — 약 200 MB (52 MB `limo_base.dae` 2개 포함). 시뮬 실행 전 upstream limo_ros2 에서 받아야 합니다.
- `tune/logs/` — 시행 로그 1207개 / 136 MB
