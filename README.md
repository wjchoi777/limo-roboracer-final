# limo-roboracer-final

AgileX LIMO PRO 실차 자율주행 스택 (ROS 2 Humble). `main` 이 실차 최종본이고(태그 `real-final-4`),
절차 전문은 [RUNBOOK.md](RUNBOOK.md), 구조 요약·측정값·한계·결정 기록은 [NOTES.md](NOTES.md) 에 있다.

**실행 위치**: 노트북에서 ssh → 로봇. bringup 은 **호스트 셸**(tmux), 우리 코드는 **도커 컨테이너**.
도커 명령은 전부 `sudo` 다(로봇 계정은 docker 그룹이 아니다). 주행 노드는 `/cmd_vel` 에 Twist 를 내고,
중계 노드가 `/limo/ack_cmd`(`AckermannDrive`)로 바꿔 실차 Ackermann 드라이버에 넘긴다.

## 시험 당일 명령

### 0. 리모컨을 끈다

리모컨이 켜져 있으면 드라이버가 `control_mode 3` 이 되어 **명령을 전부 무시한다**. 매핑할 때만 켜고 끝나면 다시 끈다.

### 1. 처음 한 번 — 호스트 셸 (노트북 ssh)

```bash
ssh <계정>@<로봇IP>                     # 로그인 환경 메뉴가 나오면 1 (Global)
tmux new -s limo
cd ~/Documents
git clone --branch main https://github.com/wjchoi777/limo-roboracer-final.git
cd limo-roboracer-final
sudo docker pull wj7777/limo_race:real-v3.6
sudo docker run -d --name limo_race --network host --privileged \
  -v "$HOME:$HOME" -w "$HOME/Documents/limo-roboracer-final" \
  -e LIMO_MODEL=PRO -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
  wj7777/limo_race:real-v3.6 sleep infinity
```

`clone` 은 사용자 이름(`wjchoi777`)과 **비밀번호 칸에 토큰(PAT)** 을 물어본다.
`-e LIMO_MODEL=PRO` 는 빼지 않는다. `ROS_DOMAIN_ID` 는 호스트와 같아야 토픽이 보인다.

### 2. 매번 — bringup (호스트 셸, tmux 창 1)

```bash
source /opt/ros/humble/setup.bash
ros2 launch real/launch/bringup.launch.py     # 파일을 못 찾으면: bash real/launch/bringup_switch.sh
python3 real/diag/handover_check.py           # 다른 창에서. PASS/FAIL 과 다음 행동이 나온다
```

라이다·EKF·URDF/TF 에 `limo_base` 대신 **`limo_ackerman_base`** 와 중계 노드를 켜고 **카메라는 뺀다**.
공용 `teleop_launch.py` 는 고치지 않는다.

### 3. 매번 — 컨테이너 진입 (tmux 창 2)

```bash
sudo docker exec -it limo_race bash
source /opt/ros/humble/setup.bash && source real/race/tools/overlay.sh
```

### 4. 순서대로

```bash
ros2 launch real/launch/checkup.launch.py     # 바퀴 띄우고. PASS/FAIL 요약 (1회차)
ros2 launch real/launch/mapping.launch.py     # 리모컨으로 한 바퀴 → Ctrl+C 한 번 (트랙이 바뀌었을 때)
ros2 launch real/launch/race.launch.py        # 주행. 이 터미널을 그대로 둔다
```

경로 판정이 WARN 이면 매핑 launch 가 **PASS 라고 찍지 않고** 다시 매핑하라고 안내한다.

### 5. 회차가 끝나면

```bash
sudo docker rm -f limo_race
cd ~ && sudo rm -rf ~/Documents/limo-roboracer-final
tmux kill-session -t limo
```

### 주행 터미널에서 (단어 + Enter)

```
go        출발 (출발 준비 완료 전에 쳐 두어도 된다)
stop      비상정지
clear     해제
pose      위치 재설정 (멈춰 있을 때만)
Ctrl+C    종료 (정지 명령을 보낸 뒤 끝난다)
```

### `출발 준비 완료` 가 안 뜨고 `지도 일치` 가 0.14 m 보다 클 때 — RViz 로 자리 찍기

launch 를 끄지 않고, 로봇 화면의 **호스트 셸**에서:

```bash
source /opt/ros/humble/setup.bash
rviz2
```

Fixed Frame `map` → **Add → By topic → `/map` → Map** → 툴바 **`2D Pose Estimate`** 로
차가 실제 있는 지점을 누른 뒤 **차가 보는 방향으로** 끌어 놓는다. `지도 일치` 가 0.14 m 밑으로 내려가면
`출발 준비 완료` 가 뜬다(최대 180 s 기다린다). 자세한 것은 RUNBOOK 12절.

### 맵을 다른 로봇으로 옮기기

```bash
scp -r real/race/maps/track <계정>@<받는 로봇 IP>:~/Documents/limo-roboracer-final/real/race/maps/
```

**폴더째로** 옮긴다(경로 파일에 지도 해시가 들어 있다). 차체 치수가 다른 로봇이면 받은 뒤
`ros2 launch real/launch/mapping.launch.py path_only:=true` 로 경로만 다시 만든다.

## 폴더 구조

| 경로 | 무엇 | 실차 주행에 필요한가 |
|---|---|---|
| `RUNBOOK.md` | 실차 런북(처음 점검 · 1회차 측정 네 가지 · 매핑 · 주행 · 문제 해결 · 두 스위치 · 위치 찍기) | 사람이 읽는다 |
| `NOTES.md` | 구조 요약·핵심 측정값·알려진 한계·하지 않기로 한 것·실차 결정 후보 | 사람이 읽는다 |
| `real/launch/` | `bringup` · `checkup` · `mapping` · `race` launch, 드라이버 바꿔치기 스크립트(`bringup_switch.sh`), 구성 탐색(`bringup_parts.py`), 터미널 조작(`console.py`), 실행 조립(`limo_ops.py`) | **필요** |
| `real/config/robot.yaml` | 설정 파일(이 하나만 읽는다). `default_*.yaml` 은 비교용 | **필요** |
| `real/race/` | 주행 노드·경로·장애물·플래너·위치추정·중계(`race_node_real.py`, `racelib.py`, `obstacles.py`, `frenet_planner.py`, `relocalize.py`, `ack_bridge.py`, `localization/`) | **필요** |
| `real/race/maps/track/` | 맵·전역 경로·출발 자세 (매핑 launch 가 만든다, 저장소에 없다) | **필요** |
| `real/race/cpp/` | C++ 스캔 정렬(기본 꺼짐, 켤 때만 빌드) | 선택 |
| `real/race/tools/` | 상태 출력(`race_ops.py`)·위치 재설정(`set_initialpose.py`)·`overlay.sh`·검사 스위트(`run_checks.sh`)·원격 실행 대비(`session.sh`, `racectl.py`)·로그 업로드(`push_robot_logs.sh`)·계획 재생(`replay_plan.py`)·시뮬 하네스(`run_sim.sh`, `sim_lock.sh`, `simctl.sh`, `sim_groundtruth.py`, `sim_obstacle_check.py`, `test_session_detach.sh`) | 운영·검증 |
| `real/race/tests/` | 단위·회귀 검사 16종 + 고정 입력(`fixtures/`) | 검증 |
| `real/race/sim_worlds/` | 시뮬 시험 world 생성기와 배치 실행(정적 20종, 상대차, 예선 연속), 실차 라이다 조건 재현(`scan_real_like.py`, `real_lidar_config.py`) | 시뮬 검증 |
| `real/diag/` | 차 받을 때 점검(`handover_check.py`)·처음 점검(`first_checkup.py`, `topic_probe.py`, `ackermann_test.py`)·보정(`quick_calib.py`)·부하 기록(`load_sampler.py`, `jetson_load.sh`)·카메라(`cam_check.sh`)·경량화 사본(`make_light_config.py`)·공용 모듈(`diaglib.py`) | 1회차·진단 |
| `real/package.xml`, `setup.py`, `setup.cfg`, `resource/`, `limo_race/` | ament_python 패키지(선택 경로, RUNBOOK 부록 A) | 선택 |
| `docker/` | 실차 이미지 Dockerfile 과 컨테이너 실행 스크립트 | 이미지 빌드 |
| `src/limo_ros2/` | Gazebo 시뮬용 패키지(차량 모델·world·sim launch) | 시뮬 전용 |
| `logs/` | 실행 로그(`logs/run_*`)와 진단 결과. 대부분 gitignore | 아니다 |
