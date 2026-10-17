# 시험 당일 절차

터미널 4개를 씁니다. H(호스트), A(시뮬), B(매핑→주행), C(teleop).
B 와 C 의 앞 두 줄은 모든 컨테이너 터미널에서 같습니다.

---

## Q1 — 준비 7분, 주행 3분

### H — 호스트, 1회

```
xhost +SI:localuser:root
```

### A — 시뮬레이터

```
docker exec -it limo_gazebo_humble bash
source /opt/ros/humble/setup.bash && cd /home/wj/LIMO_GAZEBO/ws_limo_humble && source install/setup.bash
ros2 launch limo_car roboracer_sim.launch.py
```

차가 `x=0, y=1.0, yaw=0` 에 뜹니다. **스폰 인자는 붙이지 않습니다.**

### B — 매핑

```
docker exec -it limo_gazebo_humble bash
source /opt/ros/humble/setup.bash && cd /home/wj/LIMO_GAZEBO/ws_limo_humble && source install/setup.bash
python3 complete/mapping.py
```

`MAPPING RUNNING` 배너가 뜨면 준비 완료입니다.

### C — teleop

```
docker exec -it limo_gazebo_humble bash
source /opt/ros/humble/setup.bash && cd /home/wj/LIMO_GAZEBO/ws_limo_humble && source install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

한 바퀴 돌고 **C 에서 Ctrl+C → B 에서 Ctrl+C**.
저장 확인은 `recorded ... odom points` 와 `map saved` 두 줄이 **모두** 떴는지로 합니다.
(`maps/` 에 이전 맵이 남아 있으면 저장이 실패해도 `map saved` 가 뜰 수 있습니다.
시험장에서는 `maps/` 가 비어 있으니 해당되지 않습니다.)
B 가 궤적 저장, 맵 저장, 경로 생성까지 자동으로 합니다.
보통 60~90초, 1차 후보가 전부 실패해 2차까지 가면 약 130초입니다.

### B — 주행

```
python3 complete/race_node.py
go
```

첫 줄이 `loaded global path from .../complete/global_path.npz` 여야 합니다.

---

## Q2 — 준비 5분, 주행 5분

**매핑하지 않습니다.** Q1 에서 만든 `complete/global_path.npz` 를 그대로 씁니다.

### 1. USB 에서 world 파일 복사

파일 관리자로 USB 의 world 파일을
`/home/wj/LIMO_GAZEBO/ws_limo_humble/worlds_q2/` 폴더에 복사합니다.

### 2. A — 시뮬레이터 다시 띄우기

A 에서 Ctrl+C 로 Q1 시뮬을 끄고, 같은 터미널에서:

```
ros2 launch limo_car roboracer_sim.launch.py world:=worlds_q2/<파일이름>.world
```

작업 폴더가 `ws_limo_humble` 이므로 **상대경로 그대로 동작합니다**(실측 확인).

### 3. B — 주행

```
python3 complete/race_node.py
go
```

장애물마다 `obstacle on path idx ...: pass left/right` 로그가 떠야 합니다.

---

## 재시도

주행 노드만 Ctrl+C 하면 Gazebo 플러그인이 마지막 속도 명령을 물고 있어 차가 계속 달립니다.
A 와 B 에서 Ctrl+C 한 뒤, A 에서 launch 를 다시 올리고 B 에서 주행 2줄만 다시 칩니다.
맵과 경로는 그대로 남아 있습니다.

## 그래도 안 될 때만

시뮬이 안 뜨거나 토픽이 안 들어오면 H 에서:

```
docker exec limo_gazebo_humble bash -lc 'pkill -9 -f gzserver; pkill -9 -f gzclient; pkill -9 -f rviz2; pkill -9 -f race_node.py; pkill -9 -f cartographer; pkill -9 -f mapping.py'
docker restart limo_gazebo_humble
docker exec limo_gazebo_humble bash -lc 'rm -f /dev/shm/fastrtps_*'
```

`docker restart` 뒤 10초 기다렸다 세 번째 줄을 칩니다. 그 다음 A 부터 다시.

---

## 키보드 매핑 요령

- `i` 전진, `j`/`l` 조향, `k` 정지. **속도는 기본 0.5 m/s 그대로 두세요.**
- **한 바퀴 70~90초.** 느리게 기어가면 맵이 나빠집니다(0.2 m/s 로 돈 맵은 RETRY 였습니다).
- **출발점 1 m 안에서 정지.** 3 m 넘게 벌어지면 궤적이 버려집니다.
- 지그재그는 괜찮습니다. 좌우 ±20 cm 흔들림까지는 최적화가 지웁니다.
- 벽에 살짝 스쳐도 경로 품질에 영향 없습니다.
- 두 바퀴 돌면 자동으로 첫 바퀴만 잘라 씁니다.

## PASS / RETRY 대응

경로 생성 마지막 줄을 봅니다.

```
  PASS  -  length 42.55 m, max |kappa| 1.39, body clearance 0.190 m, est lap 42.6 s
```

**PASS 면 그대로 주행합니다.** 칠 명령은 없습니다.

1차 후보 3개가 전부 기준에 못 미치면 `precompute` 가 **자동으로** 2차 후보 4개를
더 돌립니다(`no candidate met the safety limits, trying the fallback set`).

**두 묶음 다 실패해 RETRY 가 뜨면 재매핑합니다.** A 를 Ctrl+C 로 끄고 다시 띄운 뒤
B 의 `mapping.py` 부터 다시 하세요. 복구용으로 칠 명령은 없습니다.

판정 기준 네 가지: 길이 41~46 m, max|kappa| ≤ 1.86, 차체 여유 ≥ 0.07 m,
패스 벽 여유 ≥ 0.15 m.

## 하지 말 것

- `-p world_file:=...` 나 `--world_file` 옵션을 붙이지 마세요.
  기본값(Q1 원본 world)이 맞습니다. Q2 world 를 가리키면 장애물을 미리 아는 셈이 됩니다.
- 스폰 인자(`spawn_x`, `spawn_y`)를 붙이지 마세요. 기본 스폰에서 매핑해야 합니다.
- 4WD(`roboracer_4diff_sim.launch.py`)를 쓰지 마세요. Ackermann 만 사용합니다.
