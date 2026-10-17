# 중간고사 최종 정리 (2026-10-17)

## 최종 설정

코드 기본값에 전부 반영돼 있습니다. 시험장에서 옵션을 붙일 필요가 없습니다.

| 파라미터 | 값 | 역할 |
|---|---|---|
| `seed_mode` / `candidates` | `odom` / `15:2,0:2,25:3` | 매핑 주행 궤적을 시드로, 후보 3개를 병렬 생성해 자동 선택 |
| `candidates2` | `10:2,20:2,30:3,5:1` | 1차 후보가 전부 기준 미달이면 자동으로 시도하는 2차 묶음 |
| `map_align` | 1 | 맵을 world 좌표로 보정 (안 하면 통로가 사라짐) |
| `race_margin` | 0.36 | 레이스라인이 벽에서 유지하려는 거리 |
| `kappa_cap` / `rounds` / `floor` / `allow` | 자동(1.40) / 300 / 0.24 / 0.12 | 곡률 상한. 조향 한계 1.86 아래로 유지 |
| `lookahead_base` | 0.20 | 코너 컷 억제 |
| `obs_margin` / `_max` / `_reserve` | 0.20 / 0.28 / 0.05 | 적응형 장애물 여유, 좁으면 틈 중앙 통과 |
| `obs_range` / `obs_detect_pad` | 4.0 / 0.25 | 장애물 감지 거리와 회피 대상 판정 범위 |
| `steer_rate_limit` | 1.0 | 좁은 틈을 비스듬히 지나는 시간을 줄임 (10/17 변경) |
| `max_speed` | 1.0 | 규정 상한, 변경 없음 |

## 성적

### 손매핑 맵 (실제 시험 조건, `steer_rate_limit` 1.0 적용)

| | 랩타임 | 벽 여유 | 장애물 여유 | 접촉 |
|---|---|---|---|---|
| Q1 ×2 | 43.36 / 43.36 s | 0.191 m | — | **0** |
| Q2 ×8 | 45.65 s (평균) | 0.069 m | 0.000~0.0001 m | **8회 중 2회** |

### 최종 리허설 (빈 maps/ 에서 시험 절차 그대로)

경로: 길이 42.79 m, max\|kappa\| 1.395, 차체 여유 0.2445 m → **PASS**
Q1 44.54 s ×2 / Q2 46.82 s ×2, 접촉 0.

준비 시간 **3분 17초** (호스트 재시작 포함 3분 39초) — 7분 대비 여유 3분 20초.
그중 경로 생성이 86초입니다.

### 맵 4개 교차 검증

| 맵 | Q1 | Q2 | test_c | test_f | 접촉 |
|---|---|---|---|---|---|
| n1 | 43.16 s | 45.36 s (장애물 0.0042) | 43.4 s | 43.7 s | **0** |
| n2 | 43.12 s | 45.34 s (장애물 0.0098) | 43.4 s | 43.7 s | **0** |
| n3 | 43.52 s | 45.42 s (장애물 0.0084) | 43.9 s | 43.9 s | **0** |
| 리허설 맵 | 44.54 s | 46.82 s (장애물 0.012) | 44.8 s | 44.1 s | **0** |

### 장애물 월드 전수 (사용자 손매핑 맵 경로, 각 2회)

| 월드 | 결과 | 랩타임 | 벽 여유 | 장애물 여유 | 접촉 |
|---|---|---|---|---|---|
| ifac_roboracer_obstacles_1 | 완주 | 45.65 s | 0.069 | 0.000 | 8회 중 2회 |
| test_a_1obs_straight | 완주 | 43.59 s | 0.191 | 0.262 | 0 |
| test_b_1obs_preapex | 완주 | 44.22 s | 0.202 | 0.226 | 0 |
| test_c_2obs_str_exit | 완주 | 43.54 s | 0.065 | 0.107 | 0 |
| test_d_2obs_wallhug | 완주 | 43.77 s | 0.110 | 0.253 | 0 |
| test_e_3obs_newpos | 실패 | — | — | — | — |
| test_f_3obs_mixed | 완주 | 43.48 s | 0.059 | 0.090 | 0 |
| test_g_gap035 | 완주 | 43.71 s | 0.191 | 0.236 | 0 |

## 남은 위험

1. **test_e_3obs_newpos 미통과.** 기본 스폰에서 비결정적으로 실패합니다. 그 지점은
   좌우 여유가 −1.5 cm / +0.2 cm 로 어느 쪽으로도 안전 통과 폭이 없습니다.
   파라미터 20종 이상, 경로 8종, 로직 수정 3건 모두 실패했습니다.
2. **Q2 장애물 접촉은 경로에 따라 갈립니다.** 샘플 월드의 한 장애물 옆 틈이
   0.424 m 인데 차폭이 0.31 m 이고, 회피 중 비스듬해지면 유효 폭이 0.357 m 가 되어
   여유가 1.7 cm 밖에 남지 않습니다.
   **n1/n2/n3 와 리허설 맵 경로는 모두 접촉 0**, 손매핑 맵 경로만 접촉이 납니다.
   `steer_rate_limit` 을 1.0 으로 올려 **3/4 → 1/4 로 줄였지만 0 은 아닙니다.**
   매핑 품질이 좋을수록(PASS 의 차체 여유가 클수록) Q2 가 안전합니다.
   계측·시도 전체는 NIGHT_REPORT 11절 참고.
3. 경로 품질이 매핑 회차마다 다릅니다. PASS/RETRY 를 반드시 확인하세요.

## 배포 워크스페이스 확인 (수정 안 함)

9/16 배포본(`~/Downloads/LIMO_GAZEBO.zip`)과 비교했습니다.

| 항목 | 배포본 | 현재 | 판정 |
|---|---|---|---|
| 바퀴 마찰 `mu1`/`mu2` | 0.8 / 0.8 | 0.8 / 0.8 | 동일 |
| `kp` / `kd` | 100000 / 100 | 100000 / 100 | 동일 |
| `urdf/` 전체 | — | — | 차이 없음 |
| `ackermann_with_sensor.xacro` | — | — | 동일 |
| `max_speed` | 0.5 | 1.0 | 이후 1 m/s 재배포분과 일치 |
| 구동 플러그인 | — | `libgazebo_ros_ackermann_drive.so` | Ackermann (4WD 아님) |

차이는 `max_speed` 한 줄뿐이고 교수님 재배포 내용과 같습니다.

---

# 시험 당일 순서

터미널 4개입니다. 총 **14줄**.

## Q1 — 준비 7분

### H (호스트) — 3줄

```
xhost +SI:localuser:root
docker restart limo_gazebo_humble
docker exec limo_gazebo_humble bash -lc 'rm -f /dev/shm/fastrtps_*'
```

`docker restart` 뒤 10초 기다렸다 세 번째 줄.

### A (시뮬) — 3줄

```
docker exec -it limo_gazebo_humble bash
source /opt/ros/humble/setup.bash && cd /home/wj/LIMO_GAZEBO/ws_limo_humble && source install/setup.bash
ros2 launch limo_car roboracer_sim.launch.py
```

차가 `x=0, y=1.0, yaw=0` 에 뜹니다. 스폰 인자 붙이지 않습니다.

### B (매핑) — 3줄

```
docker exec -it limo_gazebo_humble bash
source /opt/ros/humble/setup.bash && cd /home/wj/LIMO_GAZEBO/ws_limo_humble && source install/setup.bash
python3 complete/mapping.py
```

`MAPPING RUNNING` 배너가 뜨면 준비 완료.

### C (teleop) — 3줄

```
docker exec -it limo_gazebo_humble bash
source /opt/ros/humble/setup.bash && cd /home/wj/LIMO_GAZEBO/ws_limo_humble && source install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

한 바퀴 돌고 C 에서 Ctrl+C → B 에서 Ctrl+C.
B 가 궤적·맵 저장과 경로 생성까지 자동으로 합니다.
보통 60~90초, 1차 후보가 전부 실패해 2차까지 가면 약 130초입니다.

### B (주행) — 2줄

```
python3 complete/race_node.py
go
```

## Q2 — 준비 5분

매핑 없음. Q1 경로를 그대로 씁니다.

A 에서 Ctrl+C 후 H 재시작 3줄을 다시 치고, A 에서 월드만 바꿔서:

```
ros2 launch limo_car roboracer_sim.launch.py world:=<USB에서 받은 world 경로>
```

B 에서 2줄:

```
python3 complete/race_node.py
go
```

## 재시도

A, B 에서 Ctrl+C 후 H 에서:

```
docker exec limo_gazebo_humble bash -lc 'pkill -9 -f gzserver; pkill -9 -f gzclient; pkill -9 -f rviz2; pkill -9 -f race_node.py; pkill -9 -f cartographer; pkill -9 -f mapping.py'
docker restart limo_gazebo_humble
docker exec limo_gazebo_humble bash -lc 'rm -f /dev/shm/fastrtps_*'
```

그 다음 A 의 launch 와 B 의 주행 2줄만 다시. 맵과 경로는 그대로 남아 있습니다.

---

# 키보드 매핑 요령

- `i` 전진, `j`/`l` 조향, `k` 정지. **속도는 기본 0.5 m/s 그대로.**
- **한 바퀴 70~90초.** 느리게 기어가면 맵이 나빠집니다(0.2 m/s 로 돈 맵은 RETRY).
- **출발점 1 m 안에서 정지.** 3 m 넘게 벌어지면 궤적이 버려집니다.
- 지그재그는 괜찮습니다(좌우 ±20 cm 까지 흡수). 벽에 살짝 스쳐도 무방.
- 두 바퀴 돌면 자동으로 첫 바퀴만 잘라 씁니다.

# PASS / RETRY 대응

경로 생성 마지막 줄을 봅니다.

```
  PASS  -  length 42.79 m, max |kappa| 1.39, body clearance 0.244 m, est lap 42.8 s
```

**PASS 면 그대로 주행.** 칠 명령은 없습니다.

1차 후보 3개가 전부 기준에 못 미치면 `precompute` 가 **자동으로** 2차 후보 4개를
병렬로 더 돌립니다(`no candidate met the safety limits, trying the fallback set`).
실측에서 1차가 전부 실패한 맵이 2차에서 PASS(max\|kappa\| 1.39)가 났고, 총 133초 걸렸습니다.

**그래도 RETRY 가 뜨면 재매핑하세요** (H 재시작부터 다시). 칠 복구 명령은 없습니다.

판정 기준은 네 가지입니다: 길이 41~46 m, max\|kappa\| ≤ 1.86, 차체 여유 ≥ 0.07 m,
패스 벽 여유 ≥ 0.15 m.
