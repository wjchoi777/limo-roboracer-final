# 시험 당일 순서 (매핑 포함 / 2026-10-16 최종)

WS = `/home/wj/LIMO_GAZEBO/ws_limo_humble`

맵과 `complete/global_path.npz` 는 워크스페이스에 **없습니다**. 시험장에서 매핑부터 만듭니다.
옛 맵과 옛 패스는 `/home/wj/LIMO_GAZEBO_old_maps/` 로 옮겨뒀습니다.

터미널 4개: H(호스트), A(시뮬), B(매핑→주행), C(teleop).
B/C 의 앞 두 줄(`docker exec` + `source`)은 모든 컨테이너 터미널에서 동일합니다.

---

## 0) H — 호스트, 1회

```
xhost +SI:localuser:root
docker restart limo_gazebo_humble
docker exec limo_gazebo_humble bash -lc 'rm -f /dev/shm/fastrtps_*'
```

`docker restart` 뒤 10초쯤 기다렸다가 세 번째 줄을 칩니다.

## 1) A — 시뮬레이터 (기본 스폰, 인자 없음)

```
docker exec -it limo_gazebo_humble bash
source /opt/ros/humble/setup.bash && cd /home/wj/LIMO_GAZEBO/ws_limo_humble && source install/setup.bash
ros2 launch limo_car roboracer_sim.launch.py
```

차가 `x=0.0, y=1.0, yaw=0` 에 뜹니다. 스폰 인자는 붙이지 않습니다.

## 2) B — 매핑

```
docker exec -it limo_gazebo_humble bash
source /opt/ros/humble/setup.bash && cd /home/wj/LIMO_GAZEBO/ws_limo_humble && source install/setup.bash
python3 complete/mapping.py
```

`MAPPING RUNNING` 배너가 뜨면 준비된 겁니다. 이 한 줄이 Cartographer 2개를 띄우고
주행 궤적을 기록하며, Ctrl+C 하면 궤적·맵 저장과 경로 생성까지 자동으로 이어집니다.

## 3) C — teleop 로 한 바퀴

```
docker exec -it limo_gazebo_humble bash
source /opt/ros/humble/setup.bash && cd /home/wj/LIMO_GAZEBO/ws_limo_humble && source install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

- 토픽은 `/cmd_vel` 이 맞습니다(기본값). `/ackermann_controller/cmd_vel` 로 직접 보내면 안 됩니다 —
  그쪽은 `angular.z` 가 조향각(rad, ±0.42)이라 teleop 기본 1.0 이 포화돼서 조종이 안 됩니다.
  launch 가 띄우는 `ackermann_twist_adapter` 가 `/cmd_vel` 을 알아서 변환합니다.
- `i` 전진, `j`/`l` 좌우, `k` 정지. **속도는 기본 0.5 m/s 그대로 두세요.**
- **느리게 기어가지 마세요.** 0.2 m/s 로 아주 느리게 돈 맵만 RETRY 가 떴습니다.
  한 바퀴 **70~90초**가 적당합니다.
- 기본 스폰에서 출발해 트랙을 **한 바퀴** 돌고, 출발점 근처로 돌아와 `k` 로 세웁니다.
- **출발점 가까이 돌아와서 멈추세요.** 시작과 끝이 3 m 넘게 벌어지면 궤적이 버려집니다.
- 지그재그는 괜찮습니다. 좌우 ±20 cm 흔들림까지는 최적화가 지웁니다.
- 벽에 살짝 스쳐도 경로 품질에 영향 없습니다(실측).
- 두 바퀴 돌면 자동으로 첫 바퀴만 잘라 씁니다.
- 다 돌면 C 에서 Ctrl+C.

## 4) B — Ctrl+C 로 매핑 종료 (저장 + 경로 생성 자동)

B 터미널에서 Ctrl+C. 아래가 차례로 떠야 합니다.

```
recorded ... odom points, 4x.xx m -> .../complete/lap_odom.npy
map saved: .../maps/track_newmap.yaml
building global path...
```

이어서 약 170초 동안 경로 후보 3개를 만들어 가장 좋은 것을 고릅니다.
마지막 줄의 판정만 보면 됩니다.

```
  PASS  -  length 42.77 m, max |kappa| 1.46, body clearance 0.140 m, est lap 42.8 s
```

**PASS 면 그대로 진행**, `RETRY` 면 실패 항목과 복구 명령이 같이 뜹니다.
아래 "패스가 깨졌을 때" 로 갑니다.
`MAP SAVE FAILED` 또는 `PATH BUILD FAILED` 가 뜨면 화면에 찍힌 명령을 그대로 다시 칩니다.

## 5) B — 주행

```
python3 complete/race_node.py
go
```

첫 줄이 `loaded global path from .../complete/global_path.npz` 여야 합니다.

---

## Q2 (장애물 월드)

추가 매핑 없음. Q1 에서 만든 `complete/global_path.npz` 를 그대로 씁니다.
라이다 장애물 검출 + 로컬 오프셋으로만 회피합니다.

A 에서 Ctrl+C 후 H 에서 재시작 절차를 돌리고, A 에 월드만 바꿔서:

```
ros2 launch limo_car roboracer_sim.launch.py world:=/home/wj/LIMO_GAZEBO/ws_limo_humble/worlds_q2/ifac_roboracer_obstacles_1.world
```

B 는 Q1 과 똑같이:

```
python3 complete/race_node.py
go
```

장애물마다 `obstacle on path idx ...: pass left/right` 로그가 떠야 합니다.

---

## 재시도

노드만 Ctrl+C 하면 Gazebo 플러그인이 마지막 속도 명령을 물고 있어서 차가 계속 달립니다.
A, B 에서 Ctrl+C 한 뒤 H 에서:

```
docker exec limo_gazebo_humble bash -lc 'pkill -9 -f gzserver; pkill -9 -f gzclient; pkill -9 -f rviz2; pkill -9 -f race_node.py; pkill -9 -f cartographer; pkill -9 -f mapping.py'
docker restart limo_gazebo_humble
docker exec limo_gazebo_humble bash -lc 'rm -f /dev/shm/fastrtps_*'
```

그 다음 1) 과 5) 만 다시. 맵과 패스는 이미 있으므로 2)~4) 는 건너뜁니다.

## 패스가 깨졌을 때

4) 의 숫자가 이상하면 순서대로 시도합니다.

```
python3 complete/precompute_path.py --seed_smooth 0
```

지그재그가 심했다 싶으면 반대로:

```
python3 complete/precompute_path.py --seed_smooth 25
```

빨리 끝내려면(약 25초):

```
python3 complete/precompute_path.py --race_iters 1500
```

그래도 이상하면 매핑부터 다시. H 재시작 → 1) → 2) → 3) → 4).

npz 도 맵도 없으면 `race_node.py` 는 `CANNOT START` 배너를 띄우고 바로 종료합니다(크래시 아님).

## 시간 줄이기

- `python3 complete/precompute_path.py --race_iters 1500` — 44초 → 약 25초, 랩타임 +1초
- 0) 의 `xhost` 와 `docker restart` 는 시뮬 켜기 전에 미리 해둘 수 있습니다.

## 점검 포인트

- Gazebo 창 하단 real time factor 가 1.0 근처인지 (배터리면 전원 연결)
- 2) 에서 `MAPPING RUNNING` 배너가 떴는지
- 4) 에서 `recorded ... odom points` / `map saved` / `building global path...` 가 다 떴는지
- 4) 의 `length` / `max |kappa|` / `min wall clearance` 숫자
- 5) 첫 줄이 `loaded global path from ...` 인지
- `param ... != file` 경고, `odom stale` 경고가 없는지

## 실측 시간 (2026-10-16 리허설)

| 단계 | 시간 |
|---|---|
| 0) 호스트 재시작 + shm | 22 s |
| 1) 시뮬 기동 | 13 s |
| 2) mapping.py 기동 | 9 s |
| 3) teleop 한 바퀴 (0.5 m/s) | 86 s (사람이 하면 90~120 s) |
| 4) Ctrl+C → 저장 + 경로 생성(후보 3개) | 167 s |
| 5) race_node 기동 + go | 5 s |
| 합계 | **4분 36초** (준비 7분 대비 여유 2분 24초) |

## 좌표계 주의

Cartographer 는 맵 원점을 **매핑 시작 시점의 base_link 위치**에 둡니다.
기본 스폰이 `y=1.0` 이므로 맵은 world 좌표와 약 1 m 어긋나며, 이는 정상입니다.
`precompute_path.py` 가 월드 벽과 상호상관해서 오프셋을 측정하고 로그로 찍습니다.

```
map/world correlation offset = (+0.00, +0.95) m, expected (+0.00, +1.00) m
```

기대값에서 0.3 m 이상 벗어나면 `WARNING` 이 뜹니다. 그러면 기본 스폰이 아닌 곳에서
매핑을 시작했을 가능성이 높으니 매핑을 다시 하세요.
기본 설정은 `map_align=1` 입니다 — 측정한 오프셋만큼 맵을 world 좌표로 맞춥니다.
보정하지 않으면 월드 벽이 맵 자유공간을 깎아내 통로가 거의 사라집니다
(실측: 보정 전 통로폭 0.05~0.82 m, 보정 후 1.43~1.55 m, 실제 1.9 m).
**매핑은 반드시 기본 스폰 위치에서, 스폰 인자 없이 시작해야 합니다.**

## 기록 (2026-10-16 최종)

| | 랩타임 | 벽 여유 | 장애물 여유 | 접촉 |
|---|---|---|---|---|
| Q1 | 43.02 s | 0.151 m | — | 0 |
| Q2 ×4 | 45.27 s | 0.060 m | 0.003~0.006 m | **0** |

장애물 월드 8개 ×2 = 16회 중 14회 완주, **18회 전부 장애물 접촉 0**.
두 번째 맵 경로 교차 검증 8회도 접촉 0.

## 알려진 위험

- **test_e_3obs_newpos 월드만 기본 스폰에서 통과하지 못합니다.** 비결정적 실패이고,
  그 지점은 좌우 여유가 각각 −1.5 cm / +0.2 cm 로 **어느 쪽으로도 안전 통과 폭이 없습니다.**
  파라미터 15종·경로 7종·로직 수정 2건 모두 실패했습니다.
  나머지 7개 월드는 모두 접촉 0 으로 완주합니다.
- **경로 품질 편차는 후보 자동 선택으로 크게 줄었지만 남아 있습니다.** PASS 확인 필수.

자세한 근거는 [NIGHT_REPORT.md](NIGHT_REPORT.md) 참고.
