# 실차 1회차 확인 항목 — 스트레스 시험이 가리킨 네 가지

2026-11-16. 근거는 `real/STRESS_REPORT.md`(주행 60회, 접촉 0, 실패는 전부 "끼여서 5 s 이상 정지")다.
**런북(`real/REAL_RUNBOOK.md`)을 대체하지 않는다.** 런북 2절(처음 점검)·10절(매 회차)을 먼저 끝낸 뒤,
**첫 바닥 주행 전후에 이 네 항목을 더 한다.** 측정 전에는 `real/config/robot.yaml` 을 바꾸지 않는다.

시뮬이 측정한 한계는 아래와 같고, 이 문서는 그 한계 안에 있는지를 실차에서 확인하는 절차다.

| 순위 | 위험 | 무해 | 무너지는 값 |
|---|---|---|---|
| 1 | 명령 지연 | 0.16 s | 0.20 s 부터 붕괴, 0.25 s 완전 실패 |
| 2 | 라이다 거리 잡음 → 유령 장애물 | σ 0.04 m | σ 0.06 m 에서 정적 world 전멸 |
| 3 | 휠 오돔 드리프트 | 슬립 4% | 슬립 8% + 요 12% 에서 정적 절반 실패 |
| 4 | 스캔 주기 | 5.33 Hz | 4 Hz 에서 기동 거부 |

순서는 1 → 2 → 3 → 4 이다(1·2 는 바퀴를 띄운 채, 3·4 는 바닥에서).

### 전제 — 어느 코드를 들고 가는가

| 들고 간 것 | 1절의 지연 측정 | 1절의 지연 옵션(`cmd_latency_s`) | 4절 이후 CPU 옵션(`align.cpp`) |
|---|---|---|---|
| `real-v3.2` (태그) | **없다** | **없다** — 지연이 크면 `race.control.lookahead_gain` 을 0.3 → 0.55 로 직접 고친다 |  없다 |
| **`latency-opt-v1-candidate`** (권장) | 있다 | 있다(기본 0.0 = 꺼짐, `real-v3.2` 와 주행이 같다) | 없다 |
| `cpp-align-candidate` | 없다 | 없다 | 있다(기본 꺼짐) |

`latency-opt-v1-candidate` = `real-v3.2` + 꺼진 스위치 + 측정 도구다. 스위치가 0.0 이면
전방주시 이득이 그대로 0.30 이고(주행 보고서의 `lookahead_gain_effective` 로 확인된다),
10개 점검 스위트와 Q1 3랩을 통과했다. 자세한 근거는 브랜치 `latency-opt-v1` 의
`real/REPORT_LATENCY_OPT.md`, C++ 쪽은 브랜치 `cpp-align` 의 `real/REPORT_CPP_ALIGN.md` 다.

---

## 1. 명령 지연 측정 (바퀴 띄우고, 가장 먼저)

가장 먼저 무너지는 항목이다. **런북 2절의 처음 점검이 PASS 한 뒤**, 차를 받침대에 그대로 두고 한다.

```bash
# 컨테이너 셸에서
python3 real/diag/ackermann_test.py --stand --latency-only --yes

# Orin 부하 상태에서 한 번 더 (코어 수만큼 바쁜 프로세스를 띄운 채 같은 측정)
python3 real/diag/ackermann_test.py --stand --latency-only --latency-load $(nproc) --yes
```

0 → 0.2 m/s 스텝을 5회 반복하고, 매회 **명령 시작부터 `/odom` 속도가 0.02 m/s 를 넘기까지의 시간**을 잰다.
요약 `logs/<model>_<host>_<stamp>/ackermann_test.md` 의 **0절**에 중간값·최댓값과 판정이 찍힌다.

| 측정된 중간값(부하 측정 쪽이 큰 값을 쓴다) | 판정 | 할 일 |
|---|---|---|
| ≤ 0.15 s | 통과 | `robot.yaml` 그대로. `cmd_latency_s` 는 0.0 |
| 0.15 ~ 0.20 s | 선택 | 시뮬에서 0.16 s 는 무해했다. 켜면 정적 2종을 내주므로 Q2 를 중시하면 끈 채로 간다 — `real/REPORT_LATENCY_OPT.md` 4절 |
| 0.20 ~ 0.25 s | 지연 옵션을 켠다 | `race.control.cmd_latency_s` 에 **측정값을 적는다**(전방주시가 0.5 → 0.75 m). 정적 장애물이 약해지는 대가를 받아들인다 — `real/REPORT_LATENCY_OPT.md` 3절 |
| > 0.25 s | 켜고 속도도 내린다 | 위와 같이 적고, `limits.speed_max_mps` 를 0.8 이하로 함께 내린다. 노드가 경고를 한 줄 찍는다 |
| 5회 중 움직이지 않은 스텝이 있다 | 측정 실패 | 바퀴가 떠 있는지, `/odom` 이 오는지, 모터 드라이버 전원을 먼저 본다. 지연 판정에 쓰지 않는다 |
| 부하 측정이 무부하보다 0.05 s 이상 크다 | CPU 부족 신호 | 런북 8절을 순서대로 적용하고(카메라 없는 bringup → `exam_log:=true` → `light_stage: 3`) 다시 잰다 |

**바꿨으면 그 값으로 주행 로그를 남긴다**: 주행 시작 로그에
`command latency ... lookahead gain 0.30 -> 0.55` 한 줄이 찍히고, `race_node_real.json` 에
`cmd_latency_s`·`lookahead_gain_effective` 가 남는다. 찍히지 않으면 옵션이 켜지지 않은 것이다.

---

## 2. 스캔 주기 확인 (바퀴 띄운 채 이어서)

`race.selfcheck.scan_min_hz = 5.0` 이라 **5 Hz 밑이면 주행 노드가 아예 출발하지 않는다**(안전한 실패).

```bash
timeout 20 ros2 topic hz /scan
# 부하 상태에서 한 번 더: 주행 중 다른 셸에서
bash real/diag/jetson_load.sh ~/load.csv 60 2
```

| 보이는 값 | 판정 | 할 일 |
|---|---|---|
| ≥ 7 Hz | 통과 | 그대로 |
| 5 ~ 7 Hz | 주의 | 주행은 된다(5.33 Hz 에서 3랩 정상, 1랩만 +2 s). 런북 8절 1~3단계로 CPU 를 먼저 비운다 |
| < 5 Hz | 실패 | 출발하지 못한다. 라이다 USB·전원과 bringup 을 보고, CPU 때문이면 런북 8절. 그래도 안 되면 `scan_min_hz` 를 내리지 말고 **왜 떨어지는지**를 고친다 |

주행 뒤에는 `race_node_real.json` 의 `scan_hz`(시뮬 참고값 7.8)와 `scan_cb_overruns`(0 이어야 한다)를 확인한다.

---

## 3. 빈 트랙 30초 유령 장애물 확인 (바닥, 장애물 없이)

거리 잡음은 **없는 장애물**을 만들고, 그것이 계획을 막아 끼임으로 이어진다(2순위 위험).
장애물 검출은 `go` 뒤에만 돌기 때문에, **속도 상한을 0.1 m/s 로 묶고 30 초 기어가게 해서** 본다(약 3 m).

```bash
# 트랙에 장애물을 두지 않은 상태로
ros2 launch real/launch/race.launch.py speed_cap:=0.1 timeout:=60
# 다른 셸에서
ros2 topic pub --once /race/go std_msgs/Bool "{data: true}"
# 30 초 뒤
ros2 topic pub --once /race/estop std_msgs/Bool "{data: true}"
```

| 보는 값 | 통과 | 실패일 때 |
|---|---|---|
| 주행 로그의 `static tracks N (nearest ...)` 줄 | **한 줄도 없다** | 유령이 보인다. 라이다 창·반사체·유리벽을 먼저 치운다 |
| `race_node_real.json` 의 `tracks_seen` | **0** | 0 이 아니면 아래 순서로 하나씩 |
| `ghost_avoid_events` | **0** | 1 이상이면 유령이 회피까지 유발했다 — 반드시 잡고 넘어간다 |

실패 시 순서(하나씩, 매번 다시 30 초 측정):
1. 라이다 표면·고정 상태와 반사체(유리·금속·검은 천) 제거. **대부분 여기서 끝난다.**
2. `race.obs2.cluster_min_points` 4 → 6.
3. `race.obs2.confirm_frames` 3 → 4.
4. 그래도 남으면 라이다 자체를 의심한다(σ 0.06 m 급이면 정적 world 가 전멸한다). 교체 전까지 Q2 기대치를 낮춘다.

2·3 을 올리면 진짜 장애물의 검출도 그만큼 늦어진다. 유령이 0 이면 **올리지 않는다.**

---

## 4. 1랩 뒤 위치 오차·정렬 품질 확인 (바닥, 빈 트랙 1랩)

오돔 드리프트는 벽을 지우지 못하게 만들고, 그 벽 조각이 다시 유령 장애물이 된다(3순위 위험).
항목 3 에 이어서 **같은 빈 트랙을 1랩** 돈다. 출발선 바닥에 마크를 먼저 붙인다.

```bash
ros2 launch real/launch/race.launch.py timeout:=180
ros2 topic pub --once /race/go std_msgs/Bool "{data: true}"
# 1랩 뒤
ros2 topic pub --once /race/estop std_msgs/Bool "{data: true}"
```

판정은 `logs/run_*/race_node_real.json`(요약은 같은 폴더의 `.md`)으로 한다.
실차에서 `loc_err_*` 는 `/odom` 기준이라 참값이 아니다 — **마크·정렬·재시드**로 본다.

| 보는 값 | 통과 | 실패일 때 |
|---|---|---|
| 1랩 뒤 차체가 마크에서 벗어난 거리(줄자) | < 0.3 m | 1-C 보정(바퀴 반경·휠베이스)이 틀렸다. `python3 real/diag/quick_calib.py --floor` 를 다시 하고 `vehicle.wheelbase_m`·`track_m` 을 맞춘다 |
| `align.applied_frac` | ≤ 0.35 (시뮬 깨끗한 주행 0.17~0.21) | 매 프레임 보정이 들어간다 = 자세가 계속 밀린다. 위와 같이 보정부터 다시 |
| `align.quality_mean` | ≤ 0.25 (시뮬 0.155~0.168) | 같음. 벽이 깨끗하게 지워지지 않는다는 뜻이다 |
| `reseed_events` | 0 (1회는 허용) | 시뮬에서도 1회는 나온다(그 랩이 +2 s 느려진다). **2회 이상**이면 맵·출발 자세·라이다 최대거리(8 m)를 본다 |
| `plan_age_max` | < 0.8 s | 런북 8절 |
| `max_stop_s` | < 1.0 s (시뮬 0.2~0.9) | 5 s 를 넘으면 규칙상 실패다. 로그에서 멈춘 이유(`stop reasons`)를 먼저 읽는다 |
| 접촉 | 0 | 접촉이 있으면 즉시 멈추고 속도를 내린다. 시뮬 60회에서 접촉은 0이었다 |

---

## 5. 네 항목이 끝난 뒤

| 결과 | 들고 갈 설정 |
|---|---|
| 1~4 전부 통과 | `robot.yaml` 그대로. 지연 옵션은 꺼진 채로 둔다 |
| 1 만 실패(지연 > 0.15 s) | `cmd_latency_s` 에 측정값(`real-v3.2` 를 들고 갔다면 `lookahead_gain: 0.55`). 정적 장애물에서 손해를 본다는 것을 알고 간다 |
| 3 또는 4 실패 | **Q2(정적 장애물) 를 먼저 포기하지 말고 하드웨어부터 고친다.** 잡음·드리프트는 설정으로 덮을 수 없다는 것이 시뮬 측정 결과다 |
| 2 실패(스캔 주기) | 출발 자체가 막힌다. CPU → 라이다 순서로 본다. CPU 라면 `cpp-align-candidate` 의 `align.cpp: 1` 이 랩타임을 깎지 않는 유일한 수단이다 |

측정값은 그날 `real/REAL_RUNBOOK.md` 10절 기록과 함께 남긴다.
