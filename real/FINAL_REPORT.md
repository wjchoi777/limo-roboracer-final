# 실차 완성본 보고서 — LIMO PRO, Roboracer 기말

2026-11-14/15. 완성본 태그는 10절에 적는다. 기준 계보: `real-v1` → `real-v2.2` → **`real-v2.3`**(운영 수정)
→ **`real-v2.4`**(frenet 옵션 통합) → **`real-v3`**(차량형 동적 대응). 각 단계의 상세는
`REAL_V1.md`, `IMPROVEMENT_PLAN.md`, `REAL_V2_3.md`, `REAL_V2_4.md`, `race/REPORT_PLANNER_V1.md`,
`race/REPORT_DYN_V1.md` 에 있고 이 문서는 전체 구성·설정 근거·성능표·약점·실차 확인 순서만 담는다.

## 1. 전체 구성

```
로봇(Jetson Orin Nano, arm64)                      노트북
  docker run (docker/run_robot.sh)                   ssh
   └ ROS 2 Humble + 공용 LIMO 드라이버(무패치)         └ session.sh  : 노드를 로봇 안에 분리 실행(tmux 또는 setsid)
   └ real/race/mapping_real.py   맵                   └ racectl.py  : /race/go, /race/estop, /race/state
   └ real/race/precompute_real.py 전역 경로            └ set_initialpose.py : 재위치 추정
   └ real/race/localization/launch_amcl.py AMCL
   └ real/race/race_node_real.py  주행
        scan 스레드: 정렬 → 클러스터 → 추적 → 플래너(offset | frenet) → PlanSnapshot
        제어 스레드 30 Hz: 순수추종 + 속도 결정 + 복귀(rejoin) + 최종 명령 궤적 가드 + estop
```

- **플래너 2종**: `offset`(real-v1 계보, 고정 램프 오프셋)과 `frenet`(planner-v1.1, 차 상태에서 출발하는 5차 천이 샘플링).
  출력 표현(경로 인덱스별 오프셋·속도 cap)이 같아 안전 장치는 공통이다.
- **안전 장치(플래너 무관)**: 최종 명령 궤적 가드, `plan_age` slow/stop, scan·TF 신선도, estop 토글, SIGTERM 0 발행,
  NaN 차단, 후진 금지(모든 모드), 정지 상태 재seed, 복귀 포기 후 경로 추종 반환.
- **운영**: Wi-Fi 가 끊겨도 노드는 로봇 안에서 계속 돈다(`session.sh`). 재접속 후 `racectl.py` 로 go/estop/상태.

## 2. 작업 1~4 에서 바뀐 것

| 단계 | 핵심 | 근거 문서 |
|---|---|---|
| real-v2.3 → **real-v2.4** | planner-v1.1(frenet)을 **옵션으로** 병합, 플래너 선택 3단(`--planner` > `race.modes.<mode>.planner` > `race.obs2.planner`), d37ddc7 되돌림, 시뮬 하네스 손잡이 | `REAL_V2_4.md` |
| real-v2.4 → **real-v3** | 차량형 동적(다른 차) 대응 4건: 복귀 탐색 교착 해소(커서+지평 12 s), 벽 끼임 creep, 복귀 포기 후 경로 추종 반환, 정지 중 AMCL 재seed. 시험 하네스에 상대차·랩별 재배치 추가 | `race/REPORT_DYN_V1.md` |

**플래너 자체는 두 가지 그대로다.** real-v3 에서 바뀐 것은 거의 전부 *복귀·정지 회복* 경로이고, 이 경로는
offset·frenet 공통이다. 그래서 두 플래너 모두 동적 성적이 올랐다(3절).

### 2a. real-v3 에서 새로 생긴 동작 (실차에서 보게 될 로그)

| 동작 | 조건 | 로그 / 계측 |
|---|---|---|
| 복귀 탐색 재개 | 매 틱 8 ms 예산이 끊기면 **다음 후보부터** 이어서 탐색(정지 자세에서 같은 후보만 반복하던 교착 해소) | `rejoin_cursor_resumes` |
| 벽 끼임 creep | 벽 여유 < 0.06 m 로 2 s 이상 막히면 벽 여유 0 후보를 0.15 m/s 로 허용 | `wall_creep_events`, `rejoin wedged ...` |
| 복귀 포기 | 3 s 동안 목표가 없고 정상 플랜이 열려 있으면 경로 추종으로 반환(최종 명령 가드는 유지), 2 s 재발 억제 | `rejoin_giveups`, `handing back to path following` |
| 정지 중 재seed | 정지 상태에서 `localization_untrusted` 가 2 s 이상이면 마지막 신뢰 자세로 `/initialpose` 1회(3 s 간격, 최대 20회) | `reseed_events`, `re-seeded AMCL ...` |

규칙과의 관계: **벽 접촉은 계속 달리면 유효하고, 5 s 이상 정지는 Fully Autonomous 실패**다. 위 네 가지는 모두
"정지를 영구화하지 않는다"를 벽 여유·속도보다 우선한 결과이며, 각각 시뮬에서 재현된 교착으로부터 나왔다.

## 3. 모드별 기본 설정과 근거

(검증 배치 결과로 채운다 — 4절 성능표와 같은 코드)

## 4b. 젯슨(Orin Nano) 계산량 — 측정과 예상

### 측정 1: 프로세스별 CPU (x86 16코어, 정적 world q2 주행 중, `real/diag/jetson_load.sh`)

| 프로세스 | 평균 % | p95 % | 최대 % | RSS |
|---|---|---|---|---|
| **race_node_real.py** | **100.7** | **107.5** | 111.0 | 99 MB |
| gzserver(시뮬 전용) | 21.4 | 23.0 | 24.0 | 414 MB |
| sim_groundtruth.py(시뮬 전용) | 14.5 | 15.5 | 15.5 | 61 MB |
| amcl | 6.5 | 7.0 | 7.5 | 36 MB |
| ackermann_twist_adapter.py(시뮬 전용) | 6.3 | 7.0 | 7.5 | 56 MB |
| robot_state_publisher | 1.8 | 2.0 | 2.5 | 29 MB |
| map_server, lifecycle_manager | 0.9+0.9 | | | 63 MB |
| 합계 | 152.2 | 163.0 | 166.5 | |

실차에서 도는 것은 `race_node_real.py`(100%) + `amcl`(6.5%) + `robot_state_publisher`(2%) + **수업 bringup**(드라이버·라이다·카메라, 미측정)이다.
**레이스 노드 혼자 x86 코어 하나를 꽉 채운다**는 것이 핵심이다.

### 측정 2: 그 1코어가 어디로 가는가 (주행 CSV + `logs/tmp/final/scan_bench.py`)

| 구간 | 평균 | p95 | 비고 |
|---|---|---|---|
| scan 콜백 전체 | 78.9~92.6 ms | 112~152 ms | 10 Hz 스캔이므로 0.79~0.93 코어 |
| └ `ScanAligner.align` | **45.1 ms** | | 장애물과 무관한 **고정 비용**. 비용은 점 수가 아니라 **자세 격자 크기**(점 200→80 은 45.1→42.6 ms, fine_steps 3→1 은 24.6 ms, 거친 격자 0.07/0.0436 은 34.9 ms) |
| └ 벽 거리장 조회(720점) | 0.04 ms | | 무시 가능 |
| └ 클러스터+추적 | 0~14 ms | | 장애물이 있을 때만 |
| └ 플래너 `plan()` | 0.1 ms(Q1) / 4.0~8.7 ms(정적·동적) | 15~37 ms | **플래너는 병목이 아니다** |
| └ 나머지(스냅샷·시각화 발행 등) | 약 25~35 ms | | 4c절 프로파일에서 분해 |
| 제어 틱 주기 | 33.4 ms | 52~57 ms | 30 Hz 유지, GIL 을 scan 스레드와 공유 |

### 예상: Orin Nano 6코어, 코어당 x86 대비 3~5배 느림

Python/numpy 단일 스레드는 코어 하나를 넘길 수 없다. 따라서 **코어 수(6)는 도움이 안 되고 코어 속도만 문제**다.

| 항목 | x86 측정 | Orin 예상(×3) | Orin 예상(×5) |
|---|---|---|---|
| scan 콜백 1회 | 79~93 ms | 240~280 ms | 400~465 ms |
| 처리 가능한 스캔 주기 | 10 Hz | **3.6~4.2 Hz** | **2.2~2.5 Hz** |
| `plan_age` 전형값 | 0.3~0.5 s | 0.6~0.9 s | 1.0~1.5 s |
| `plan_age` 한계(`stop_after_s` 1.5 s) | 여유 | 간헐 접근 | **상시 접근 → `plan_stale` 정지** |
| 경량화 1단계 적용 시 scan | 56 ms | 170~200 ms | 280~330 ms |
| 경량화 1+2+3 적용 시 scan(추정) | 35~40 ms | 110~130 ms | 180~210 ms |

`--plan-slowdown 5` 실험(`REAL_V2_4.md` 3절)에서 `plan_age_max` 1.37~1.75 s, `plan_stale` 6~40행이 나온 것이
위 ×5 예상과 일치한다. **즉 Jetson 에서는 경량화 없이는 `plan_stale` 정지가 반복될 가능성이 높다.**

### 경량화 순서 (CPU 가 모자랄 때만, 기본값 아님)

`python3 real/diag/make_light_config.py --stage N measured_PRO.yaml light_PRO.yaml` 로 사본을 만든다.
**기본 설정은 성능을 위해 그대로 둔다. 각 단계는 랩타임·여유를 대가로 내주므로, `jetson_load.sh` 로 부족이 확인된 뒤에만
가장 낮은 단계부터 적용하고 적용 후 랩타임을 다시 잰다.**

| 단계 | 내용 | 측정된 이득 | 대가 |
|---|---|---|---|
| 0 | 카메라 없는 bringup 사본(`real/diag/cam_check.sh` 로 먼저 확인) | 카메라 노드 CPU 전량 | 없음(우리가 카메라를 쓰지 않음) |
| 1 | 정렬 격자: `fine_steps` 3→2, 거친 격자 0.05→0.07 m, 0.0291→0.0436 rad | **scan 45.1→22.7 ms**(콜백 79→56 ms) | 정렬 해상도 약 2배 거칠어짐 → 장애물 위치 오차 1~2 cm |
| 2 | 탐지 범위 4.0→3.0 m, 셀 0.05→0.07 m, 클러스터 최소점 3→4 | 클러스터·추적 비용 감소(장애물 있을 때 ~14 ms 중 절반) | 먼 장애물을 늦게 봄 → 회피 램프 여유 감소 |
| 3 | `check_stride` 1→2, 롤아웃 후보 4→2, 제어 20 Hz | 플래너·가드 비용 절반, 제어 틱 1/3 감소 | 여유 2~3 cm 낙관, 조향 갱신이 느려짐 |

### C++ 로 옮길 가치가 있는 후보 (우선순위, **구현하지 않음**)

| # | 대상 | 근거 | 예상 이득 | 난이도 |
|---|---|---|---|---|
| 1 | `ScanAligner.align`(obstacles.py) | 고정 45.1 ms = scan 콜백의 56%, 장애물이 없어도 든다. 순수 수치 격자 탐색(ROS 의존 없음) | scan 콜백 −40 ms(젯슨 환산 −120~200 ms) | 중 — 입출력이 배열 하나와 (dx,dy,dyaw,quality) |
| 2 | 시각화 발행(`publish_local`: 경로 ~111개 PoseStamped + Marker 를 매 스캔) | 4c절 프로파일로 확인. **C++ 이전보다 먼저 "발행 주기를 2 Hz 로 낮추기"가 공짜** | 추정 −5~15 ms | 하 — Python 쪽 변경으로 충분 |
| 3 | `TrajectoryChecker.clearances`/`rollout_fast` | 장애물이 있을 때 plan·가드 비용의 대부분, footprint 루프 | 정적 world 에서 −10~20 ms | 중 |
| 4 | `cluster_points` + `Tracker.step` | 장애물 있을 때 ~14 ms | −7~10 ms | 하 |
| 5 | `WallField.clearance` | 이미 0.04 ms, numpy 로 충분 | 없음 | — |

순서의 뜻: **1번 하나로 젯슨 여유가 대부분 생긴다.** 2번은 C++ 이 아니라 Python 수정으로 먼저 해볼 것.

## 5. 알려진 약점

| # | 약점 | 측정 근거 | 실차에서의 대처 |
|---|---|---|---|
| 1 | **정적 20종을 전부 넘지 못한다.** frenet 12~14/20, offset 7~10/20 수준이고, 같은 코드의 통과 수 편차가 ±2~3 이다 | `REPORT_PLANNER_V1.md` 11절, `REAL_V2_4.md` 4e절, 본 문서 4절 | 규칙 하한(간격 1 m·통과폭 0.5 m) 배치에서 반복 정지가 나면 속도 한 단계 내리고(3-B), 플래너를 바꿔 한 번 더(3-D) |
| 2 | **007·016·018·020 은 세 번의 배치에서 모두 실패**했다(접촉은 0, 전부 "멈춘다") | 같은 world 반복 측정 | 시험 배치가 그와 비슷하면(좁은 지그재그) `--speed-cap` 0.5 로 시작 |
| 3 | frenet 의 계획이 offset 보다 느리다(`plan_age` 2~4배, x86 정상 속도에서도 1.3~1.8 s 까지) | `REAL_V2_4.md` 3절, 4e절 | 실차 첫 랩에서 `plan_age_max` 확인, 1.2 s 넘으면 `check_stride` 2 (런북 3-D). 예산·beam 축소는 **역효과**(측정) |
| 4 | 동적 중 **앞차가 우리보다 빠른데 뒤에서 들어오는 경우**는 막을 수 없다(후방 추돌) | d3 오염 전 측정에서 접촉 1건(상대차 0.95 m/s 대 우리 상한 0.8) | 규칙상 들어온 쪽 경고. 같은 차종 1:1 에서는 발생 조건이 아니다 |
| 5 | 사람이 상자를 들고 **가로지르는**(cross) 패턴은 여전히 미해결이다 | `REPORT_PLANNER_V1.md` 9b·9d절 | 그 패턴이 시험에 나오면 `--speed-cap` 0.3~0.5, 플래너는 기본값 유지 |
| 6 | `reseed`·`creep`·`giveup` 은 **실차에서 한 번도 돌려보지 않았다**(시뮬 전용 검증) | 본 문서 4절 | 4-A 에서 로그 키 3개가 0 인지 먼저 확인하고, 4-B 에서 올라가는지 본다 |
| 7 | Jetson 실측이 없다. 모든 계산 시간은 x86 과 `--plan-slowdown 5` 흉내다 | `REAL_V2_4.md` 3절 | 1회차에 장애물 없는 1랩으로 `plan_ms_max`·`plan_age_max` 를 먼저 찍는다 |
| 8 | 시뮬 하네스에 **이동체 누수 버그**가 있었다(2026-11-14 수정). 그 이전 세션의 동적 측정(cross/follow/shuttle 포함)은 신뢰할 수 없다 | `REPORT_DYN_V1.md` 4절 | 과거 동적 수치를 근거로 쓰지 않는다 |

## 6. 실차에서 확인할 것 (우선순위)

1. **정지·방향·모드**(1-C): 바퀴를 띄우고 0 명령이 멎는지, x+ 전진·z+ 좌회전인지, Ackermann 인지. 이게 아니면 아무것도 하지 않는다.
2. **킬 스위치와 estop**(2-E): 리모컨 모드 전환 정지, `racectl.py estop` → 0 명령 → `release` 후 미출발 → `go` 재출발.
3. **계산 시간**(4-A 또는 2-A): 장애물 없는 1랩에서 `plan_ms_max`(frenet 은 장애물 없으면 ≈0, 상자 1개에서 < 50 ms), `plan_age_max` < 1.0 s.
4. **AMCL 안정성**: 주행 중 `/amcl_pose` 공분산, `align q`, 그리고 **정지했을 때 공분산이 커지는지**(시뮬에서 상대차 옆 정지 시 발산했다). 커지면 `reseed_events` 가 올라가며 회복되는지 본다.
5. **Q1 3랩**(2-B): 이탈 0, 정지 4.5 s 초과 0, 랩타임 편차.
6. **Q2 정적 2개**(3-B): 규칙 하한 배치에서 무접촉 2회 연속. 실패하면 3-D 로 플래너 교체 한 번.
7. **앞차 추종**(4-B): 5 s 이상 정지 0, 무접촉, 앞사람이 멈췄다 갈 때 따라서 멈췄다 가는지.
8. **본선 1:1**(4-C): 10랩 또는 심판 종료까지 큰 충돌 없이.
