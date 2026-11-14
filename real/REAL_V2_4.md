# real-v2.4 — real-v2.3 대비 변경 요약

2026-11-14. 브랜치 `real-v2-work`, 태그 `real-v2.4`. 기준은 `real-v2.3`(offset 플래너) 그대로이고, `planner-v1.1`
의 Frenet 플래너를 **옵션으로** 합쳤다. **이 태그의 기본 플래너는 모든 모드에서 offset 이다.**
`real-v2.4` 는 완성본(`real-v3`)이 실패할 때의 안전한 대체 기준이다.

## 1. 항목별 변경

| # | 항목 | 코드 | 테스트 | 커밋 |
|---|---|---|---|---|
| 1 | `planner-v1.1` 병합 | `frenet_planner.py`(신규 925행), `race_node_real.py`(frenet 일 때 확정 트랙을 `dynamic_tracks` 로 전달), `race.obs2.frenet` 블록(세 config), `replay_plan.py`, `batch_run.py --extra` | `test_planner_v1.py` 32건이 `run_checks.sh` 에 들어감 | 975b7af(merge) |
| 2 | 플래너 선택 경로 3단 | `race_node_real.py`: `--planner offset\|frenet` > `race.modes.<mode>.planner` > `race.obs2.planner` | `NodeSelection` 3건 추가(모드 키 우선, 다른 모드 불변, CLI 가 둘보다 우선) | 3636528 |
| 3 | 동적 게이트 중심 패딩(d37ddc7) 되돌림 | `frenet_planner.py`: 예측 위치의 경로 투영 거리 필터(`along < 0.3 + r`) 복원 | 기존 `DynamicGates`·`SweepMemory` 테스트 유지 | 0406ca0 |
| 4 | 시뮬 하네스 손잡이 | `run_sim.sh`: `MOVER_SCRIPT`, `MOVER_ARGS`, `MOVER_DURATION`, `RACE_TIMEOUT`(기존 고정값 700 s → 10랩 주행 가능). `test_session_detach.sh`: `RACE_EXTRA` | `bash -n` | 3636528 |

real-v2.3 의 운영 기능(워크스페이스 탐색, `--manual-mode-confirmed`, `session.sh`·`racectl.py`, estop 토글,
`set_initialpose.py`)은 코드가 바뀌지 않았고, frenet 모드에서 동작하는 것을 3절에서 확인했다.

## 2. d37ddc7 되돌림 근거

`d37ddc7`(동적 게이트를 예측 중심 ± 반지름으로 패딩)은 shuttle 패턴을 고치려고 넣었고 **고치지 못했다**
(`REPORT_PLANNER_V1.md` 9d절, 여전히 접촉). 그 커밋은 동시에 "예측 위치의 경로 투영 거리가 0.3 m + r 보다
멀면 게이트를 만들지 않는다"는 필터를 없앴다. 정지한 상자도 KF 잔차 속도로 동적 목록에 들어가므로
(정적 world 에서 `dynamic_treated_static` 5~111회), 이 필터가 없으면 **코리더 밖 예측 위치가 게이트를 열어**
정적 world 를 막는다.

| world | dea3363 (d37ddc7 포함) | 되돌린 뒤 |
|---|---|---|
| 003 | 0랩, 정지 7.82 s | **통과**, 정지 0.30 s |
| 006 | 2랩, 정지 7.74 s | **통과**, 정지 0.18 s |
| 012 | 2랩, 정지 7.79 s | **통과**, 정지 0.36 s |

증거 `logs/tmp/t2probe_00..02`. 3종 모두 뒤집혔으므로 되돌림을 채택했다.

## 3. Jetson 계산 예산 — 측정으로 결론을 바꿈

`REPORT_PLANNER_V1.md` 10절의 권고(`budget_ms 35, beam 2, rollout_candidates 1`)는 **틀렸다**.
x86 `--plan-slowdown 5`(Jetson 흉내), world 010·017, q2 3랩, 같은 경로·같은 판정으로 네 가지를 측정했다.

| 설정 | world 010 plan_ms_max / plan_age_max / `plan_stale` 행 | world 017 | 판정 |
|---|---|---|---|
| **A 기본**(예산 45, beam 3, 게이트 3, 롤아웃 2, stride 1) | 309 ms / 1.64 s / 38 | 196 ms / 1.37 s / 6 | 3랩 통과 |
| B 예산 30, beam 2, 게이트 2, 롤아웃 1 | 300 ms / 1.72 s / 40 | 374 ms / 1.75 s / 37 | 통과하지만 **최악** |
| C 롤아웃 1 + `check_stride 2` | 276 ms / **1.54 s** / **11** | 241 ms / 1.36 s / 7 | 통과, 최선 |
| D 롤아웃 1 만 | 331 ms / 1.73 s / **69** | - | 통과하지만 나쁨 |

- 탐색을 좁히면(B·D) **오히려 느려진다**: 1차 탐색이 실패하면 완화 사다리(stage1·stage2·creep)와
  `hold_current` 재시도가 더 돌기 때문이다. B 의 `budget_exhausted` 159회·`no_feasible_plan` 177회가 그 증거다.
- C 의 이득은 롤아웃이 아니라 **`check_stride`** 에서 나온다(D 가 롤아웃만 줄였고 더 나빴다). 즉 비용의 주범은
  경로 점마다 하는 footprint 검사다.
- **결정: 기본 설정은 A 그대로 둔다.** `check_stride 2` 는 각진 통과에서 여유를 2~3 cm 낙관하게 만드는
  안전 손잡이이므로 기본값으로 올리지 않고, **실차에서 `plan_age_max` > 1.2 s 또는 `plan_stale` 반복이 보일 때만**
  런북 3-D 절차로 2 로 올리고 `--speed-cap` 을 한 단계 내린다. A 는 ×5 에서도 여섯 번 모두 3랩 무접촉 통과했다.
- 남는 사실: x86 정상 속도에서도 `plan_age_max` 가 1.3~1.8 s 까지 간다(`stop_after_s` 1.5 s). frenet 은
  offset(0.3~0.6 s)보다 계획이 늦다. 실차 첫 확인 항목이다.

## 4. 검증 (같은 코드 0406ca0, 배치 중 코드 변경 없음)

### 4a. 순수 검사
`bash real/race/tools/run_checks.sh`: 7 스위트 PASS(`test_planner_v1` 32건, 안전 122건 포함), compileall,
`bash -n`(real-v2.3 스크립트 전부 + run_sim), `git diff --check`. 로그 `logs/tmp/final/checks_v24a`.

### 4b. Q1 3랩 — 두 플래너 각각
| 실행 | 결과 | 랩타임 s | 이탈 | plan_ms_max | plan_age_max |
|---|---|---|---|---|---|
| `t2_q1_offset` (`--planner offset`) | **통과** 3랩, 접촉 0, 정지 0.32 s | 44.18 / 43.40 / 43.43 = **131.01** | 0 | 1.1 ms | 0.40 s |
| `t2_q1_frenet` (`--planner frenet`) | **통과** 3랩, 접촉 0, 정지 0.36 s | 44.13 / 43.44 / 43.52 = **131.09** | 0 | 1.2 ms | 0.33 s |

기준 real-v2.3 의 130.89 s 와 같다(차이 0.1~0.2 s).

### 4c. 정적 3종 — 두 플래너 각각
| world | offset | frenet |
|---|---|---|
| 004 | **통과** 3랩, 정지 0.22 s, plan_ms 56 ms | **통과** 3랩, 정지 0.28 s, plan_ms 43 ms |
| 015 | **통과** 3랩, 정지 0.32 s, plan_ms 80 ms | **통과** 3랩, 정지 2.14 s, plan_ms 45 ms, plan_age 1.75 s |
| 017 | **통과** 3랩, 정지 0.40 s, plan_ms 76 ms | **통과** 3랩, 정지 0.26 s, plan_ms 39 ms |

접촉 0, 6/6 통과. 병합이 offset 경로를 건드리지 않았음을 확인한다.

### 4d. real-v2.3 운영 기능이 frenet 에서도 동작하는지 (`test_session_detach.sh`, `RACE_EXTRA="--planner frenet"`)
`logs/tmp/t2_detach_frenet`: **11/11 PASS**. `set_initialpose.py` 재seed 2건, 런처 셸 `kill -9` 뒤 노드 생존,
`racectl go` → `state=run`, `racectl estop` → 0 명령·출발 해제, release 뒤 미출발, 두 번째 go 로 재출발,
1랩 자력 종료, 보고서 1랩, 마지막 명령 (0, 0). 세션 로그에 `--planner frenet` 이 그대로 들어갔다.

### 4e. 정적 20종 — real-v2.4 코드(0406ca0), `--planner frenet`

조건은 `REPORT_PLANNER_V1.md` 11절과 같다(q2, 3랩, `--stall-timeout 8 --duration 420`, 1601 경로, 100 Hz /clock,
`sim_groundtruth.py` 판정). 증거 `logs/tmp/t2_frenet_00..19`, 표 `logs/tmp/final/static20_frenet_v24.csv`.

| seed | 판정 | 랩 | 최대 정지 | 접촉 | 랩타임 s | plan_ms_max | plan_age_max |
|---|---|---|---|---|---|---|---|
| 001 | **통과** | 3랩 | 1.14 s | no | 57.4 / 57.3 / 59.1 | 46 | 0.47 |
| 002 | **통과** | 3랩 | 0.42 s | no | 60.3 / 57.4 / 60.7 | 46 | 0.81 |
| 003 | **통과** | 3랩 | 0.28 s | no | 57.4 / 54.9 / 54.3 | 40 | 0.45 |
| 004 | **통과** | 3랩 | 0.28 s | no | 54.0 / 54.6 / 53.8 | 38 | 0.30 |
| 005 | **통과** | 3랩 | 0.20 s | no | 54.4 / 53.4 / 54.1 | 38 | 0.29 |
| 006 | **통과** | 3랩 | 0.18 s | no | 54.5 / 54.9 / 54.6 | 45 | 0.43 |
| 007 | fail | 2랩 | 7.80 s | no | 60.0 / 59.5 | 55 | 1.24 |
| 008 | **통과** | 3랩 | 0.32 s | no | 57.3 / 57.7 / 59.7 | 52 | 0.76 |
| 009 | **통과** | 3랩 | 0.32 s | no | 59.0 / 55.6 / 63.8 | 60 | 0.94 |
| 010 | fail | 0랩 | 7.84 s | no | - | 55 | 1.33 |
| 011 | **통과** | 3랩 | 0.28 s | no | 62.2 / 63.6 / 63.2 | 45 | 0.39 |
| 012 | **통과** | 3랩 | 0.32 s | no | 58.2 / 61.0 / 57.6 | 49 | 0.66 |
| 013 | fail | 0랩 | 7.88 s | no | - | 48 | 1.27 |
| 014 | **통과** | 3랩 | 0.36 s | no | 59.0 / 57.9 / 56.6 | 55 | 0.73 |
| 015 | **통과** | 3랩 | 0.30 s | no | 54.2 / 54.3 / 54.2 | 63 | 0.43 |
| 016 | fail | 0랩 | 7.76 s | no | - | 53 | 1.21 |
| 017 | **통과** | 3랩 | 0.30 s | no | 55.0 / 54.0 / 60.4 | 46 | 0.88 |
| 018 | fail | 0랩 | 7.80 s | no | - | 58 | 1.15 |
| 019 | fail | 0랩 | 7.80 s | no | - | 69 | 0.85 |
| 020 | fail | 1랩 | 7.78 s | no | 64.5 | 54 | 1.27 |

| 집계 | offset(pv2) | frenet dea3363 | **frenet real-v2.4** |
|---|---|---|---|
| 통과 | 7 / 20 | 12 / 20 | **13 / 20** |
| 정지 4.5 s 초과 | 13 | 8 | 7 |
| 접촉 | 0 | 0 | **0** |

- 되돌림으로 겨냥한 003·006·012 는 세 번 다 통과로 바뀌었다(2절, 11절). 대신 010·013·019 가 이번에 실패했다
  (dea3363 에서는 통과). **같은 코드의 통과 수 편차는 ±2~3 이다**(offset 도 10/20 ↔ 7/20 이었다). 따라서
  frenet 의 실력은 "20종 중 12~14, 접촉 0", offset 은 "7~10, 접촉 0" 으로 읽어야 하고, 단일 배치의 ±1 차이로
  코드 우열을 판단하지 않는다.
- 계속 실패하는 world: **007·016·018·020**(세 번의 배치에서 모두 실패). 원인 분류는 11b절 A(보류 → rejoin 표류)와
  D(게이트 후보 없음)다. 실차 전환 조건이 아니라 다음 작업 대상이다.
- `plan_age_max` 는 실패 world 에서 1.15~1.33 s 로 `stop_after_s` 1.5 s 에 근접한다(통과 world 는 0.3~0.9 s).
  계획이 늦는 것과 실패가 같이 간다.

## 5. 알려진 약점 (real-v2.4 시점)

1. frenet 정적 20종 12~14/20. 007·016·018·020 는 재현되는 실패다. offset 은 7~10/20.
2. frenet 의 `plan_age` 가 offset 의 2~4배다. Jetson 에서 `plan_stale` 이 반복되면 런북 3-D 의 `check_stride 2`.
3. 동적 장애물은 미해결이다(`REPORT_PLANNER_V1.md` 9b·9d: cross 스톨, shuttle 접촉). **사람이 상자를 들고
   가로지르는 패턴에서는 frenet 을 쓰지 않는다.** 차량형 동적은 작업 3(`dyn-v1`)에서 측정·개선한다.
4. 접촉은 모든 정적 측정에서 0 이다. frenet·offset 의 실패 양상은 "멈춘다"이고 "박는다"가 아니다.
