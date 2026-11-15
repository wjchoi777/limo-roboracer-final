# 밤사이 작업 2 진행 기록 (2026-11-15 밤 ~ 11-16 아침)

기준: 태그 `real-v3.2`(브랜치 `simple-ops-v1`). 이 태그와 브랜치는 건드리지 않는다.
작업 브랜치는 `real-v3.2` 에서 따로 만들고, 결과가 좋아도 `*-candidate` 태그만 붙인다.
실차 기준을 바꾸는 판단은 사용자가 아침에 한다.

사용량 한도로 멈추면 한도가 풀리는 대로 이 파일을 읽고 남은 단계부터 알아서 다시 시작한다
(사용자의 재개 지시를 기다리지 않는다 — 11-15 밤 지시).

## 브랜치 구성

| 브랜치 | 기점 | 내용 |
|---|---|---|
| `stress-v1` | `real-v3.2` | 작업 1. 시뮬 하네스 전용 오차 주입 + 병렬 하네스 + 보고서. 주행 코드 변경 0 |
| `robust-v1` | `stress-v1` | 작업 2. 스트레스 약점 개선 |
| `stuck-v1` | `stress-v1` | 작업 3. 끼임 예방 |
| `cpp-align` | `stress-v1` | 작업 5. ScanAligner C++ |
| `dyn-v2` | `stress-v1` | 작업 6. 차량형 동적 보강 |
| `raceline` | `stress-v1` | 작업 7. Q3 짧은 경로(선택) |
| `v33` | `real-v3.2` | 작업 8. 효과가 확인된 것만 합친 통합 후보 |

`stress-v1` 은 하네스와 문서만 바꾼다(주행 코드 0 줄). 뒤 작업 브랜치가 스트레스 하네스를
써야 하므로 그 위에 쌓고, 각 후보의 **주행 코드 diff 는 `real-v3.2` 기준으로** 보고서에 적는다.

## 상태

| 작업 | 상태 | 비고 |
|---|---|---|
| 0 사전 조사 | 완료 | 기준 문서 3개 읽음, 하네스·시뮬 구조 파악 |
| 1 스트레스 시험 | 진행 중 | 하네스 완성·검증, Q1 12조건 배치 실행 중 |
| 2 robust-v1 | 대기 | |
| 3 stuck-v1 | 대기 | |
| 4 반복 측정 | 대기 | |
| 5 cpp-align | 대기 | |
| 6 dyn-v2 | 대기 | |
| 7 raceline | 대기 | |
| 8 v33 통합 | 대기 | |

## 기록

### 0. 사전 조사 (완료)

- 작업 트리는 `/home/wj/LIMO_GAZEBO/ws_limo_humble`(시뮬이 도는 유일한 트리, 컨테이너 `limo_gazebo_humble` 에
  같은 경로로 마운트돼 있다). `/home/wj/limo-roboracer-final` 은 시험용 클론이라 건드리지 않았다
  (브랜치 `real-v1` 그대로).
- 병렬 하네스는 어느 브랜치에도 없다(`limo_preflight_parallel` 컨테이너는 중간고사 때의 잔재, 4일 전 종료).
  작업 1·4 의 주행 횟수(100회 이상)를 감당하려면 필요하므로 이번에 만든다.
- 정적 20종은 `real/race/sim_worlds/generated_q2/*.world`(2개 상자, 통과폭 하한 0.5 m).
  이전 배치 인자: `--mode unified --laps 3 --stall-timeout 8 --duration 420 --path-npz <1601 path.npz>`.
- 오차 주입 지점(주행 코드를 건드리지 않는 방법):
  - 라이다: Gazebo ray 플러그인의 출력을 `/scan_raw` 로 돌리고, 주입 노드가 잡음·빔 누락·주기 저하를 넣어 `/scan` 으로 낸다. AMCL 과 주행 노드가 모두 같은 오차를 본다.
  - 휠 오돔·슬립·코너 요 오차: Gazebo ackermann 플러그인의 `/tf`(odom→base_link)와 `/odom` 을 `/tf_raw`·`/odom_raw` 로 돌리고, 주입 노드가 드리프트를 누적해 `/tf`·`/odom` 으로 낸다.
  - 명령 지연: `ackermann_twist_adapter` 의 입력을 `/cmd_vel_delayed` 로 remap 하고, 주입 노드가 `/cmd_vel` 을 지연시켜 넘긴다.
  - 세 가지 모두 **모델 xacro 사본과 하네스 런치 사본**에만 적용하고 주행 코드·설정은 그대로 둔다.

### 1. 스트레스 시험 — 하네스 (완료)

| 파일 | 역할 |
|---|---|
| `real/race/sim_worlds/fault_inject.py` | 오차 주입 노드. 라이다 잡음·빔 누락·섹터 누락·주기 저하, 휠 슬립·코너 요 오차·요 바이어스·랜덤워크, 명령 지연·지터 |
| `real/race/sim_worlds/stress_sim.launch.py` | 로봇 모델 사본의 플러그인 출력을 `/scan_raw`·`/odom_raw`·`/tf_raw` 로 돌리고 주입 노드를 사이에 끼운다. 트위스트 어댑터는 `/cmd_vel_delayed` 를 듣는다 |
| `real/race/sim_worlds/stress_simctl.sh` | `SIMCTL=` 로 `run_sim.sh` 에 끼우는 기동 스크립트 |
| `real/race/sim_worlds/par_slot.sh`, `par_batch.py` | 병렬 하네스. 슬롯마다 `ROS_DOMAIN_ID`·Gazebo 포트·프로세스 그룹·로그 디렉터리가 따로다 |
| `real/race/sim_worlds/stress_report.py` | 표 생성. **위치 추정 오차를 ModelStates 기준으로 다시 계산**한다 |
| `real/race/sim_worlds/faults/*.json` | 조건 12개 |

주행 코드·설정은 한 줄도 바꾸지 않았다(`git diff real-v3.2 -- real/race/*.py real/config real/launch` 가 비어 있다).

검증:

| 확인 | 결과 |
|---|---|
| 오차 0 조건이 기준과 같은가(직렬) | 1랩 43.74 s, 접촉 0, 위치오차 평균 0.047 m — real-v3.2 Q1 1랩과 같다 |
| 주입이 실제로 들어가는가 | `o3_odom_heavy` 에서 오돔 드리프트 8~14 m·80° 누적(injector 로그), AMCL 이 흡수해 랩타임 43.85 s 유지, 위치오차 평균 0.302 m / p95 0.623 m / 요 10.4° |
| 병렬 2슬롯 | 43.99 / 43.85 s, plan_age 0.24~0.25 — 직렬과 같음 |
| 병렬 3슬롯 | 43.4~44.1 s, plan_age 0.26~0.28 — 직렬과 같음 |
| 병렬 4슬롯 | **44.3~52.4 s, plan_age 0.72~1.14 s — 오염된다.** 4슬롯은 쓰지 않는다 |

**판정: 선별은 3슬롯 병렬, 최종 판정과 타이밍은 직렬.**

`loc_err_mean_m` 을 하네스에서 다시 계산한 이유: 주행 노드의 `loc_err_*` 는 `--gt-topic /odom` 기준이라
오돔을 오염시키면 그 값이 "주입한 드리프트"를 재게 된다(위 `o3` 에서 5.8 m). ModelStates 기준으로 다시 재면 0.302 m 다.
