# real-v3.3 — 꺼진 두 스위치를 합치고, 꺼진 상태가 `real-v3.2` 와 같은지 확인했다

2026-11-16. `real-v3.2`(= 브랜치 `simple-ops-v1`, 커밋 `0cc694d`) 위에 브랜치 `real-v3.3-work` 를 만들고
세션 3 의 두 후보 태그를 합쳤다. **`stuck-v1`·`robust-v1` 은 넣지 않았다**(`real/SESSION3_PROGRESS.md` 1·5절:
`stuck-v1` 은 직렬 20종에서 이기지 못했고, `robust-v1` 의 효과는 지연 스위치로 들어왔다).

| 합친 것 | 태그 | 주는 것 | 기본값 |
|---|---|---|---|
| 지연 스위치 + 지연 측정 도구 | `latency-opt-v1-candidate` | `race.control.cmd_latency_s`, `ackermann_test.py --stand --latency-only [--latency-load N]` | `0.0` = 꺼짐 |
| C++ 정렬 모듈 | `cpp-align-candidate` | `race.obs2.align.cpp`, `real/race/cpp/`, `scan_align_cpp.py` | `0` = 파이썬 |

두 후보는 모두 `real-v3.2` 에서 갈라졌으므로 합집합이다. 충돌은 **두 곳뿐**이었고 둘 다 "한 줄 추가"라 양쪽을 다 남겼다:
`test_simple_ops.py` 의 설정 비교(두 키가 각각 기본값인지 확인), `run_checks.sh` 의 시험 목록(두 스위트를 모두 돌린다).

## 1. 꺼진 상태가 `real-v3.2` 와 같다 — 코드로 확인되는 것

| 확인 | 결과 |
|---|---|
| `real-v3.2` 대비 설정 차이 | **두 줄뿐**이다. `cmd_latency_s: 0.0`, `align.cpp: 0` |
| 꺼진 지연 스위치 | `cmd_latency_s ≤ 0.15` 이면 `lookahead_gain` 을 그대로 반환한다(`latency_lookahead_gain`) |
| 꺼진 C++ | `align.cpp: 0` 이면 `ScanAligner.search()` 가 `search_py()` 를 부른다. `search_py` 의 본문은 `real-v3.2` 의 `align()` 탐색부를 **옮긴 것이고 수식이 바뀌지 않았다** |
| 설정 잠금 시험 | `test_simple_ops.py` 가 두 키를 기본값으로 확인한 뒤 나머지를 `real-v3.1` 의 `default_PRO.yaml` 과 값 하나하나 비교한다 |
| 검사 스위트 | **11종 전부 PASS**(기존 9 + `test_latency_opt` + `test_cpp_align`), `compileall`·`bash -n`·`git diff --check` 포함 |

## 2. 꺼진 상태 주행 — `real-v3.2` 와 같은지

두 주행 모두 `real/config/robot.yaml` 을 **한 글자도 고치지 않고**(두 스위치 꺼짐) 돌렸다. 전부 직렬이다.

### 2a. Q1 3랩 (`logs/tmp/v33_q1_off`, 비교 대상 `logs/tmp/cppq1_py` = 같은 날 `real-v3.2`)

| 항목 | `real-v3.2` | **real-v3.3 꺼짐** | 판정 |
|---|---|---|---|
| 판정 | 통과 3랩 | **통과 3랩** (`pass_run: true`) | 같음 |
| 랩타임 | 43.73 / 44.31 / 43.50 = 131.54 s | **43.72 / 43.46 / 43.63 = 130.81 s** | 랩 변이 안(real-v3.2 의 다른 주행은 130.83 s) |
| 물리 접촉 | 0 | **0** | 같음 |
| 최대 정지 | 0.132 s | **0.132 s** | 같음 |
| `align_backend` | `python` | **`python`** | 꺼짐 확인 |
| `cmd_latency_s` / `lookahead_gain_effective` | — | **0.0 / 0.30** | 꺼짐 확인 |
| `plan_age_max` | 0.216 s | **0.217 s** | 같음 |
| 정렬 적용 비율 / 품질 | 0.2025 / 0.1680 | 0.1890 / 0.1681 | 주행 변이 안(품질은 소수 넷째 자리까지 같다) |
| 재시드 / 유령 | 0 / 0 | **0 / 0** | 같음 |

### 2b. 예선 연속 1회 (`logs/tmp/v33_qual_off`, 비교 대상 `logs/tmp/ops_qual` = `real-v3.2` 의 태그 근거 주행)

런북 명령 그대로 한 번, 출발 신호는 launch 직후 한 번만 보냈다
(`ros2 launch real/launch/race.launch.py sim:=true exam_log:=true timeout:=640`, 장애물 설치·제거는 `qual_sequence.py`).

| 항목 | `real-v3.2` (`ops_qual`) | **real-v3.3 꺼짐** | 판정 |
|---|---|---|---|
| 독립 랩(ground truth) | 14랩 (14.336) | **14랩 (14.359)** | 같음 |
| 물리 접촉 | 0 (최근접 0.321 m) | **0** (최근접 0.307 m) | 같음 |
| 독립 최대 정지 | 0.260 s | **0.160 s** | 같거나 좋음, 5 s 이상 정지 0회 |
| Q1 3랩 | 43.96 / 43.35 / 43.52 | **43.89 / 43.47 / 43.48 = 130.84 s** | +0.01 s |
| Q2 3랩(설치 후) | 44.24 / 44.36 / 45.64 | **44.45 / 44.32 / 44.18** | 랩당 ±1.3 s 회피 편차 안 |
| 제거 후 ~ 14랩 | 43.46 ~ 43.72 | **43.41 ~ 44.19** | 끊김 없이 계속 |
| `plan_age_max` | 0.436 s | **0.230 s** | 같거나 좋음 |
| `scan_cb_overruns` | 23 | **0** | 좋음(호스트 부하 차이) |
| `align_backend` / `lookahead_gain_effective` | — | **`python` / 0.30** | 꺼짐 확인 |
| 유령 장애물 `tracks_seen` | 8 (실제 박스 2개 구간) | **8** | 같음 |

`pass_run` 은 양쪽 모두 `false` 다. `timeout:=640` 으로 끝나 `exit_reason` 이 `completed N laps` 가 아니기 때문이고,
판정은 **물리 접촉 · 독립 랩 · 독립 정지**로 했다(`real/REPORT_SIMPLE_OPS.md` 5절과 같은 처리).

**정적 20종은 돌리지 않았다.** 같은 코드가 같은 날 ±2~3 world 로 흔들린다는 것이 세션 3 에서 두 번 재현됐다
(`real/SESSION3_PROGRESS.md` 1·1a절) — 꺼진 스위치를 확인하는 데 쓸 수 없는 측정이다.

## 3. 켠 상태 주행 — Q1 3랩 1회 (`logs/tmp/v33_q1_on`)

C++ 를 **먼저 빌드**하고(`bash real/race/cpp/build.sh`, 런북 11절 2항의 `g++` 한 줄도 같은 결과를 내는 것을 확인했다),
두 스위치를 켠 설정 사본(`cmd_latency_s: 0.22`, `align.cpp: 1`)을 `--config` 로 주어 돌렸다.
레포의 `robot.yaml` 은 고치지 않았다.

| 항목 | 꺼짐 (`v33_q1_off`) | **켜짐 (`v33_q1_on`)** |
|---|---|---|
| 판정 | 통과 3랩 | **통과 3랩** (`pass_run: true`) |
| 랩타임 | 43.72 / 43.46 / 43.63 = 130.81 s | **43.42 / 43.27 / 43.19 = 129.88 s** |
| 물리 접촉 | 0 | **0** |
| 최대 정지 | 0.132 s | **0.132 s** |
| `cmd_latency_s` / `lookahead_gain_effective` | 0.0 / 0.30 | **0.22 / 0.55** |
| `align_backend` | `python` | **`cpp`** |
| `scan_ms_max` | 60.6 ms | **13.4 ms** |
| `plan_age_max` | 0.217 s | **0.170 s** |
| `plan_ms_max` | 2.44 ms | **0.95 ms** |
| 정렬 적용 비율 / 품질 | 0.1890 / 0.1681 | 0.1736 / 0.1628 |

- 기동 로그에 `command latency 0.220 s is set: lookahead gain 0.30 -> 0.55 (lookahead 0.75 m at 1.00 m/s)` 가 찍혔다.
- 켜짐 쪽이 0.93 s 빠른 것은 **오차가 없는 시뮬**이기 때문이다(지연 스위치의 Q1 이득은 세션 3 에서 1.2 s 로 측정됐다).
  실차에서 지연이 작으면 이 이득 대신 **정적 장애물 성능을 잃는다** — 그래서 기본이 꺼짐이고, 켜는 조건은 측정값이다.
- `scan_ms_max` 가 60.6 → 13.4 ms 로 떨어졌다. Orin 에서 돌려받는 계산 여유가 이 항목이다.

## 4. 런북

`real/REAL_RUNBOOK.md` 를 `real-v3.3` 기준으로 고쳤다.

- 머리말·클론·`docker pull` 의 태그를 `real-v3.3` 으로, 두 스위치 표를 맨 앞에 넣었다.
- **2-A 절 신설**: `real/FIRST_DRIVE_CHECKS.md` 의 네 항목(명령 지연 → 스캔 주기 → 빈 트랙 30초 유령 → 1랩 뒤 위치·정렬)을
  **실차 1회차 단계로 통합**했다. 로봇 화면 / 노트북 ssh 를 나누고, 각 항목에 명령·판정 기준·실패 시 대처가 있다.
- **11절 신설**: 두 스위치를 켜는 조건과 명령. C++ 는 `build.sh` 외에 **컨테이너에서 직접 치는 `g++` 한 줄**을 함께 적었다
  (시험에서 단축어가 금지될 수 있다). 빌드를 안 해도 주행은 파이썬으로 정상이다.
- 4절(설정)·8절(CPU)·10절(매 회차)·부록 B·C·E 에 두 스위치를 연결했다. 8절은 `align.cpp` 를 **0단계**로 올렸다 —
  랩타임을 깎지 않는 유일한 수단이기 때문이다.

## 5. 판정

**`real-v3.3` 으로 태그한다.** 꺼진 상태의 주행이 `real-v3.2` 와 같고(Q1 3랩, 예선 연속 14랩, 접촉 0, 5 s 이상 정지 0,
`align_backend: python`, `lookahead_gain_effective: 0.30`), 켠 상태도 Q1 3랩을 통과하며 두 스위치가 켜진 것이 로그로 확인된다.
이미지는 내용이 바뀌지 않으므로 **태그만 추가**한다.

증거(원시 로그는 `.gitignore` 대상):
`logs/tmp/v33_checks_off`(11 스위트), `logs/tmp/v33_q1_off`, `logs/tmp/v33_qual_off`, `logs/tmp/v33_q1_on`,
비교 대상 `logs/tmp/cppq1_py`·`logs/tmp/ops_qual`. 재현 스크립트 `logs/tmp/v33/*.sh`, 켠 설정 `logs/tmp/v33/cfg/both_on.yaml`.
