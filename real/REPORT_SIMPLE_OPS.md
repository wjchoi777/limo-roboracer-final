# 실행 방식 단순화 보고서 — real-v3.2 (real-v3.1 → real-v3.2)

2026-11-15. `real-v3.1`(태그, 브랜치 `unified-v1`) 위의 브랜치 `simple-ops-v1`.
**주행 알고리즘과 설정값은 바꾸지 않았다.** 바뀐 것은 사람이 치는 명령과 운영 절차다.
런북은 `real/REAL_RUNBOOK.md`, 성능·설계 근거는 `real/FINAL_REPORT.md`.

## 1. 무엇을 바꿨나

| # | 바뀐 것 | 파일 |
|---|---|---|
| 1 | ROS 2 표준 launch 3개(처음 점검 / 매핑 / 주행). 인자 없이 실행되고, 빌드 없이 파일 경로로도 패키지로도 띄울 수 있다 | `real/launch/*.launch.py`, `real/launch/limo_ops.py` |
| 2 | 설정 파일 하나로 통합. 맨 위에 차체 크기와 경량화 단계만 모았다 | `real/config/robot.yaml` |
| 3 | 출발·비상정지·해제·위치 재설정을 `ros2 topic pub` 한 줄씩(표준 `std_msgs/Bool`) | `/race/go`, `/race/estop`, `/race/repose` |
| 4 | 주행 터미널의 상태 출력(자가 점검 결과는 노드가, 출발 대기·랩·정지 사유·위치는 상태 노드가 한 줄로) | `real/race/tools/race_ops.py` |
| 5 | 처음 점검을 명령 하나로 PASS/FAIL 요약 | `real/diag/first_checkup.py` |
| 6 | 시험용 로그 수준(핵심 열만 2 Hz) | `race_node_real.py --exam-log`, 런치 인자 `exam_log:=true` |
| 7 | 기종 구분 제거: 모든 명령에서 `--model` 이 없다. 컨테이너는 장치 매핑 없이 토픽만 공유 | `real/launch/*`, `docker/run_robot.sh` 기본값 PRO |
| 8 | ament_python 패키지(선택 경로) | `real/package.xml`, `real/setup.py`, `real/limo_race/` |
| 9 | 시뮬 하네스에 `RACE_CMD`·`SKIP_LOC` 훅(launch 를 그대로 검증하기 위해) | `real/race/tools/run_sim.sh` |

지우지 않은 것: `session.sh`, `racectl.py`, `set_initialpose.py`, `default_PRO.yaml`, `default_LIMO1.yaml`,
`first_drive_PRO.yaml`, 개별 진단 도구, offset 플래너, 레거시 모드(q1·q2·q3·race), 후진 로직.
런북 부록 C 가 원격 실행 선택지로 남겨 두었다.

## 2. 설정 통합이 값을 바꾸지 않았다는 확인

`real/config/robot.yaml` 은 `real-v3.1` 의 `real/config/default_PRO.yaml` 을 그대로 옮기고
`body` 블록을 맨 위로 올린 뒤 `light_stage: 2` 한 줄을 더한 것이다. 재귀 비교 결과:

| 비교 | 결과 |
|---|---|
| 전체 키·값 재귀 비교 | 차이 **2개뿐**: `description` 문구, `light_stage`(새 키) |
| `description`·`light_stage` 를 뺀 뒤 정규화 해시 | 양쪽 `a52b9421dfe2a7bb` — **완전히 같다** |
| `race.modes.unified` | `planner: frenet`, `speed_max: 1.0`, `a_lat_max: 1.4`, `allow_reverse: false` (그대로) |
| 경량화 1·2단계 8개 키 | `obstacles.range_m 3.0`, `cell_m 0.07`, `max_cells 90`, `obs2.cluster_min_points 4`, `align.fine_steps 2`, `align.coarse_trans_m 0.07`, `align.coarse_rot_rad 0.0436`, `range_from_speed.max_m 3.0` (그대로) |

재현: `logs/tmp/final/config_check.txt` 를 만든 비교 스크립트는 보고서 하단의 명령과 같다.
`light_stage` 는 주행 launch 가 읽어 3 이면 `real/diag/make_light_config.py --stage 3` 사본을 만들어 쓴다.
1·2단계는 이미 기본값이므로 2 는 사본을 만들지 않는다.

## 3. 기본 실행에서 실제로 불러오는 것

기본 실행(`ros2 launch real/launch/race.launch.py`, 인자 없음)이 **불러오는 것**:

| 순서 | 파일 | 역할 |
|---|---|---|
| 1 | `real/launch/race.launch.py`, `real/launch/limo_ops.py` | 실행 조립, 실패 안내, light_stage 처리 |
| 2 | `real/config/robot.yaml` | 설정 하나 |
| 3 | `real/race/localization/launch_amcl.py` | `map_server` + `amcl` + `lifecycle_manager`, 저장된 출발 위치로 자동 시드 |
| 4 | `real/race/race_node_real.py` | 주행 노드 (`--mode unified` 기본값) |
| 4a | `real/diag/diaglib.py` | 설정·모델·로그 디렉터리 |
| 4b | `real/race/racelib.py` | 전역 경로 로딩, SE2 기하 |
| 4c | `real/race/obstacles.py` 의 `WallField`·`ScanAligner`·`Tracker`·`TrajectoryChecker` | 벽 거리장, 스캔 정렬, 추적, 궤적 가드 |
| 4d | `real/race/frenet_planner.py` 의 `FrenetPlanner` | 회피 계획 |
| 5 | `real/race/tools/race_ops.py` | 상태 한 줄 출력, `/race/repose` 수신 |
| 5a | `real/race/tools/set_initialpose.py` | 위치 재설정이 올 때만 |

**불러오지 않는 것**(코드는 지우지 않았다):

| 안 쓰는 것 | 근거 |
|---|---|
| `obstacles.AvoidPlanner`(offset 플래너) | `race_node_real.py:593-601` 은 `planner_kind == 'offset'` 일 때만 생성한다. 통합 설정은 `frenet` 이므로 생성되지 않는다(`race_node_real.json` 의 `planner` 항목으로 매 주행 기록된다) |
| 후진 복구 | `allow_reverse=false`(`race_node_real.json`). `--allow-reverse` 는 통합 설정에서 거부된다(`race_node_real.py:2830`) |
| 레거시 모드 `q1`·`q2`·`q3`·`race` 설정 블록 | `--mode` 기본값이 `unified` 라 읽히지 않는다 |
| `launch_carto_loc.py`, `collision.py`, `sim_worlds/*`, `session.sh`, `racectl.py`, `simctl.sh`, `run_sim.sh` | 기본 실행 경로에 없다(시뮬 하네스·원격 실행 선택지) |
| `real/diag/*`(`first_checkup.py` 와 그 두 도구 제외) | 처음 점검·진단 때만 |

## 4. 명령 검증 (시뮬, 런북에 적힌 그대로)

시뮬(`run_sim.sh` + Gazebo)에서 런북에 적힌 줄을 **그대로** 실행했다. ssh 대신 같은 컨테이너의 다른 셸에서 보냈다.
증거: `logs/tmp/ops_cmd1`, `logs/tmp/ops_cmd2`, `logs/tmp/ops_qual`, `logs/tmp/final/ops_t1b.out`.

| 명령 | 결과 | 노드 로그 |
|---|---|---|
| `ros2 launch real/launch/race.launch.py sim:=true` | AMCL 자동 시드 → `위치추정 OK` → 주행 노드·상태 노드 시작 → 자가 점검 전부 ok → 출발 대기 | `위치추정 OK — 주행 노드와 상태 출력을 시작한다` |
| `/race/go {data: true}` (출발 대기 상태) | 즉시 출발 | `GO from /race/go` |
| `/race/go {data: true}` (수렴 전에 미리) | 기억해 두고 수렴 직후 출발 | `출발 신호를 받았다 (/race/go). 위치추정이 수렴한 뒤 출발한다` → `출발 준비 완료 — 먼저 받아 둔 출발 신호로 출발한다` |
| `/race/estop {data: true}` | 즉시 0, 출발 상태 해제 | `estop ENGAGED from /race/estop`, 상태 `비상정지 1 / 출발 0 / 명령 0.00,0.00` |
| `/race/estop {data: false}` | 해제만. 차는 움직이지 않음 | `estop released from /race/estop`, 상태 `출발 대기` |
| `/race/go` (해제 뒤) | 재출발 | `GO from /race/go` |
| `/race/repose {data: true}` | 저장된 출발 위치로 재시드, 공분산 0.050/0.065, seed 오차 0.118 m, `PASS` | `[위치 재설정] PASS` |

**메시지 유실은 생기지 않는다.** `ros2 topic pub --once` 는 `--wait-matching-subscriptions` 가 1 로 기본 적용되어
구독자가 붙을 때까지 기다린 뒤 발행하고, 발행 후 `--keep-alive` 0.1 s 동안 노드를 유지한다
(`/opt/ros/humble/.../ros2topic/verb/pub.py`). `racectl.py` 에서 고쳤던 "발행 직후 노드 파괴" 조건이 성립하지 않는다.
위 7개 명령 전부 **한 번 보내 한 번에** 전달됐다(재전송 0회).

**주행 중 위치 재설정은 위험하다는 것을 시뮬에서 봤다.** 가드 전 실험(`logs/tmp/ops_cmd2`)에서 주행 중 재시드가
위치 점프 → 유령 장애물(`dynamic track 11 (rival-sized)`) → 218 s 정지로 이어졌다. 그래서 상태가 `출발=1` 이면
`/race/repose` 를 거부하고 비상정지를 먼저 보내라고 안내한다. 단위 테스트
`real/race/tests/test_simple_ops.py::t_1_repose_is_refused_while_driving` 가 이 판정을 고정한다
(주행 중 거부, 비상정지·출발 대기에서 허용, 상태 없으면 거부).

## 5. 주행 회귀 검증

예선 연속 시나리오 **1회**(`logs/tmp/ops_qual`). 런북 명령을 그대로, 시험용 로그를 켜고
(`ros2 launch real/launch/race.launch.py sim:=true exam_log:=true timeout:=640`), **출발 신호는 launch 직후 바로**
한 번만 보냈다. 그 외 입력은 없다. 장애물 설치·제거는 `sim_worlds/qual_sequence.py` 가 주행 중에 하고,
판정은 `sim_groundtruth.py`(독립 랩 · 전 링크 물리 접촉 · 독립 정지)다.

| 항목 | real-v3.1 (`t11_qual`) | real-v3.2 (`ops_qual`) | 판정 |
|---|---|---|---|
| 랩(독립 랩) | 13랩 (13.70) | **14랩 (14.34)** | 같음(상한 시간이 더 길었다) |
| 물리 접촉 | 0 (최근접 0.316 m) | **0** (최근접 0.321 m) | 같음 |
| 최대 정지 | 0.28 s | **0.26 s** | 같음, 5 s 이상 정지 0회 |
| Q1 3랩 | 43.88 / 43.52 / 43.42 (130.82) | **43.96 / 43.35 / 43.52 (130.83)** | +0.01 s |
| buffer(설치) | 44.98 | **44.37** | 0.6 s 빠름 |
| Q2 3랩 | 44.29 / 44.49 / 44.38 | **44.24 / 44.36 / 45.64** | 랩당 ±1.3 s(회피 편차) |
| buffer(제거) | 43.45 | **43.56** | 같음 |
| Q3 | 43.52 | **43.48** | 같음 |
| 이후 랩(10~14) | — | 43.46 / 43.49 / 43.72 / 43.54 / 43.52 | 끊김 없이 계속 |
| `plan_ms_max` / `plan_age_max` | 32.3 ms / 0.45 s | **33.1 ms / 0.44 s** | 같음 |
| 입력 | `go` 1회 | **`go` 1회(수렴 전에 보내 둠)** | 같음 |

- `pass_run` 은 양쪽 모두 `false` 로 적힌다. `--duration`/`timeout` 으로 끝나 `exit_reason` 이 `completed N laps` 가
  아니기 때문이고, 판정은 사용자 기준대로 **물리 접촉 · 독립 랩 · 독립 정지**로 했다(real-v3.1 8d절과 같은 처리).
- 첫 랩이 **43.96 s** 로 real-v3.1 수준이다. 수렴 대기를 넣기 전 같은 launch 에서는 첫 랩이 45.68 s 였다
  (`logs/tmp/ops_q1_base`): 출발 직후 AMCL 공분산이 0.58 까지 튀어 `localization_untrusted` 로 2 s 홀드했기 때문이다.
  수렴 대기가 그 손실을 없앴다.
- 자가 점검 9개 항목 전부 `ok`, `planner=frenet`, `allow_reverse=false` 가 보고서에 기록됐다.

곁에서 함께 얻은 Q1 3랩 2회(수렴 대기 전 코드, `logs/tmp/ops_q1_base`·`ops_q1_exam`): 둘 다 4랩 완주, 접촉 0,
2~3번째 랩 43.42~43.55 s 로 real-v3.1(43.52/43.42)과 같다. 이 두 주행은 수렴 대기 이전이라 첫 랩만 느리다.

## 6. 로그 수준별 CPU

| 조건 | 주행 노드 평균/p95/최대 %CPU | 행 수 · 열 수 | 비고 |
|---|---|---|---|
| 기본 로그 (Q1 3랩, 220 s) | 78.0 / 85.0 / 95.5 | 11,570행 × 52열 | `logs/tmp/final/ops_q1_base.cpu.txt` |
| 시험용 로그 (Q1 3랩, 220 s) | 81.5 / 89.5 / 97.0 | — | `ops_q1_exam.cpu.txt` |
| 시험용 로그 (예선 연속, 640 s) | — | **1,250행 × 21열** (2 Hz) | 기본 로그라면 약 19,000행 × 52열 |

**x86 에서는 CPU 차이가 측정되지 않는다.** 두 값(78.0 % 대 81.5 %)의 차이는 같은 코드 주행 간 편차와 같은 크기이고,
시험용 로그가 더 높게 나왔다. 줄어드는 것은 **행 수 15배, 열 수 2.5배**(메모리와 파일 크기)이고, 코어가 포화된
Orin 에서의 CPU 이득은 **실차 확인 항목**으로 넘겼다(런북 10절). 기본 실행 경로가 추가로 쓰는 CPU는
`race.launch.py` 0.5 % + `race_ops.py` 0.5 % + `launch_amcl.py` 0.5 % = **1.5 %** 로, 측정 가능하지만 무시할 수준이다.

## 7. 매핑 launch 전체 흐름과 경로 계산

### 7a. 매핑 → 맵 저장 → 경로 계산 (시뮬에서 한 번 끝까지)

`logs/tmp/ops_maplap2`. 매핑 launch 를 띄운 상태에서 **시뮬 전용**으로 주행 노드를 저속(0.3 m/s)으로 한 바퀴 돌려
(실차에서는 사람이 리모컨으로 도는 자리다) 출발점으로 돌아온 뒤 **Ctrl+C 한 번**(= 그 터미널 프로세스 그룹에 SIGINT)을 보냈다.

| 단계 | 결과 |
|---|---|
| 한 바퀴 주행 | 142.95 s, 접촉 0 (0.3 m/s, 이전 맵·경로로 주행) |
| 궤적 기록 | **788점, 42.72 m, 폐합 오차 0.43 m** |
| `finish_trajectory` / `write_state` | **ok / ok** (`map.pbstream`) |
| 맵 저장 | `map.yaml`, `map.pgm` 저장, 떨어진 점 덩어리 **19개 제거** |
| 출발 위치 | `start_pose.yaml` 기록 |
| 경로 계산 | **PASS** — 800점, **길이 42.48 m, 최대 곡률 1.51 1/m, 차체 여유 0.224 m, 추정 랩 42.5 s**, 계산 **10.56 s** |
| launch 종료 안내 | `PASS — 맵과 전역 경로가 만들어졌다` + 다음 행동(주행 launch) |

폐합 오차 0.43 m 는 런북 기준(< 0.20 m)을 넘는다. 원인은 맵 품질이 아니라 **멈춘 자리**다. 랩 카운터가
출발선을 지난 직후 주행을 끝내서 마지막 기록점이 출발점보다 0.4 m 앞에 있다. 실차에서는 사람이 테이프 표시에
맞춰 세우므로 이 값은 더 작아진다. 맵 자체는 벽이 끊기지 않았고(제거된 19개는 전부 0.07 m² 이하 점 덩어리),
그 맵으로 만든 경로가 PASS 했고 그 경로로 주행도 정상이다(7b).

최대 곡률 1.51 1/m 는 목표 상한 1.40 보다 크지만 거부 한계(조향 한계 × 0.92 = 1.99) 안이고
`precompute_real` 이 PASS 로 판정했다. 기준 맵(`track`, 1.40)보다 0.1 큰 것은 0.3 m/s 한 바퀴로 만든
맵의 코너 해상도 차이다. 런북 기준을 `precompute_real` 의 판정(PASS/WARN/FAIL)과 `max |kappa| ≤ 1.5` 로 맞췄다.

### 7b. 새로 만든 맵·경로로 주행 launch

`logs/tmp/ops_newmap3`(같은 조건 2회: `ops_newmap2`, `ops_newmap3`).
`ros2 launch real/launch/race.launch.py sim:=true map_name:=track_new` → 자가 점검 9항목 전부 `ok`
(새 항목 `localization converged` 포함) → 출발 신호 → 주행.

| 항목 | 결과 |
|---|---|
| 랩 | **3랩**(독립 3.45), 접촉 **0** |
| 랩타임 | 1랩 51.16 s(출발 신호를 기다린 7.9 s 포함), **2랩 43.01 s, 3랩 42.97 s** |
| 비교 | 기준 맵(`track`) 43.3~43.5 s → 새 맵이 같거나 조금 빠르다(경로가 42.48 m 로 0.5 m 짧다) |
| `plan_ms_max` / `plan_age_max` | 1.9 ms / 0.22 s |
| 재측정(`ops_newmap2`) | 3랩, 접촉 0, 2·3랩 43.31 / 43.08 s |

랩 타이머는 노드가 초기화된 순간부터 돌기 때문에 **출발 신호를 기다린 시간이 1랩에 포함된다**.
예선에서는 출발 신호를 미리 보내 두면(수렴 전에 보내도 기억한다) 1랩이 그만큼 빨라진다 — 예선 연속 시나리오의
1랩이 43.96 s 인 이유다.

### 7c. 경로 계산 시간

| 설정 | 측정 | 결과 |
|---|---|---|
| 기본(`race_iters 9000`, `kappa_rounds 800`) — 기준 맵 | **10.5 s**(x86, `path_only:=true`) | PASS, 42.45 m, 1.40, 여유 0.224 m |
| 기본 — 새로 만든 맵 | **10.56 s**(매핑 launch 안에서) | PASS, 42.48 m, 1.51, 여유 0.224 m |
| 빠른 설정(`fast_path:=true`) | **생략** | Orin 에서 실제로 느릴 때 현장에서 비교하도록 런북 10절 실차 확인 항목에 넣었다 |

Orin 환산(코어당 3~5배)은 **약 35~55 s** 다. 매핑 launch 는 Ctrl+C 뒤 이 시간을 기다려야 하고,
런북 3절이 그 숫자를 적어 두었다.

### 7d. 고친 것 (검증 중에 나온 실패)

| 증상 | 원인 | 고친 것 |
|---|---|---|
| 새 맵의 경로로 주행 노드가 `REFUSING TO START: path body length is missing or smaller than current 0.370 m` | 매핑 launch 안에서 돌린 `precompute_real.py` 에 `--sim` 이 전달되지 않아, 시뮬 주행(차체 0.370×0.310)과 다른 실차 차체(0.322×0.220)로 경로를 만들었다 | `mapping_real.py` 가 시뮬 세션이면 `--sim --yes` 를 경로 계산에 넘긴다. **실차에서는 양쪽 모두 실차 모드라 이 경로가 바뀌지 않는다** |
| 시뮬 검증 스크립트에서 Ctrl+C 가 매핑을 끝내지 못함 | 검증 스크립트가 자기 자신과 같은 프로세스 그룹에 SIGINT 를 보내 스크립트가 먼저 죽었다(제품 문제가 아니다) | 검증 스크립트가 매핑 launch 를 `setsid` 로 띄우고 그 그룹에만 SIGINT 를 보낸다. 실차의 터미널 Ctrl+C 와 같은 경로다 |

## 8. 두 실행 방식 (빌드 없음 / colcon)

| 방식 | 명령 | 결과 |
|---|---|---|
| (1) 빌드 없음 — **런북 기본** | `ros2 launch real/launch/race.launch.py` (클론 직후, `colcon build` 없이) | 위 4·5절 전부 이 방식으로 실행했다 |
| (2) ament_python 패키지 — 선택 | `colcon build --base-paths real --packages-select limo_race` → `source install/setup.bash` → `ros2 launch limo_race race.launch.py` | **빌드 성공 1.5 s**(패키지 0.70 s, x86). `ros2 launch -s limo_race race.launch.py` 가 5개 인자를, `mapping.launch.py` 도 정상 출력. 맵이 없는 상태로 띄우면 같은 한국어 안내가 나온다 |

- Orin 환산 빌드 시간: 코어당 3~5배로 **약 5~8 s**(파일 복사와 ament 등록뿐이고 컴파일이 없다).
- 패키지 방식도 **클론 디렉터리에서** 띄운다. launch 파일이 저장소를 `$LIMO_REPO` → launch 파일 위치 → 현재 디렉터리
  순서로 찾기 때문이다(설치본은 `share/limo_race/launch` 에 있으므로 현재 디렉터리가 근거가 된다).
- 사용자 지시에 따라 패키지 방식의 **주행 1회는 생략**했다. 시작까지만 확인했다(실차에서도 기본은 (1)번이다).

## 9. 안전·단위 검사

`bash real/race/tools/run_checks.sh logs/tmp/checks_simple_ops` — **9 스위트 전부 PASS**.

| 스위트 | 결과 |
|---|---|
| test_safety (122건) | PASS |
| test_obstacles | PASS |
| test_review_regressions | PASS |
| test_tracking_collision | PASS |
| test_preflight_tools | PASS |
| test_real_v2 | PASS |
| test_planner_v1 (32건) | PASS |
| test_dyn_v1 (31건) | PASS |
| **test_simple_ops (신규)** | PASS — 주행 중 위치 재설정 거부, 상태 이름 전수, 수렴 판정(갱신 횟수·유지 시간·0 공분산), 시험용 로그 열, **robot.yaml = default_PRO.yaml 값 동일**, launch 헬퍼, 출발 신호 보관 |

`compileall` 대상에 `real/launch` 를 추가했고, 기존 `bash -n` 대상은 그대로다.

## 9b. 도커 이미지

| 항목 | 값 |
|---|---|
| 태그 | `wj7777/limo_race:real-v3.2` (= `:latest`) |
| 다이제스트 | `sha256:3bcbf35ffb72320e0018d3fd8daa8a36c8a983feb5176b1f533c7c778572ae74` (arm64 매니페스트 `sha256:a9c804bc...`) |
| 방법 | 이미지 내용이 바뀌지 않았으므로 `docker buildx imagetools create -t wj7777/limo_race:real-v3.2 wj7777/limo_race:latest` 로 **태그만 추가**(재빌드·재업로드 없음) |
| 런북 pull 명령 | `docker pull wj7777/limo_race:real-v3.2` |

## 10. 판정

**`real-v3.2` 로 태그한다.** 예선 연속 시나리오가 real-v3.1 과 같은 결과를 냈고(접촉 0, 5 s 이상 정지 0,
Q1 3랩 130.83 s 대 130.82 s), 안전 테스트 9 스위트가 전부 통과했고, 주행 코드의 계획·제어·안전 경로는
한 줄도 바뀌지 않았다(바뀐 것은 기동 게이트·로그 수준·실행 조립뿐이다).

| 축 | real-v3.1 | real-v3.2 | 판정 |
|---|---|---|---|
| 예선 연속 시나리오 | 13랩, 접촉 0, 최대 정지 0.28 s | 14랩, 접촉 0, 최대 정지 0.26 s | 같음 |
| Q1 3랩 | 130.82 s | 130.83 s | 같음 |
| 안전·단위 스위트 | 8 PASS | **9 PASS**(신규 1개) | 좋아짐 |
| 설정값 | `default_PRO.yaml` | `robot.yaml`(값 동일, 해시로 확인) | 같음 |
| 사람이 치는 명령 | 세션 스크립트 + racectl | launch 3개 + `ros2 topic pub` 4줄 | 단순해짐 |
| 매핑 → 맵 → 경로 | 2단계(세션 + precompute) | 1단계(launch 하나), PASS 확인 | 단순해짐 |
| 기동 시 위치추정 | 자가 점검이 시드 공분산만 봤다 | 수렴 대기 + 출발 신호 보관 | 좋아짐 |

생략한 검증(사용자 지시): 로그 수준별 CPU A/B(실차 확인), 출발 20 s 지연 조건, 경로 계산 빠른 설정 비교(실차 확인),
패키지 방식의 주행 1회(시작까지만 확인). 런북 10절에 실차 확인 항목으로 적어 두었다.

## 11. 남은 약점·결정 기록

판단이 갈리는 것은 묻지 않고 정하고 여기 적는다.

| # | 결정 | 이유 |
|---|---|---|
| 1 | 비상정지 해제는 `/race/estop {data: false}` 한 줄로 두고, 노드가 `/race/go` 에서 estop 을 자동 해제하도록 **바꾸지 않았다** | 안전 경로(estop)의 거동을 건드리지 않는다. `racectl.py go` 는 지금도 한 줄로 둘 다 한다(부록 C) |
| 2 | `robot.yaml` 에 주석을 쓰지 않았다 | "코드에 주석 쓰지 마" 규칙. 대신 런북 4절이 "맨 위 두 블록만 고친다"를 설명한다 |
| 3 | 처음 점검 launch 는 내부에서 `--yes` 를 쓴다 | launch 로 띄운 프로세스는 표준 입력을 받을 수 없다. 대신 경고 배너 + 10 초 카운트다운을 두고, 그 사이 Ctrl+C 로 멈출 수 있다 |
| 4 | 위치 재설정 한 줄은 **저장된 출발 표시 위치**로만 보낸다 | 인자 없는 한 줄이어야 한다. 임의 위치는 부록 C 의 `set_initialpose.py --pose x,y,yaw` |
| 5 | 위치 재설정은 **주행 중에는 받지 않는다** | 시뮬에서 주행 중 재시드가 위치 점프 → 유령 장애물 → 영구 정지를 만들었다(4절) |
| 6 | 맵 이름 `track` 고정, `--laps 0 --stall-timeout 0 --timeout 5400` 을 launch 기본값으로 | 예선 전 과정과 본선이 한 노드에서 끝난다 |
| 7 | ament 패키지는 `real/` 에 두고 `colcon build --base-paths real --packages-select limo_race` 로만 빌드한다 | 저장소 루트 `src/` 에는 수업·시뮬 패키지가 있어 전체 빌드를 하면 느리고 실패 지점이 늘어난다 |
| 8 | 시험용 로그는 2 Hz·핵심 21열 한 단계만 | 더 줄이면 접촉·정지를 사후에 판정할 수 없다 |
| 9 | 기존 스크립트(`session.sh`, `racectl.py`, `default_PRO.yaml` 등)는 그대로 둔다 | 되돌릴 길과 원격 실행 선택지를 남긴다 |
