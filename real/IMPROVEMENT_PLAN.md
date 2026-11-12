# 개선 계획 — real-v1 → real-v2

2026-11-12. 기준 소스 `real-v1`(e8f65cc). 줄 번호는 real-v1 기준.
우선순위: (1) 배포 가능성 (2) 실차 안전 (3) 실차에서만 터지는 조건 (4) 첫날 효율 (5) 주행 성능.
시뮬 성공률 튜닝 반복은 하지 않는다. 큰 구조 변경은 제안만 한다.

판정 표기: **한다** = 이번 real-v2 에 반영, **문서** = 코드 대신 REAL_RUNBOOK 에 절차로 반영, **안 한다** = 이유 명시.

## (1) 실차 배포 가능성

| # | 항목 | 근거 | 실차 영향 | 비용 | 판정 |
|---|---|---|---|---|---|
| A1 | 태그·브랜치 동명 금지. real-v2 는 **태그만**, 작업 브랜치는 `real-v2-work` | `git rev-parse real-v1` 이 "refname ambiguous" 경고. 로봇에서 `git clone --branch real-v1` 은 동작하지만 checkout 상태를 매번 확인해야 했다(REAL_V1.md 5A) | 잘못된 ref 를 받을 여지 제거, clone 한 줄로 끝 | 0 | **한다** |
| A2 | private 저장소 PAT 절차 | GitHub API 404(private). `real/diag/README.md` 2절은 PAT 를 URL 에 넣고 history 삭제를 권함 | 로봇에서 clone/push 가 막히면 그날 작업 불가 | 문서 | **문서**: 집에서 PAT 발급, clone 후 `git remote set-url` 로 토큰 제거, push 는 `push_robot_logs.sh` 가 환경변수로 받음 |
| A3 | 실차 로그를 `robot-logs` 브랜치로 push 하는 스크립트 | `.gitignore` 의 `logs/**/*.csv` 가 `race_raw.csv` 를 제외함. 컨테이너가 root 라 저장소에 root 소유 파일이 생겨 호스트 git 이 "dubious ownership" 으로 실패할 수 있음(`run_robot.sh` `--privileged`, root) | 로그를 집에서 분석할 수 없으면 다음 회차 판단 불가 | 셸 80줄 + 임시 저장소 테스트 | **한다**: `real/race/tools/push_robot_logs.sh` |
| A4 | README 모순 정리 | `README.md` 모드 표는 `allow_reverse` **true**, 본문과 설정은 false. "Before the first controlled real-car session, address the external driver's stop conversion" 은 REAL_V1.md 의 **미적용** 방침과 충돌. "No new release tag" 도 구문 | 실차장에서 README 를 보고 잘못된 절차를 따를 위험 | 문서 | **한다** |
| A5 | 도커 이미지 재빌드 | Docker Hub public, linux/arm64, 2026-11-05. `limo_msgs` 는 호스트 overlay(`~/Documents/limo_basic_ws/install`)를 source 하는 설계 | 없음 | 큼 | **안 한다**. 1회차에 컨테이너 안 `import limo_msgs` 로 확인 |
| A6 | 컨테이너 비root 실행 | LIMO1 장치 매핑에 privileged 필요 | 소유권 문제는 A3 에서 처리 | 중 | **안 한다** |

## (2) 실차 안전

| # | 항목 | 근거 | 실차 영향 | 비용 | 판정 |
|---|---|---|---|---|---|
| B1 | `launch_amcl.py`/`launch_carto_loc.py` `--hold` 가 SIGTERM 을 처리하지 않음 | `launch_amcl.py:304-312` 는 `KeyboardInterrupt` 만 잡음. 자식은 `setsid` 로 띄워(36-39) 부모가 SIGTERM 으로 죽으면 **map_server/amcl/lifecycle_manager 가 고아로 남음**. `launch_carto_loc.py:280-286` 동일 | 다음 실행에서 `map -> odom` 이중 발행 → selfcheck 실패 또는 위치 튐. 2시간 실습에서 복구 시간 소모 | 함수 분리 + 테스트 | **한다** |
| B2 | 랩 카운터 시간 타당성 게이트 | `control_step` 1534-1550 은 최근접 인덱스 증분만 누적, 랩 시간 하한 없음. 동적 world 에서 3.4 s 랩이 기록된 이력(REAL_CAR_HANDOFF.md) | `--laps 3` 에서 위치가 튀어 랩이 과다 계수되면 **노드가 종료하고 차가 멈춤**(5 s 정지 → FA 실패) | 10줄 + 테스트 | **한다**: `path_len / speed_max × 0.5` 미만 랩은 거부·기록(`laps_rejected`) |
| B3 | 실차에서 `--yes` 자동 출발 | 1459-1461: `--yes` 면 selfcheck 후 3 s 뒤 바로 출발 | 시뮬 명령을 복붙하면 확인 없이 출발 | 코드 변경은 하네스·고장주입 도구와 충돌 | **문서**: 실차 명령에 `--yes` 금지 명시 |
| B4 | `/limo_status` 구독이 노드 시작 시점에만 시도됨 | 700-705: 시작 시 토픽이 없으면 `status_type=None`, 이후 등장해도 구독 안 함 → `vehicle_status_missing` 으로 영구 정지 | bringup 을 다시 올리면 레이스 노드도 재시작해야 함. 정지는 안전하지만 시간 손실 | 15줄 + 테스트 | **한다**: 2 s 간격 재시도 |
| B5 | 공용 드라이버 (0,0) NaN | 수업 공용, 패치 금지 지시 | 바퀴 띄우고 0 명령 정지 확인 | — | **문서** |
| B6 | 후방 라이다 빔 없음 | `rear_clearance` 2152-2160 은 ±π 근방 빔을 쓰고 없으면 trail/map 으로 대체 | 후진은 전 모드 off | — | **안 한다**. 후진은 실차에서 쓰지 않음 |
| B7 | SIGKILL·통신 단절 시 정지 | 파이썬에서 보장 불가. 드라이버 cmd timeout 존재 여부 미확인 | 가장 중요한 하드웨어 확인 | — | **문서**: 바퀴 띄우고 `kill -9`, 네트워크 단절 실험 |
| B8 | SIGINT/SIGTERM·estop·NaN·정지 우선순위 | 2447-2545, 800-815, 336, 288-333 모두 반영됨(STATE_REVIEW 4절) | — | — | 변경 없음. 회귀만 확인 |

## (3) 실차에서만 터지는 조건

| # | 항목 | 근거 | 실차 영향 | 비용 | 판정 |
|---|---|---|---|---|---|
| C1 | 속도 단계 상향용 `--speed-cap` | 속도 단계마다 설정 파일을 복제해야 함(`first_drive_PRO.yaml` 은 0.2 전용). `precompute_real.py:152` 는 `limits.speed_max_mps` 로 속도 프로파일을 만들어, 0.2 설정으로 만든 경로는 나중에 1.0 으로 올릴 때 **재생성**이 필요 | 실습장에서 YAML 편집 → 오타·누락 위험. 경로 재생성 시간 | 20줄 + 테스트 | **한다**: 모드 상한을 **낮추기만** 하는 CLI, 보고서에 기록. 경로는 `default_PRO.yaml` 로 한 번 생성 |
| C2 | 프레임 이름 하드코딩(map/odom/base_link) | LIMO 기본 프레임과 같음 | 다르면 selfcheck 가 TF 없음으로 거부 | — | **안 한다**. probe 로 확인 |
| C3 | 라이다 장착 TF 부재 | `resolve_lidar` 861-879, 실차는 selfcheck 실패 1261 | bringup 이 `base_link -> laser` 를 안 내면 출발 불가 | — | **문서**: 실측값으로 `static_transform_publisher` 한 줄 |
| C4 | `odom -> base_link` 이중 발행(드라이버 + EKF) | `tf_watch` 1277-1285 가 stamp 역행으로 검출 | 흔한 LIMO 구성. 출발 거부 | — | **문서**: 판정·대처 절차 |
| C5 | use_sim_time·시뮬 분기 | `--sim` 없으면 use_sim_time 미설정, /clock 미구독, 차체 real 치수(379-380, 486-490, 585) | 없음 | — | 변경 없음 |
| C6 | Jetson 계산 시간 | 30 Hz 제어, 플래너 45+30 ms, 보고서에 `tick_dt_max/plan_ms_max/scan_ms_max` | 측정 전 변경 불가 | — | **문서**: 지표와 한계값 |
| C7 | 노드 전체 timeout 기본 900 s | `main` 2441 | 15분 넘는 세션은 멈춤 | — | **문서**: 명령에 `--timeout` 명시 |

## (4) 실차 첫날 효율

- **한다**: A3(로그 push), B1(AMCL 종료), B4(status 재구독), C1(`--speed-cap`), A4(README).
- **한다(문서)**: `real/REAL_RUNBOOK.md` — 회차별 목표·명령·통과 기준·실패 대처·기록 항목.
- **안 한다**: 진단 도구(`quick_calib`, `ackermann_test`) 변경. Codex 리뷰 14 반영 상태이며 실차 결과를 보고 고친다.

## (5) 주행 성능

| # | 항목 | 판정 |
|---|---|---|
| E1 | 정지 4.5 s 초과(정적 008/012), 동적 cross/shuttle 실패 | **안 한다**. 측면 오프셋 회피 구조의 한계. 제안: 회전반경을 고려한 국소 플래너(Hybrid A*/lattice, REPORT_0H "design outline"). 실차 Q2 결과(차폭 0.22 vs 시뮬 0.31)를 본 뒤 결정 |
| E2 | Q3 레이싱 라인 | **안 한다**. 실차 속도 비율·곡률 실측 전에는 `race.path.race_margin/kappa_cap` 을 건드릴 근거가 없음 |
| E3 | 시뮬 성공률 튜닝 | **안 한다**(지시) |

## 3단계 실행 순서와 검증

1. B2 랩 게이트(테스트 → 수정 → 커밋)
2. C1 `--speed-cap`(테스트 → 수정 → 커밋)
3. B4 status 재구독(테스트 → 수정 → 커밋)
4. B1 AMCL/Carto SIGTERM(테스트 → 수정 → 커밋)
5. A3 `push_robot_logs.sh`(임시 저장소 테스트 → 커밋)
6. A4 README 정리(커밋)
7. `run_checks.sh` 전체, `test_ros_faults.py` 25개
8. 시뮬 회귀: Q1 3랩(약 131 s, 이탈 0), 정적 world 006/007(기준 통과), 종료·estop 시나리오 마지막 명령 0
9. 결과가 기준 이상이면 `real-v2`, 아니면 `real-v2-candidate` 태그

## 결과 (2026-11-13, 브랜치 `real-v2-work`)

반영 커밋: 랩 타당성 게이트 `23fb22b`, `--speed-cap` `697d0ff`, `/limo_status` 지연 구독 `49691a6`,
AMCL/Carto SIGTERM 정리 `0a2cf80`, `push_robot_logs.sh` `2e217b6`, README `3d99649`, 런북 `675f16d`.
모든 코드 항목은 `real/race/tests/test_real_v2.py` 의 재현 테스트가 먼저 실패하고 수정 후 통과했다.

순수 검사: `run_checks.sh` 6묶음 통과(test_safety, test_obstacles, test_review_regressions,
test_tracking_collision, test_preflight_tools, test_real_v2). ROS 프로세스 고장 주입 `test_ros_faults.py` 25/25 통과
(`logs/tmp/realv2_faults/run1/fault_test.json`).

Gazebo 회귀(기준 조건과 동일: 1601 경로, `--laps 3 --duration 420 --stall-timeout 8`, 100 Hz /clock, 독립 ground truth):

| 시험 | real-v1 기록 | real-v2 | 판정 |
|---|---|---|---|
| Q1 | 130.98 s (43.88/43.52/43.45), 정지 0.28 s | 1차 146.97 s (49.14/54.16/43.55), 재실행 **130.99 s** (43.82/43.47/43.57), 정지 0.28 s | 통과, 이탈 0, 접촉 없음 |
| Q1 A/B 같은 시각 real-v1 고정 노드 | — | 131.29 s (43.98/43.49/43.70) | real-v2 와 차이 없음 |
| 정적 006 | 172.27 s, 정지 0.30 s | 174.23 s (56.63/59.19/58.27), 정지 0.50 s | 통과, 접촉 없음 |
| 정적 007 | 192.45 s, 정지 2.80 s | 200.41 s (69.90/65.90/64.49), 정지 3.60 s | 통과, 접촉 없음(4.5 s 미만) |
| estop → 해제 → SIGTERM | — | estop 구간 217행 모두 v_cmd 0, 해제 후 `go` 없이 재출발 0행, 마지막 명령 (0,0), 종료 코드 signal 15 | 통과 |

Q1 1차의 147 s 는 시작 직후 AMCL 공분산 수렴 지연(23.5 s 까지 `localization_untrusted` 홀드)과 2랩째 scan 콜백이
100–460 ms 로 늘어난 구간(`scan_stale` 3회, 총 3.7 s)이 원인이다. 같은 코드의 재실행과 같은 시각의 real-v1 A/B 가
모두 131 s 이므로 코드 회귀가 아니라 시뮬레이터 부하 변동으로 판정했다. `laps_rejected` 는 모든 실행에서 0 이었다.
정적 007 의 정지 3.6 s 는 기준(2.8 s)보다 길지만 같은 소스에서도 실행마다 변하는 값이며 4.5 s 한계 안이다.

판정: 기준 이상 → 태그 **`real-v2`**.
