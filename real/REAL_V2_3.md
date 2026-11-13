# real-v2.3 — real-v2.2 대비 변경 요약

2026-11-14. 브랜치 `real-v2-work`, 태그 `real-v2.3`. 수업 시험 운영 조건(로봇은 clone+docker, 노트북 ssh, Wi-Fi 끊김 이의신청 불가,
킬 스위치 토글 시연, 재위치 추정용 초기 위치 전송 허용, 뺀 차는 나갔던 위치에 재배치)에 맞춘 운영 수정 5건. 플래너·제어 파라미터는
바꾸지 않았다. `planner-v1` 브랜치는 건드리지 않았다.

## 항목별 변경

| # | 항목 | 코드 | 문서 | 테스트 | 커밋 |
|---|---|---|---|---|---|
| 1 | 드라이버 워크스페이스 경로 | `real/race/tools/overlay.sh`(신규): `LIMO_DRIVER_WS` → `~/Documents/limo_basic_ws` → `~/Documents/limo_ws` 순서, 둘 다 없으면 `install/setup.bash` 후보 출력 후 실패. `docker/run_robot.sh`: 같은 탐색을 호스트에서 하고 `LIMO_DRIVER_WS`, `LIMO_DOCUMENTS` 를 컨테이너에 전달 | 런북 1-A/1-B 머리말, README | `test_real_v2.DriverOverlay` 3건(우선순위, 후보 출력, run_robot 전달) | 2698ed5 |
| 2 | `/limo_status` 부재 | `race_node_real.py --manual-mode-confirmed`: `motion_mode` 검사만 WARN 으로, status 자체가 없으면 "모드는 받침대 확인, 배터리 미확인" 경고. 주행 중 `vehicle_status_issues` 도 같은 항목만 생략. 보고서에 기록. 출발 거부 기본 동작 유지 | 런북 1-C 수동 모드 확인 절차(두 사람이 받침대에서 좌우 조향 확인), 2-A, 공통 대처, 회차 표 | `test_real_v2.ManualModeConfirmed` 4건 | ec9cf32 |
| 3 | Wi-Fi 독립 | `real/race/tools/session.sh`(신규): tmux 있으면 tmux, 없으면 `setsid -f` + `/dev/null` stdin + 로그 파일. start/status/logs/attach/stop(INT→TERM→KILL, PID 기준)/send. `racectl.py`(신규): `/race/go`, `/race/estop` true/false, `/race/state` 조회. `race_node_real.py`: `/race/go` 구독(`request_go`, 키보드 go 와 같은 게이트), `/race/state` 2 Hz 발행(state, started, estop, laps, cmd, pose) | 런북 원칙·명령 요약, 1-B tmux 확인, 1-G/2-A/2-B/2-C/3-B 세션 기준, ssh 끊김 복귀 절차 | `RemoteGoAndState` 3건, `DetachedSession` 2건(런처 kill -9 후 생존·SIGINT 종료), 시뮬 `test_session_detach.sh` | c2d1af7 |
| 4 | 킬 스위치 | 변경 없음(기존 estop 이 토글: 키보드 `e` 는 반전, `/race/estop` 은 true/false, 켜지면 0 발행 + 출발 해제) | 런북 2-E 시연 절차(estop → 즉시 정지, release → 미출발, go → 재출발), 하드웨어 리모컨 모드 전환은 실차 확인 항목 | `KillSwitchToggle` 1건(시연 순서 고정) | d3fd826 |
| 5 | 재위치 추정 | `real/race/tools/set_initialpose.py`(신규): `start_pose.yaml` 의 `race_initial` 또는 `--pose x,y,yaw` 를 `/initialpose` 로 1회 전송, 정지 갱신 요청, 결과 pose·seed 거리·공분산을 selfcheck 한계와 비교해 PASS/WARN. 맵 원점 seed 거부 | 런북 2-D(뺐다가 같은 위치에 놓는 절차: status 의 pose 기록 → 재배치 → 전송 → release → go) | `InitialPoseTool` 2건(가짜 AMCL), `test_session_detach.sh` 의 실 AMCL 재seed 2건 | b6f0238 |

새 파일: `real/race/tools/overlay.sh`, `session.sh`, `racectl.py`, `set_initialpose.py`, `test_session_detach.sh`, 이 문서.
변경 파일: `docker/run_robot.sh`, `real/race/race_node_real.py`, `real/race/tests/test_real_v2.py`, `tests/test_safety.py`(FakeNode 에 `request_go`),
`real/race/tools/run_checks.sh`(새 스크립트 `bash -n`), `real/REAL_RUNBOOK.md`, `real/race/README.md`.

## 동작 변화(실차에서 체감되는 것)

- `go` 를 SELF CHECK 전에 치면 이전에는 조용히 예약됐으나, 이제 `go from keyboard ignored (initialized=False ...)` 로 거절된다.
  SELF CHECK 를 읽은 뒤 다시 보내면 된다.
- `/race/state` 토픽과 `/race/go` 구독이 추가됐다. `/race/estop` 동작은 그대로.
- `--manual-mode-confirmed` 없이는 real-v2.2 와 같은 거부 동작이다.
- 런북의 모든 장기 실행 명령이 `session.sh` 를 거친다. 직접 실행도 여전히 된다.

## 검증

- 순수 검사 `bash real/race/tools/run_checks.sh`: 6 스위트 PASS(test_real_v2 29건 포함), compileall, `bash -n`, `git diff --check`.
- 시뮬 detach 테스트 `bash real/race/tools/test_session_detach.sh` (Gazebo, AMCL 세션, race 세션, 런처 셸 `kill -9`):
  `logs/tmp/session_detach_v23`: 11/11 PASS — set_initialpose 재seed 2건(저장 자세 PASS, `--pose 0.3,0,0` 전송 뒤 AMCL 이 실제 위치로 복귀), 런처 셸 kill -9 뒤 노드 생존,
  racectl go → `state=run`, estop → `started=0 estop=1 cmd=0.00,0.00`, release → `state=wait started=0`, go → 재출발, 1랩 54.6 s 완주, 마지막 명령 (0.0, 0.0).
- Q1 3랩 회귀 `run_sim.sh v23_q1 --mode q1 --laps 3 --duration 420 --stall-timeout 8 --path-npz logs/tmp/preflight_heading_20261110_1601/artifacts/path.npz`:
  `logs/tmp/v23_q1`: 3랩 130.89 s (43.82 / 43.42 / 43.52), 독립 랩 3.00, 물리 접촉 없음(contact_free_certified), 독립 최대 정지 0.16 s,
  `depart_over_0_6_m` 0, `pass_run` true. 기준(real-v2.2 와 동일 코드 경로) 약 131 s 와 같다.
- 시뮬에서 확인하지 못한 것: tmux 백엔드(호스트·Gazebo 컨테이너 모두 tmux 없음, 로봇 이미지는 arm64 라 여기서 실행 불가). 로봇 1-B 에서
  `command -v tmux` 로 확인하고 없으면 setsid 경로를 쓴다. 실차 확인 항목: 하드웨어 리모컨 모드 전환 정지(2-E), `/limo_status` 유무(1-B).

## 다음 회차에 볼 것

- `racectl.py` 응답 시간(ssh 재접속 후 첫 명령은 DDS 발견 때문에 2–3 s 걸릴 수 있음).
- `set_initialpose.py` 후 seed 거리와 공분산이 2-D 기준(0.3 m, selfcheck 한계) 안인지.
- `session.sh` 로그 파일(`logs/tmp/sessions/`)은 gitignore 대상이므로 `push_robot_logs.sh --logs logs/tmp/sessions` 로 따로 올린다.
