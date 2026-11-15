# 상태 점검 — 실차 기준 소스와 저장소 상태

2026-11-12. 새 담당(Claude Code)이 코드 수정 전에 확인한 내용이다.
이전 작업자는 Claude Code 와 Codex 이며, Codex 가 마지막으로 `real-v1` 정리를 끝냈다.

## 1. 결론 요약

- **실차 기준 소스는 `real-v1` 태그(커밋 `e8f65cc`)다.** 태그 본문대로
  `logs/tmp/preflight_heading_20261110_1601` 고정본과 런타임 파일이 바이트 단위로 같다
  (`race_node_real.py`, `obstacles.py`, `racelib.py`, `precompute_real.py`, `first_drive_PRO.yaml`,
  `run_robot.sh`, `diaglib.py` 해시 직접 대조).
- Codex 가 요청받은 real-v1 정리는 **완료**됐다. 브랜치 `real-v1`, 주석 태그 `real-v1` 모두 origin 에
  push 돼 있고, `real/race/REAL_V1.md` 와 `real/race/release/real-v1/` 검증 자료가 들어 있다.
- `main`(`d4354fe`) 은 `sim-v4-candidate` 직후 상태로 origin 과 같다. main 작업 트리에는 Codex 가
  16:01 이후 실험(원시 scan 제동 guard, 계획 세대 무효화, sim 곡률 제한, 하네스 컨테이너 파라미터화)을
  **커밋하지 않은 채** 남겨 두었고, 그 실험본은 선정되지 않았다. 손실 방지를 위해 그 트리를 그대로
  `experiments-post-1601` 브랜치(`547c913`)에 커밋해 push 했다. 코드 변경은 없다.
- 이번 작업은 `real-v1` 에서 분기한 `real-v2-work` 브랜치에서 한다. Gazebo 컨테이너가
  `/home/wj/LIMO_GAZEBO/ws_limo_humble` 만 마운트하므로 시뮬 회귀는 이 작업 트리에서만 가능하다.
- 순수 테스트 5묶음(`run_checks.sh`)은 real-v1 에서 **모두 통과**했다.

## 2. git 상태

| 항목 | 값 |
|---|---|
| 원격 | `origin = https://github.com/wjchoi777/limo-roboracer-final.git`, **private**(API 404, PAT 필요) |
| main | 기말 저장소(`limo-roboracer-final`) 의 main 은 real-v3 계보 `7667b24` 로 교체됨. 이전 저장소는 `midterm` 원격으로 남아 있고 수정하지 않는다(`real/MIGRATION.md`) |
| real-v1 (branch, tag) | `e8f65cc` = origin/real-v1 = `refs/tags/real-v1^{}`. 같은 이름의 브랜치와 태그가 있어 `git` 이 "refname ambiguous" 경고를 낸다 |
| 다른 태그 | `midterm-final`, `sim-v1`, `sim-v2`, `sim-v3-candidate`(f2d3082), `sim-v4-candidate`(8a94256) 모두 push 됨 |
| 보존 브랜치 | `local-backup-1105`(건드리지 않음), `experiments-post-1601`(이번에 추가, push 됨) |
| 작업 트리 | `/home/wj/LIMO_GAZEBO/limo-roboracer-real-v1` 가 `real-v1` 브랜치 worktree. 본 저장소는 `real-v2-work` |
| 도커 이미지 | `wj7777/limo_race:latest` Docker Hub public, linux/arm64, 2026-11-05 push, pull 76회. 로컬 이미지 ID `3bcbf35f` |
| Gazebo 컨테이너 | `limo_gazebo_humble` Exited(137), 마운트는 `ws_limo_humble` 만 |

## 3. 실차 기준 소스 확정

`REAL_CAR_HANDOFF.md`(16:01 선정 근거)와 `REAL_V1.md` 가 가리키는 소스는 같다. 비교:

| 파일 | real-v2-work(=real-v1) | 1601 고정본 | main 더러운 트리(=experiments-post-1601) |
|---|---|---|---|
| `real/race/race_node_real.py` | `f9e87236…` | `f9e87236…` | `15f6e848…` (+514줄) |
| `real/race/obstacles.py` | `46e18a83…` | `46e18a83…` | `efff5ca2…` (+83줄) |
| `real/config/first_drive_PRO.yaml` | `2d94ea5e…` | `2d94ea5e…` | `3d147d9a…` |
| `real/race/racelib.py`, `precompute_real.py`, `docker/run_robot.sh`, `real/diag/diaglib.py` | 동일 | 동일 | 동일 |

16:01 이후 실험본은 REPORT_0K/PREFLIGHT_STATUS 가 기록한 대로 일부 시험에서 기록이 나빠졌고
(동적 0랩, 정적 20종 10/20 등) 선정되지 않았다. 문서와 다른 선택을 할 근거가 없으므로 **real-v1 을
기준으로 한다**.

## 4. Codex 리뷰 항목(1~16, K5) 대조

`REAL_V1.md` 2절의 표를 real-v1 코드로 다시 확인했다. 줄 번호는 real-v1 `race_node_real.py` 기준.

| # | 확인 위치 | 결과 |
|---|---|---|
| 1 정지 사유 > 최소속도, 계획 cap | `decide_speed` 288-333, `resolve_speed` 282 | 반영. 정지 사유가 있으면 0, 비유한 입력은 `nonfinite_input` |
| 2 SIGINT/SIGTERM 시 0 | `_on_term` 2447-2456(플래그만), `finally` 2519-2545(타이머 취소 후 0 발행 10+3회) | 반영 |
| 3 estop·해제 후 재출발 | `set_estop` 800-815(out_lock 안에서 started=False, 0 발행), `handle_keys` 1384 | 반영 |
| 4 계획/scan 신선도 | `plan_age_of` 276, `decide_speed` no_plan/plan_stale/scan_stale, `on_scan` 881-905 | 반영 |
| 5 계획 스냅샷 원자 교체 | `PlanSnapshot` 105-124, `plan_lock` 1151-1154, 제어는 `snap` 하나만 읽음 1564 | 반영 |
| 6 복귀 목표 실제 곡선 검사 | `rejoin_pick_target` 1777-1845, `rejoin_path_clear`, `rejoin_future_is_safe` 252 | 반영 |
| 7 rollout 추적 인덱스 | `obstacles.py` `rollout/rollout_fast(start_idx=)` 1096,1147 | 반영 |
| 8 scan 좌표·장착 TF | `laser_pose_at` 847, `resolve_lidar` 861, 실차에서 TF 없으면 selfcheck 실패 1261 | 반영 |
| 9 NaN/inf 차단 | `finite_cmd` 336, `publish_cmd` 1207 | 반영 |
| 10 후진 게이트 | `reverse_allowed` 154, `reverse_gate` 160, `main` 2438(race 거부), `stuck_tick` 1915 | 반영. 모든 모드 기본 off |
| 11 셀 중심·원점·threshold | `racelib.py` 63,185; `test_safety t_11` | 반영(11-c trinary threshold 는 의도적 미적용, REPORT_0I 2절) |
| 12 맵 해시 대조 | `load_bundle` 2359-2377 | 반영 |
| 13 모델 선택·필수 키 | `diaglib.detect_model` 81-104, `Session(drives=)` 154, `validate_safety_keys` 21 | 반영 |
| 14 진단 판정 | `quick_calib.finish_verdict` 16, `ackermann_test` signal→Abort 622 | 반영 |
| 15 컨테이너 재사용 검사 | `docker/run_robot.sh` 73-112 | 반영 |
| 16 후진 부호 라벨 | `reverse_steer` 147-151 | 반영 |
| K5 경로 verdict 게이트 | `load_bundle` 2345-2347 | 반영 |

빠진 항목은 없다. 11-c 는 측정(유령 장애물 0→8, 랩 3→0)으로 되돌린 결정이 유지된다.

## 5. 테스트 결과

real-v1 worktree 에서 `bash real/race/tools/run_checks.sh` 실행(호스트 /opt/ros/humble):

```
test_safety: PASS
test_obstacles: PASS
test_review_regressions: PASS
test_tracking_collision: PASS
test_preflight_tools: PASS
compileall, bash -n, git diff --check 통과
```

`tools/test_ros_faults.py`(실제 ROS 프로세스 25개 고장 주입)는 `--path-npz` 가 필요한 별도 도구다.
real-v1 기록 25/25 는 `release/real-v1/ROS_FAULTS_25.json` 에 보존돼 있다. 이번 점검에서는 재실행하지
않았고 3단계 회귀에서 돌린다.

## 6. 실차 관련 확인 사실(문서·코드에서)

- 실차에서 `--sim` 없이 실행하면 `use_sim_time` 설정 없음, `/clock` 구독 없음, 차체는 `body.length_m/width_m`
  (0.322×0.220), 라이다 장착은 `/tf_static` 에서 읽고 없으면 selfcheck 실패.
- `/limo_status` 메시지 타입은 노드 시작 시점에 토픽이 있어야 구독된다(700-705). 이후에 나타나면 재시작 필요.
- AMCL 은 `launch_amcl.py` 가 `map_server`/`amcl`/`lifecycle_manager` 를 setsid 자식으로 띄우고
  `--hold` 에서 Ctrl+C(KeyboardInterrupt)만 처리한다. SIGTERM 은 처리하지 않아 자식이 고아로 남을 수 있다.
- `.gitignore` 가 `logs/**/*.csv` 를 제외하므로 실차 `race_raw.csv` 는 그대로 add 되지 않는다.
- 랩 카운터는 최근접 인덱스 증분 누적(1534-1550)이며 시간 타당성 검사가 없다.
- README 의 모드 표는 `allow_reverse true` 로 적혀 있으나 코드와 설정은 모든 모드 false 다. README 는 또
  공용 드라이버 패치 적용을 권하는데 REAL_V1.md 방침은 미적용이다.

## 7. 이번 세션의 작업 방식

- 기준: `real-v1`. 작업 브랜치: `real-v2-work`(이 저장소). 완료 시 태그 `real-v2`(회귀가 기준보다 나쁘면
  `real-v2-candidate`). 태그와 같은 이름의 브랜치는 만들지 않는다.
- `main`, `complete/`, `local-backup-1105`, 기존 태그, 컨테이너·이미지는 건드리지 않는다.
- 시뮬은 `real/race/tools/run_sim.sh` 로만, 이 작업 트리에서 실행한다.
