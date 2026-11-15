# limo-roboracer-final

LIMO / RoboRacer Gazebo (ROS 2 Humble) 기말 워크스페이스.
실차 운영은 [real/REAL_RUNBOOK.md](real/REAL_RUNBOOK.md), 실차 기준 태그는 `real-v3.2`(실행 방식 단순화: launch 3개 + `ros2 topic pub` 4줄, 설정 파일 하나. 주행 코드·설정값은 `real-v3.1` 과 같다 — [real/REPORT_SIMPLE_OPS.md](real/REPORT_SIMPLE_OPS.md)).
중간시험 저장소(`limo-roboracer-midterm`) 에서 이 저장소로 옮긴 경위는 [real/MIGRATION.md](real/MIGRATION.md).

아래는 중간시험 당시의 기록이다.
- 시험 당일 절차: [docs/EXAM_PROCEDURE.md](docs/EXAM_PROCEDURE.md)
- 알고리즘과 파라미터: [docs/SYSTEM_OVERVIEW.md](docs/SYSTEM_OVERVIEW.md)
- 성적과 남은 위험: [docs/RESULTS_AND_RISKS.md](docs/RESULTS_AND_RISKS.md)

## 시험 실행 순서

맵(`maps/`)과 `complete/global_path.npz` 는 저장소에 **없습니다**. 규정상 시험장에서 매핑부터 다시 만듭니다.
옛 맵과 옛 패스는 `/home/wj/LIMO_GAZEBO_old_maps/` 로 옮겨뒀습니다.

요약: 시뮬 실행 → `python3 complete/mapping.py` → teleop 한 바퀴 → Ctrl+C(궤적·맵 자동 저장)
→ `python3 complete/precompute_path.py` → `python3 complete/race_node.py` → `go`

명령어 전문은 [docs/EXAM_PROCEDURE.md](docs/EXAM_PROCEDURE.md) 에 있습니다.

## 기록

### Q1 — 장애물 없는 트랙 1랩

- 옛 맵(`spawn_y:=0.48` 주행): 800 points, 길이 43.28 m, 랩 43.9 ~ 45.2 s
- 2026-10-15 리허설, 새 맵 + 기본 스폰: 길이 42.85 m, 랩 43.96 s (2회 동일), 충돌 0
- 패스 로드 0.06 s, 노드 기동 0.21 s
- 실행: `complete/race_node.py` + `roboracer_sim.launch.py` (스폰 인자 없음)

### 경로 생성 — 주행 궤적 시드 + 후보 자동 선택 (2026-10-16)

`complete/mapping.py` 가 Cartographer 와 함께 `/odom` 을 기록하고, Ctrl+C 시 맵·궤적 저장과
경로 생성까지 자동으로 잇습니다. `precompute_path.py` 는 그 궤적을 시드로 삼아
3가지 변형(평활화 15/0/25 × 재중심화 2/2/3)으로 경로를 만들고 차체 여유·곡률·랩타임
순으로 가장 좋은 것을 고른 뒤 **PASS / RETRY** 를 출력합니다.

| 맵 | 선택된 경로 차체 여유 | max \|kappa\| | 판정 |
|---|---|---|---|
| n1 | 0.093 m | 2.11 | PASS |
| n2 | 0.130 m | 1.91 | PASS |
| n3 | 0.183 m | 1.62 | PASS |
| s1 (0.2 m/s 로 느리게 매핑) | 0.048 m | 70.6 | RETRY |

### 기록 (2026-10-16 최종 리허설)

| | 랩타임 | 벽 여유 | 장애물 여유 | 접촉 |
|---|---|---|---|---|
| Q1 ×2 | 44.54 s | 0.056 / 0.067 m | — | 0 |
| Q2 ×2 | 46.82 s | 0.056 / 0.050 m | 0.009 / 0.015 m | **0** |

장애물 월드 8개 ×2 = 16회 중 14회 완주, **18회 전부 장애물 접촉 0**. 준비 4분 36초.

### 알려진 한계

`test_e_3obs_newpos` 만 기본 스폰에서 통과하지 못합니다(비결정적).
그 지점은 좌우 여유가 −1.5 cm / +0.2 cm 로 안전 통과 폭이 없습니다.
나머지 7개 월드는 모두 접촉 0 으로 완주합니다.
자세한 근거는 [docs/RESULTS_AND_RISKS.md](docs/RESULTS_AND_RISKS.md).

## 주요 파일

- `complete/race_node.py` — 시험용 주행 노드
- `complete/mapping.py` — Cartographer + 주행 궤적 기록, Ctrl+C 시 맵·궤적 자동 저장
- `complete/precompute_path.py` — 매핑 뒤 글로벌 패스 생성 (`complete/global_path.npz`)
- `complete/fastdds_udp.xml` — Fast DDS UDP 전용 프로파일
- `maps/` — 비어 있음, 시험장에서 매핑 결과가 들어갈 자리. `worlds_q2/` — Q2 월드
- `src/limo_ros2/limo_car/rviz/race.rviz` — 주행용 RViz 설정

## 저장소에서 빠진 것

- `build/`, `install/`, `log/` — 컨테이너에서 재빌드
- `src/limo_ros2/**/meshes/` — 약 200 MB (52 MB `limo_base.dae` 2개 포함). 시뮬 실행 전 upstream limo_ros2 에서 받아야 합니다.
- 최고 기록 맵·경로 1세트는 `/home/wj/LIMO_GAZEBO_old_maps/best/` 에 보관
