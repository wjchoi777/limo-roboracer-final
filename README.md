# limo-roboracer-final

AgileX LIMO 실차 자율주행 스택 (ROS 2 Humble). 배포 브랜치는 `main`, 최신 태그는 `real-final-17`다.
실제 라이다 수신·매핑 품질·실차 주행 검증은 현장에서 남아 있다.

시험 당일은 로봇 화면과 무선 키보드만 쓰고 네 단어로 끝낸다 — `i` → `rr` → `go` → `bye`.
기종(PRO · LIMO1)은 명령이 보드에서 스스로 판별한다. 첫 줄은 이것이고, 나머지는
[RUNBOOK.md](RUNBOOK.md) 0절을 따른다.

```bash
git clone --depth 1 https://github.com/wjchoi777/limo-roboracer-final ~/Documents/limo-roboracer-final && ~/Documents/limo-roboracer-final/i
```

`i` 가 `~/.bashrc` 에 `source .../sc.sh` 한 줄을 넣고 `sp`(저장소 갱신 + 기종 이미지 + 맵 설치)를
돌린다. 그 뒤 `rr` 한 단어가 정리·bringup·통신 점검·경로·주행까지 한 창에서 처리하고, 출발은
그 창에 `go`, 정리는 `bye` 다. 기종별 드라이버 워크스페이스는 컨테이너 안에서도 직접 source한다.

매핑은 `ros2 launch real/launch/mapping.launch.py`, 주행은
`ros2 launch real/launch/race.launch.py`다. 기본 맵은 `track`, PRO 속도 상한은 1.0 m/s다.
이번 매핑의 맵과 궤적으로 새 경로를 생성해 PASS일 때만 출발할 수 있다.
새 매핑이나 경로 생성이 실패하면 이전 파일로 출발하지 않는다.

구조·측정값·한계·결정 기록은 [NOTES.md](NOTES.md)에 있다.

### 위치추정 (real-final-17)

PRO 설정은 `race.localization.mode: tracker` 다. `rr` 이 AMCL 대신 `real/race/local_tracker.py` 를 띄운다:
출발 자세(레이저 탐색 또는 RViz 2D Pose Estimate)에서 시작해 odom 예측 주변 ±0.20 m·±0.18 rad 안에서만
스캔을 지도에 맞추므로, 폭 1 m 고리 트랙에서 AMCL 처럼 닮은 구간으로 점프하지 않는다.
주행 중에는 0.5 m 넘게 떨어진 `/initialpose` 를 받지 않는다(정지·비상정지 중에는 받는다).
현장에서 이상하면 `real/config/robot.yaml` 의 `mode: tracker` 를 `mode: amcl` 로 바꾸면 이전 방식이다.

## 폴더 구조

| 경로 | 내용 |
|---|---|
| `real/launch/` | bringup·매핑·주행 launch |
| `real/config/` | 기종별 설정 두 개 |
| `real/diag/diaglib.py` | 기종 판별·설정 로딩·로그 디렉터리·정지 명령 |
| `real/race/` | 매핑, 전역 경로, 위치추정, 장애물, 충돌 검사, 플래너, 제어, 중계 |
| `real/race/cpp/` | 스캔 정렬 C++ (설정 `race.obs2.align.cpp: 1` 일 때만) |
| `real/race/sim_worlds/` | 시뮬 world 생성과 실차 라이다 재현 필터 |
| `real/race/tools/` | 시뮬 하네스, 상태 출력, 위치 재설정, 검사 실행 |
| `real/race/tests/` | 단위 검사 (`bash real/race/tools/run_checks.sh`) |
| `docker/` | 우리 이미지 |
