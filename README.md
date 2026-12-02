# limo-roboracer-final

AgileX LIMO 실차 자율주행 스택 (ROS 2 Humble). 배포 브랜치는 `main`, 태그는 `real-final-6`다.
실제 라이다 수신·매핑 품질·실차 주행 검증은 현장에서 남아 있다.

로봇 화면에서 이미지 받기와 bringup을 실행하고, 같은 폰 핫스팟에 연결한 노트북 SSH에서
우리 Docker·매핑·주행을 실행한다. 전체 명령은 [RUNBOOK.md](RUNBOOK.md)를 따른다.
기종별 드라이버 워크스페이스는 컨테이너 안에서도 직접 source한다.

```bash
cd ~/Documents && git clone --single-branch --branch main https://github.com/wjchoi777/limo-roboracer-final.git
```

매핑은 `ros2 launch real/launch/mapping.launch.py`, 주행은
`ros2 launch real/launch/race.launch.py`다. 기본 맵은 `track`, PRO 속도 상한은 1.0 m/s다.
이번 매핑의 맵과 궤적으로 새 경로를 생성해 PASS일 때만 출발할 수 있다.
새 매핑이나 경로 생성이 실패하면 이전 파일로 출발하지 않는다.

구조·측정값·한계·결정 기록은 [NOTES.md](NOTES.md)에 있다.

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
