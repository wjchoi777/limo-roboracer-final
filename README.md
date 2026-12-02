# limo-roboracer-final

AgileX LIMO 실차 자율주행 스택 (ROS 2 Humble). 마지막 정식 태그는 `real-final-5`다.
현장 테스트 브랜치는 `field/real-final-6-20261202`이며 `real-final-6` 정식 태그는 현장 검증 뒤로 보류한다.
절차는 [RUNBOOK.md](RUNBOOK.md), 구조·측정값·한계·결정 기록은 [NOTES.md](NOTES.md) 에 있다.

## 실습실 규칙

- 실습은 **로봇 화면에서 직접** 한다 (실습실 Wi-Fi 는 노트북–로봇 통신을 막아 ssh 가 안 된다).
- 코드는 **`~/Documents` 안에만**. 매번 GitHub clone + Docker Hub pull.
- 의존성 설치는 **도커 안에서만**. 끝나면 컨테이너·이미지·코드를 지운다.
- 카메라는 쓰지 않는다.

## 기종은 스스로 판별한다

| | LIMO1 (연습) | LIMO PRO (시험) |
|---|---|---|
| 보드 | Jetson Nano | Jetson Orin Nano |
| 중계 노드 | **없음** — 드라이버가 `/cmd_vel` Twist 를 직접 받는다 | **있음** — `/cmd_vel` → `/limo/ack_cmd` |
| 설정 | `real/config/default_LIMO1.yaml` | `real/config/robot.yaml` |
| 조향 한계(곡률) | 2.164 1/m | 2.233 1/m |
| 라이다 | 188빔 ±90° 8 Hz 0.1~12 m | 249빔 ±110° 10 Hz 0.01~64 m |
| bringup 이 도는 곳 | 조교 이미지 컨테이너 안 | 호스트 |

보드를 읽어 정하고, 못 읽으면 추측하지 않고 이유와 다음 행동을 찍고 거부한다.
그때만 `--model PRO`(또는 `LIMO1`) 혹은 `-e LIMO_MODEL=PRO` 를 준다.

## 실습 당일 (PRO) — 단계마다 한 줄

```bash
sudo docker pull wj7777/limo_race:real-v3.6
cd ~/Documents && git clone --single-branch --branch field/real-final-6-20261202 https://github.com/wjchoi777/limo-roboracer-final.git
source /opt/ros/humble/setup.bash && source ~/wego_ws/install/setup.bash && ros2 launch ~/Documents/limo-roboracer-final/real/launch/bringup.launch.py
sudo docker run -it --rm --name limo_race --network host --privileged -v "$HOME:$HOME" -w "$HOME/Documents/limo-roboracer-final" wj7777/limo_race:real-v3.6 bash
source /opt/ros/humble/setup.bash && source real/race/tools/overlay.sh
```

매핑부터는 [RUNBOOK.md](RUNBOOK.md)의 **PRO 6~7번**을 따른다.
새 map_name → 새 맵·궤적 → 새 경로 → PASS 검사 → 같은 이름으로 주행 준비 순서다.

LIMO1 은 3번 bringup 줄만 다르다 — [RUNBOOK.md](RUNBOOK.md) 의 LIMO1 쪽을 쓴다.
주행 터미널에 `go` / `stop` / `clear` / `pose` 를 치고 Enter 한다. 종료는 Ctrl+C 한 번.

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
