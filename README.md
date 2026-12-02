# limo-roboracer-final

AgileX LIMO 실차 자율주행 스택 (ROS 2 Humble). `main` 이 실차 최종본이고(태그 `real-final-5`),
절차 전문은 [RUNBOOK.md](RUNBOOK.md), 구조·측정값·한계·결정 기록은 [NOTES.md](NOTES.md) 에 있다.

## 실습실 규칙 (이 규칙이 아래 모든 명령을 정한다)

- **실습은 로봇 화면에서 직접 한다.** 실습실 Wi-Fi 는 인터넷만 되고 노트북–로봇 통신이 막혀 ssh 가 안 된다.
- **코드는 `~/Documents` 안에만 둔다.** 매 실습마다 GitHub 에서 clone, Docker Hub 에서 pull 로 받아서 시작한다.
- **의존성 설치는 도커 컨테이너 안에서만 한다.** 호스트에 아무것도 설치하지 않는다.
- **회차가 끝나면 컨테이너·이미지·코드를 지운다.** 조교가 지우기도 한다.
- 카메라는 쓰지 않는다(CPU). bringup 에서 빼고 돈다.

## 기종

| | LIMO1 (연습, 4대) | LIMO PRO (시험, 1대) |
|---|---|---|
| 보드 / 계정 | Jetson Nano / `agilex` | Jetson Orin Nano / `wego` |
| 중계 노드 | **없음** — 드라이버가 `/cmd_vel` Twist 를 직접 받는다 | **있음** — `/cmd_vel` → `/limo/ack_cmd` |
| 설정 파일 | `real/config/default_LIMO1.yaml` | `real/config/robot.yaml` |
| 라이다 | 188빔, ±90°, 8 Hz, 0.1~12 m | 249빔, ±110°, 10 Hz, 0.01~64 m |
| 조향 한계(곡률) | 2.164 1/m | 2.233 1/m |

기종은 `/proc/device-tree/model` 로 자동 판별하고, 도커 안에서는 `-e LIMO_MODEL=` 으로 넘긴다.
설정·bringup·중계 유무·판정 기대값이 모두 거기서 갈린다.

## 실습 당일 명령

전문과 기종별 bringup 은 [RUNBOOK.md](RUNBOOK.md) 0절에 있다. 최소 형태만 옮기면:

### 매번 — 받아오기 (로봇 화면, 호스트 셸)

```bash
cd ~/Documents && git clone --branch main https://github.com/wjchoi777/limo-roboracer-final.git
```

`clone` 은 사용자 이름(`wjchoi777`)과 **비밀번호 칸에 토큰(PAT)** 을 물어본다.

```bash
sudo docker pull wj7777/limo_race:real-v3.6
```

### 매번 — bringup (셸 1)

LIMO1 은 조교 이미지 안에서, PRO 는 호스트에서 돈다. 어느 쪽이든 우리 launch 하나다.

```bash
ros2 launch ~/Documents/limo-roboracer-final/real/launch/bringup.launch.py
```

### 매번 — 점검 (셸 2)

```bash
python3 ~/Documents/limo-roboracer-final/real/diag/handover_check.py
```

### 매번 — 우리 컨테이너 (셸 3)

```bash
sudo docker run -it --rm --name limo_race --network host --privileged -v "$HOME:$HOME" -w "$HOME/Documents/limo-roboracer-final" -e LIMO_MODEL=LIMO1 wj7777/limo_race:real-v3.6 bash
```

PRO 는 `-e LIMO_MODEL=PRO` 로 바꾼다. 들어가면 매번:

```bash
source /opt/ros/humble/setup.bash && source real/race/tools/overlay.sh
```

### 순서대로 (컨테이너 셸)

```bash
ros2 launch real/launch/checkup.launch.py     # 바퀴 띄우고. 1회차만
ros2 launch real/launch/mapping.launch.py     # 리모컨으로 한 바퀴 → Ctrl+C 한 번
ros2 launch real/launch/race.launch.py        # 주행. 이 터미널을 그대로 둔다
```

### 주행 터미널에서 (단어 + Enter)

| 하고 싶은 것 | 치는 단어 |
|---|---|
| 출발 | `go` |
| 비상정지 | `stop` |
| 비상정지 해제 | `clear` |
| 위치 재설정 | `pose` |

종료는 Ctrl+C 한 번이다(정지 명령을 보낸 뒤 끝난다).

### 회차가 끝나면

```bash
sudo docker rm -f limo_race && sudo docker rmi wj7777/limo_race:real-v3.6 && rm -rf ~/Documents/limo-roboracer-final
```

## 폴더 구조

| 경로 | 내용 |
|---|---|
| `real/launch/` | bringup·점검·매핑·주행 launch |
| `real/config/` | 기종별 설정 (`robot.yaml` = PRO, `default_LIMO1.yaml` = LIMO1) |
| `real/diag/` | 차 받을 때 점검, 보정, 부하 기록 |
| `real/race/` | 매핑·경로·위치추정·장애물·플래너·제어·중계 |
| `real/race/tests/` | 단위 검사 (`real/race/tools/run_checks.sh` 가 전부 돌린다) |
| `real/race/sim_worlds/` | 시뮬 전용 world 생성과 실차 라이다 재현 필터 |
| `docker/` | 우리 이미지 |
