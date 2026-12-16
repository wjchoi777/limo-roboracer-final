# limo-roboracer-final

AgileX LIMO PRO 시험 주행 코드 (ROS 2 Humble). 아래 순서대로 로봇 터미널에 친다.

## 시험 순서 (복사해서 쓰기)

### 1. 코드 받기 — 와이파이 켠 상태, 한 번

처음이거나 `bye` 로 지운 뒤:

```bash
git clone https://github.com/wjchoi777/limo-roboracer-final ~/Documents/limo-roboracer-final
~/Documents/limo-roboracer-final/i
```

이미 받아 둔 차:

```bash
cd ~/Documents/limo-roboracer-final
git pull
sp
```

`sudo` 비밀번호를 물으면 넣는다. 마지막 줄이 `sp 실패: [맵]` 이어도 괜찮다(맵은 시험장에서 넣는다).
그다음 **터미널을 닫고 새로 연다**. 새 터미널에서 `sc` 를 치면 명령 목록이 나온다.

### 2. 시험장 — 와이파이 끄고

| 순서 | 할 일 | 칠 것 |
|---|---|---|
| 1 | 맵 `.yaml` + `.pgm` 을 `~/Downloads` 로 끌어다 놓고 USB 를 뺀다 | `xm` |
| 2 | 트랙 밖에서: RViz 에 출발선을 찍고 **시계 방향으로** 드래그 → `경로 저장 끝` | `xp` |
| 3 | 차를 출발선에 진행 방향으로 올린다 | `rr` |
| 4 | 새 터미널: **2D Pose Estimate** 로 차 자리·방향을 찍고 RViz 를 닫는다 | `rv` |
| 5 | `출발 준비 완료` 뒤 심판 신호에 3번 창에 | `go` |

```bash
xm
```

```bash
xp
```

```bash
rr
```

```bash
rv
```

```bash
go
```

### 3. 주행 중

- **비상정지 = 리모컨 켜기.** 리모컨을 끄면 키보드 없이 1초 뒤 스스로 다시 출발한다. 그러니 리모컨은 심판이 재시작을 허락한 순간에만 끈다(헤딩 변경 중에 끄지 않는다).
- 상대가 앞에 서 있고 우리 차가 1 m 안으로 다가가면 닿기 전에 리모컨을 켠다. 상대가 치워지면 끈다.
- 3번 창 키보드: `stop` 정지 · `clear` 해제 · `go` 출발 · `pose` 레이저로 자리 다시 찾기 · Ctrl+C 종료

### 4. 막히면

| 증상 | 할 것 |
|---|---|
| `xm` 이 "후보가 여러 개" | `xm ~/Downloads/<폴더이름>` |
| `xm: command not found` | `source ~/.bashrc` |
| `xp` 에서 2D Pose Estimate 를 찍어도 반응이 없다 | `xp` 는 그대로 두고 새 터미널에 아래 두 번째 줄 → 다시 찍는다 → `경로 저장 끝` 뒤 그 터미널 Ctrl+C |
| `REFUSING TO START … 지도 일치` | `rv` 로 차 자리를 다시 찍는다 (방향 10° 안쪽) |
| 경로를 잘못 만들었다 (방향 반대 등) | Ctrl+C 뒤 `xp` (이전 경로는 `maps/exam/old/` 로 옮겨진다) |
| 같은 맵으로 다시 달린다 | `rr` 부터 (경로는 남아 있다) |
| 반대편 출발선에서 출발 | 경로 그대로. 차를 진행 방향으로 놓고 `rr` → `rv` → `go` |
| 위치추정이 계속 이상하다 | 아래 한 줄 뒤 `rr` 부터 다시 (AMCL 로 되돌림) |

```bash
sed -i 's/^    mode: tracker$/    mode: amcl/' ~/Documents/limo-roboracer-final/real/config/robot.yaml
```

`xp` 클릭 무반응일 때 (새 터미널):

```bash
source /opt/ros/humble/setup.bash && ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id rviz_pick
```

`rv` 는 새 터미널에서 따로 `source` 없이 바로 친다(ROS 와 전송 설정을 스스로 맞춘다).

### 5. 끝나면

로그가 필요하면 `~/Documents/limo-roboracer-final/logs` 를 먼저 복사한다. `bye` 는 저장소 폴더까지 지운다(이미지는 남긴다).

```bash
bye
```

규정상 Docker 이미지도 지운다:

```bash
sudo docker rmi wj7777/limo_race:pro-humble
```

---

## 참고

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
