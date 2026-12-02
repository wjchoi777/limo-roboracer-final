# 실차 런북 — LIMO1 과 LIMO PRO, Roboracer 기말

**기준: 이 저장소의 `main`**(태그 `real-final-5`, 이미지 `wj7777/limo_race:real-v3.6`).
구조·측정값·한계·결정 기록은 `NOTES.md` 에 있다. 절차가 다르면 **이 문서를 따른다**.

## 실습실 규칙 — 모든 명령이 여기서 나온다

1. **실습은 로봇 화면에서 직접 한다.** 실습실 Wi-Fi 는 인터넷만 되고 노트북–로봇 통신이 막혀 **ssh 가 안 된다.**
2. **코드는 `~/Documents` 안에만 둔다.** 매 실습마다 GitHub clone + Docker Hub pull 로 받아서 시작한다.
3. **의존성 설치는 도커 컨테이너 안에서만.** 호스트에 아무것도 설치하지 않는다.
4. **회차가 끝나면 컨테이너·이미지·코드를 지운다.**
5. 카메라는 쓰지 않는다. bringup 에서 뺀다.

로봇 화면에서 하므로 창은 터미널 탭(또는 `tmux`)으로 나눈다. 셸은 세 개다 —
**셸 1 bringup**, **셸 2 점검**, **셸 3 우리 컨테이너(조작도 여기)**.

## 기종에 따라 갈리는 것

| | LIMO1 (연습) | LIMO PRO (시험) |
|---|---|---|
| 보드 / 계정 | Jetson Nano / `agilex` | Jetson Orin Nano / `wego` |
| 드라이버 | `limo_base` — **`/cmd_vel` Twist 를 직접 받는다** | `limo_ackerman_base` — `/limo/ack_cmd` |
| 중계 노드 | **없음** | **있음** (`real/race/ack_bridge.py`) |
| bringup 이 읽는 설정 | `real/config/default_LIMO1.yaml` | `real/config/robot.yaml` |
| 조향 한계 (곡률) | 2.164 1/m | 2.233 1/m |
| 라이다 | 188빔 ±90° 8 Hz 0.1~12 m | 249빔 ±110° 10 Hz 0.01~64 m |
| bringup 이 도는 곳 | 조교 이미지 컨테이너 안 | 호스트 |

기종은 `--model` → `LIMO_MODEL` → `/proc/device-tree/model` 순서로 정한다
(`real/diag/diaglib.py`). **도커 안에서는 `-e LIMO_MODEL=` 을 반드시 준다** — 컨테이너에서
device-tree 를 못 읽으면 `SIM` 으로 떨어지고, 그때는 추측해서 달리는 대신 **출발을 거부한다.**

## 조작은 주행 터미널에 단어를 치는 것뿐이다

| 하고 싶은 것 | 치는 단어 |
|---|---|
| 출발 | **`go`** |
| 비상정지 | **`stop`** |
| 비상정지 해제 | **`clear`** |
| 위치 재설정 | **`pose`** |

`출발 준비 완료` 가 찍히기 전에 친 `go` 는 기억해 두고 준비되면 출발한다. 모르는 입력은 무시하고 한 줄로 알려 준다.
종료는 **Ctrl+C** 한 번이다(정지 명령을 보낸 뒤 끝난다). `/race/go`·`/race/estop`·`/race/repose` 토픽도
그대로 받는다.

출발 위치 안전장치: 기동할 때 레이저로 차가 어디 있는지 먼저 찾고, 확실하지 않으면 추측하지 않고 저장된 출발 위치로 심는다.
**스캔이 지도와 맞지 않으면 `출발 준비 완료` 가 뜨지 않고 최대 180 s 기다린다** — 그 사이에 RViz 로 차가 있는 자리를
찍으면 그 자리에서 준비가 뜬다(12절).

**기본으로 꺼진 두 개의 스위치.** 꺼진 상태의 주행이 기준이고, 실차 측정값이 아래 조건을 넘었을 때만 켠다 — 2-A절과 11절.

| 스위치 | 설정 키 | 기본값 | 켜는 조건 |
|---|---|---|---|
| 명령 지연 보상 | `race.control.cmd_latency_s` | `0.0` (꺼짐) | 측정된 명령 지연이 **0.15 s 초과** |
| C++ 정렬 | `race.obs2.align.cpp` | `0` (파이썬) | Orin 에서 `plan_age_max` **0.8 s 초과** 또는 `scan_ms_max` 가 큼 |

---

## 0-A. 매 회차 처음에 치는 명령

**순서: 리모컨 끄기 → 받아오기 → bringup → 점검 → 컨테이너 → 매핑 → 주행 → 지우기.**
각 단계는 명령 한 줄이다.

### 0. 리모컨을 끈다 (먼저)

리모컨이 켜져 있으면 드라이버가 `control_mode 3` 으로 올라가 **우리 명령을 전부 무시한다**(실차 확인).
매핑은 리모컨으로 밀어야 하므로 **매핑할 때만 켜고 끝나면 다시 끈다**.

### 1. 우리 코드를 받는다 (셸 1, 호스트)

```bash
cd ~/Documents && git clone --branch main https://github.com/wjchoi777/limo-roboracer-final.git
```

사용자 이름은 `wjchoi777`, **비밀번호 칸에 토큰(PAT)을 붙여 넣는다.** 입력은 화면에 보이지 않고
어디에도 저장되지 않는다(자격 증명 도우미를 쓰지 않는다).

### 2. 우리 이미지를 받는다 (셸 1)

```bash
sudo docker pull wj7777/limo_race:real-v3.6
```

도커 명령은 **전부 `sudo`** 다 — 로봇 계정은 docker 그룹이 아니다.

### 3. bringup (셸 1) — 기종에 따라 한 가지만

우리 bringup 은 수업 `teleop_launch.py` 의 여섯 구성 중 **카메라 둘(`astra_camera`, `camera_tilt`)을 빼고
넷(URDF, 드라이버, ydlidar, EKF)만** 켠다. 공용 launch 와 공용 드라이버는 **고치지 않는다.**

**LIMO1 — 조교 이미지 안에서 (의존성이 거기 있다)**

```bash
sudo docker pull yspark98/limo1_humble:latest
```

```bash
sudo docker run -it --rm --name limo_humble --network host --privileged --device=/dev/ttyTHS1:/dev/ttyTHS1 --device=/dev/ttyUSB0:/dev/ttyUSB0 -v /dev/bus/usb:/dev/bus/usb -v "$HOME/Documents:/work" -e LIMO_MODEL=LIMO1 yspark98/limo1_humble:latest bash
```

`~/Documents` 를 컨테이너의 `/work` 로 올린다(계정 이름에 기대지 않는다). 컨테이너 안에서
수업 워크스페이스를 overlay 하고 우리 bringup 을 띄운다 — 두 줄이다:

```bash
source /work/limo_basic_ws/install/setup.bash
```

```bash
ros2 launch /work/limo-roboracer-final/real/launch/bringup.launch.py
```

수업 워크스페이스 이름이 다르면 `ls /work` 로 보고 그 이름을 쓴다. `install/setup.bash` 가 없으면
아직 빌드되지 않은 것이고, 빌드는 **이 컨테이너 안에서** 하는 수업 단계다(호스트에 설치하지 않는다).

**PRO — 호스트에서**

```bash
source /opt/ros/humble/setup.bash && source ~/agilex_ws/install/setup.bash 2>/dev/null || source ~/limo_ws/install/setup.bash
```

```bash
ros2 launch ~/Documents/limo-roboracer-final/real/launch/bringup.launch.py
```

**두 기종 공통.** 맨 위에 **기종과 무엇을 찾았는지** 한 블록으로 찍힌다(드라이버 launch, 라이다 launch,
EKF 설정, URDF). 못 찾은 것이 있으면 **아무것도 켜지 않고** 찾는 방법과 지정 방법을 알려 준다.
그때는 경로를 직접 준다:

```bash
LIMO_DRIVER_LAUNCH=<드라이버 launch> LIMO_LIDAR_LAUNCH=<라이다 launch> LIMO_EKF_PARAMS=<ekf yaml> LIMO_URDF=<xacro> ros2 launch real/launch/bringup.launch.py
```

EKF 설정은 수업에서 `share/robot_localization/params/limo_ekf.yaml` 에 있고 bringup 이 거기를 먼저 본다.
인자로 일부만 끌 수도 있다: `urdf:=false`(이때는 `base_link -> laser_link` static TF 만 발행),
`ekf:=false`, `lidar:=false`, `driver:=false`.

**PRO 가 A 로 안 될 때의 백업**: `bash real/launch/bringup_switch.sh` — 수업 `teleop_launch.py` 를 띄우고
**찾은 `limo_base` PID 를 보여 준 뒤**(패턴 kill 은 하지 않는다) 그 PID 만 끄고 `limo_ackerman_base` 와
중계 노드를 켠다. LIMO1 에는 쓰지 않는다(바꿔치기할 드라이버가 없다).

결과는 두 기종 모두 `/scan`, `/odom`, `/imu`, `/odometry/filtered`(EKF, 30 Hz), `/limo_status`,
`odom -> base_link` TF 이고, **PRO 에만 `/cmd_vel` → `/limo/ack_cmd` 중계**가 더 붙는다.

### 4. 차 상태 점검 (셸 2, 차는 움직이지 않는다)

```bash
python3 ~/Documents/limo-roboracer-final/real/diag/handover_check.py
```

기종을 스스로 판별해 그 기종의 기대값으로 본다 — 계정·`ROS_DOMAIN_ID`·`/scan`·`/odom` 주기·EKF 출력·
**라이다 형상(빔 수·시야각·주기)**·`/cmd_vel` 수신자·`motion_mode`·`control_mode`·배터리, 그리고
PRO 에서만 중계 토픽. 각 줄에 **PASS/FAIL 과 다음 행동**이 찍힌다.
기종을 강제하려면 `--model LIMO1` 또는 `--model PRO` 를 준다.

`control_mode 3` 이면 리모컨이 켜져 있다는 뜻이다. `motion_mode` 가 1 이 아니면 Ackermann 모드가
아니다 — 소프트웨어로는 못 바꾼다.

### 5. 우리 컨테이너 (셸 3)

```bash
sudo docker run -it --rm --name limo_race --network host --privileged -v "$HOME:$HOME" -w "$HOME/Documents/limo-roboracer-final" -e LIMO_MODEL=LIMO1 -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" wj7777/limo_race:real-v3.6 bash
```

PRO 는 `-e LIMO_MODEL=PRO` 로 바꾼다. `ROS_DOMAIN_ID` 는 호스트와 **같아야** 토픽이 보인다.
들어가면 매번 이 한 줄부터:

```bash
source /opt/ros/humble/setup.bash && source real/race/tools/overlay.sh
```

`ros2 topic list` 에 `/scan`, `/odom`, `/odometry/filtered`, `/limo_status` 가 보여야 한다
(PRO 는 `/limo/ack_cmd` 도).

### 6. 순서대로 (셸 3)

```bash
ros2 launch real/launch/checkup.launch.py
```

```bash
ros2 launch real/launch/mapping.launch.py
```

```bash
ros2 launch real/launch/race.launch.py
```

점검은 **바퀴를 띄워 놓고** 1회차에만, 매핑은 **트랙이 바뀌었을 때만**(리모컨으로 한 바퀴 →
Ctrl+C 한 번), 주행 터미널은 **그대로 둔다**. `출발 준비 완료` 가 찍히면 `go` 를 치고 Enter 한다.

### 7. 회차가 끝나면 지운다 (셸 3 → 셸 1)

로그를 가져갈 것이 있으면 **지우기 전에** USB 로 복사한다(Wi-Fi 로는 못 가져간다).

```bash
cp -r ~/Documents/limo-roboracer-final/logs /media/$USER/<USB>/limo-logs-$(date +%m%d)
```

```bash
exit
```

```bash
sudo docker rm -f limo_race limo_humble 2>/dev/null; sudo docker rmi wj7777/limo_race:real-v3.6
```

```bash
rm -rf ~/Documents/limo-roboracer-final
```

조교 이미지(`yspark98/limo1_humble`)와 수업 워크스페이스는 조교 것이다 — **우리가 지우지 않는다.**

---

## 0-B. 시험 당일 (PRO) 최소 형태

리모컨은 끈 상태. 로봇 화면에서, 터미널 탭 세 개.

```bash
cd ~/Documents && git clone --branch main https://github.com/wjchoi777/limo-roboracer-final.git && sudo docker pull wj7777/limo_race:real-v3.6
```

```bash
source /opt/ros/humble/setup.bash && source ~/agilex_ws/install/setup.bash 2>/dev/null; ros2 launch ~/Documents/limo-roboracer-final/real/launch/bringup.launch.py
```

```bash
python3 ~/Documents/limo-roboracer-final/real/diag/handover_check.py
```

```bash
sudo docker run -it --rm --name limo_race --network host --privileged -v "$HOME:$HOME" -w "$HOME/Documents/limo-roboracer-final" -e LIMO_MODEL=PRO wj7777/limo_race:real-v3.6 bash
```

```bash
source /opt/ros/humble/setup.bash && source real/race/tools/overlay.sh && ros2 launch real/launch/race.launch.py
```

그 다음은 **이 터미널에서** `출발 준비 완료` 를 보고 `go` 를 치면 된다.
트랙이 바뀌었으면 `race` 대신 `mapping.launch.py` 를 먼저 한 번 돌린다(매핑 동안만 리모컨을 켠다).

### 같은 터미널에서 조작 (단어 하나 + Enter)

```
go        출발
stop      비상정지 (즉시 0, 출발 상태도 풀린다)
clear     비상정지 해제 (해제만 한다. 차는 움직이지 않는다)
pose      위치 재설정 (차를 들어 옮긴 뒤, 저장된 출발 위치로 AMCL 재시드)
```

- 기동할 때 이 네 단어가 **한 줄로** 찍힌다. 단어를 치면 `[조작] 보냈다: 출발 (/race/go)` 처럼 확인이 찍힌다.
- 비상정지 뒤 재출발은 **`clear` → `go`** 두 단어다.
- **`출발 준비 완료` 전에 친 `go` 는 기억해 둔다.** 준비되면 `먼저 받아 둔 출발 신호로 출발한다` 가 찍히고 출발한다.
  그래서 launch 를 띄우고 바로 `go` 를 쳐 두어도 된다.
- 모르는 입력은 **무시한다**: `[조작] 모르는 입력: ... — 무시했다` 한 줄이 찍히고 그 다음 단어는 정상 동작한다.
  `go` 는 `g`·`start`, `stop` 은 `e`·`estop`, `clear` 는 `release`·`c`, `pose` 는 `repose`·`p` 로도 받는다.
- 위치 재설정은 **차가 멈춰 있을 때만** 받는다(출발 대기 또는 비상정지 상태). 주행 중에 치면
  `[위치 재설정] 거부: 주행 중에는 ...` 이 찍힌다 — 먼저 `stop` 을 친다. 주행 중 재시드는 위치가 튀어
  유령 장애물과 긴 정지를 만든다(시뮬에서 확인).
- `pose` 는 **저장된 출발 표시 위치**로 다시 심는다. 다른 자리에 놓았으면 부록 C 의
  `set_initialpose.py --pose x,y,yaw` 를 쓴다.
- 비상정지는 **터미널에 `estop ENGAGED` 와 `비상정지 1` 이 찍히는지 눈으로 확인한다.**
- 종료는 **Ctrl+C 한 번**이다. 정지 명령을 보낸 뒤 세 노드가 차례로 끝난다.
- 조작 입력이 어떤 이유로 죽어도 **주행과 안전 정지는 그대로다.** 그때는 한 줄로 알려 준다.
  같은 로봇 화면의 다른 탭에서 토픽으로도 보낼 수 있다:

```bash
ros2 topic pub --once /race/go std_msgs/msg/Bool "{data: true}"
```

---

## 1. 주행 launch 가 하는 일

`ros2 launch real/launch/race.launch.py` 한 줄이 다음을 순서대로 한다.

0. 그 터미널의 **조작 입력을 받기 시작한다**(`go`·`stop`·`clear`·`pose`). 기동 줄에 네 단어가 한 줄로 찍힌다.
   단어는 기존 `/race/go`·`/race/estop`·`/race/repose` 토픽으로 그대로 나가므로 노드들은 무엇이 보냈는지 구분하지 않는다.
1. `real/config/robot.yaml` 을 읽는다(설정 파일은 이 하나다). `light_stage` 가 3이면 그 사본을 만들어 쓴다.
2. 맵과 전역 경로(`real/race/maps/track/`)가 있는지 보고, 없으면 **매핑을 먼저 하라고 화면에 안내하고 끝낸다.**
3. `map_server` + `amcl` + `lifecycle_manager` 를 띄우고 **저장된 출발 위치(`start_pose.yaml`)로 자동 시드**한다.
4. 위치추정이 올라오면(실패하면 사유와 다음 행동을 찍고 끝낸다) 주행 노드와 상태 출력 노드를 띄운다.
4b. 기동할 때 **레이저로 차가 어디 있는지 먼저 찾는다**(12절). 찾으면 그 자리로 심고, 못 찾으면
   저장된 출발 위치로 심는다 — 그게 틀렸으면 아래 자가 점검이 막는다.
5. 주행 노드가 먼저 **위치추정 수렴**을 기다린다. 화면에 `위치추정 수렴 대기 N s: /amcl_pose ...` 가 1 초마다 찍히고,
   공분산이 한계 안에서 1.5 s 이상 유지되면 자가 점검(SELF CHECK)을 찍고 **출발 준비 완료** 를 띄운다.
   - 수렴하기 전에는 "출발 준비 완료" 가 나오지 않는다. 45 s 안에 수렴하지 않으면 사유와 다음 행동을 찍고 끝낸다.
   - **`go` 를 먼저 쳐 두어도 된다.** 주행 노드가 뜨기 전에 친 `go` 는 조작 입력이 들고 있다가 노드가 뜨면 보내고,
     수렴 전에 도착한 출발 신호는 노드가 기억해 두고 수렴 직후 자동으로 출발한다
     (비상정지가 걸려 있으면 출발하지 않는다).
6. 터미널에는 2 초마다 한 줄씩 상태가 찍힌다:
   `[상태] 주행 | 랩 2 | 비상정지 0 | 출발 1 | 명령 1.00,0.18 | 위치 8.302,1.246,1.578 | 경과 13.0 s`
   정지 사유는 `holding, stop reasons: ...` 줄로 함께 찍힌다.

기본값(인자를 하나도 주지 않았을 때): 맵 `track`, 통합 설정(frenet, v ≤ 1.0 m/s, a_lat ≤ 1.4, 후진 금지),
**랩 제한 없음**, 멈춰 있어도 노드를 끝내지 않음, 전체 상한 5400 s. 예선 Q1 → buffer → Q2 → buffer → Q3 와
본선 10랩이 **한 노드에서** 끝난다.

선택 인자(필요할 때만):

| 인자 | 뜻 | 쓸 때 |
|---|---|---|
| `speed_cap:=0.5` | 속도 상한을 내린다 | 규칙 하한 배치에서 반복해 끼일 때. 예선 전 과정에 같은 값을 쓴다 |
| `exam_log:=true` | 시험용 로그 수준(핵심 열만 2 Hz) | CPU 가 빠듯할 때. 연습 기록은 줄어든다 |
| `map_name:=<이름>` | 다른 맵 | 맵을 두 개 만들어 비교할 때 |
| `timeout:=<초>` | 전체 상한 | 기본 5400 s 로 충분하다 |

끝낼 때는 그 터미널에서 **Ctrl+C 한 번**. 주행 노드가 0 을 발행하고 AMCL 까지 같이 내려간다.
조작 입력은 이 launch 과정 안에서 돌고, **죽어도 주행 노드와 안전 정지에는 영향이 없다**(그때는 다른 탭에서 토픽으로 보낸다).

---

## 1-A. bringup 과 중계 노드가 하는 일

실차 드라이버는 **두 개의 실행 파일**이고 같은 시리얼(`/dev/ttylimo`)을 쓰므로 **동시에 켤 수 없다.**

| 실행 파일 | 명령 토픽 | `/odom` | 수업에서 |
|---|---|---|---|
| `limo_base` (teleop_launch 안) | `/cmd_vel` (Twist) | **내지 않는다**(Ackermann 모드에서 `publishOdometry` 가 4WD·메카넘만 처리) | 4WD·메카넘용 |
| **`limo_ackerman_base`** | **`/limo/ack_cmd`** (`ackermann_msgs/msg/AckermannDrive`) | **50 Hz** | **Ackermann 필수(우리 쪽)** |

그래서 우리 bringup 은 `limo_ackerman_base`(노드 namespace `/limo`, `pub_odom_tf False`)와
**중계 노드 `twist_to_ack`** 를 함께 띄운다. 주행 코드는 그대로 `/cmd_vel` 에 Twist 를 낸다.

**중계 변환** (`real/race/ack_bridge.py`, 수업 `ackermann_twist_adapter.py` 와 같은 식):

```
speed          = clamp(linear.x, ±1.0 m/s)
steering_angle = clamp(atan(0.2 * angular.z / |speed|), ±0.42 rad) * sign(speed)
```

- `steering_angle` **양수 = 왼쪽**(실차 확인). 휠베이스 0.2 m, 조향 한계 0.42 rad 은 드라이버 상수다.
- **`speed` 가 0 에 가까우면 조향도 0** 을 낸다(Ackermann 차는 제자리 회전을 못 한다).
- **NaN·inf 는 정지**(speed 0, 조향 0)로 바꾼다.
- 주행 노드의 모든 정지(비상정지·종료·데이터 끊김)는 `/cmd_vel` 에 0 으로 나가고, 중계는 그것을 **그대로 speed 0** 으로 보낸다.
- 중계는 **50 Hz 로 마지막 명령을 계속 다시 보낸다.** `/cmd_vel` 이 **0.3 s** 넘게 끊기면 **speed 0** 을 보내고
  한 줄로 알려 준다. 종료할 때도 0.6 s 동안 0 을 반복해서 보낸다.
- 중계를 강제로 죽이면(`kill -9`) 드라이버가 마지막 명령을 들고 있을 수 있다. **Ctrl+C(SIGINT) 로 끈다.**
  설정은 `robot.yaml` 의 `bridge:`(`rate_hz`, `input_timeout_s`, `exit_zero_s`)와 `topics.ack_cmd` 에 있다.

**EKF 토픽.** 실차 EKF 는 `/odometry/filtered` 로 낸다(수업 bringup 의 `ekf_node`). 설정은 두 이름을 모두 받는다
(`topics.odom_filtered: /odometry/filtered`, `topics.odom_filtered_alt: /odom/filtered`) — 있는 쪽을 쓰고,
둘 다 없으면 `/odom` 으로 떨어지면서 한 줄로 알려 준다. `odom -> base_link` TF 는 EKF 가 낸다.

---

## 2. 처음 점검 launch (바퀴를 띄우고)

```bash
ros2 launch real/launch/checkup.launch.py
```

받침대에 올려 바퀴를 띄우고, 물리 비상정지 담당자를 세운 뒤 실행한다. 10 초 카운트다운 뒤 바퀴를 0.2 m/s 로 돌린다.
차가 바닥에 있으면 그 사이에 Ctrl+C.

점검하고 PASS/FAIL 로 요약하는 항목:

| 항목 | 통과 기준 |
|---|---|
| 라이다 `/scan` 수신 | frame_id 와 빔 수가 보인다 |
| `base_link` → 라이다 TF | 변환이 있다 |
| `odom` → `base_link` 단일 발행 | stamp 역행 0 |
| `/limo_status` motion_mode | 1 (Ackermann). 토픽이 없으면 WARN + 수동 확인 절차 안내 |
| 전진 명령에 바퀴가 돈다 | 실측 속도 > 0.05 m/s |
| 좌·우 조향이 모두 실현된다 | 좌·우 곡률이 둘 다 측정된다 |
| 0 명령에 멎는다 | 1 초 안에 정지 |

요약 맨 아래에 판정과 기록 경로가 찍힌다. FAIL 이 하나라도 있으면 **바닥 주행을 하지 않는다**(항목별 다음 행동이 함께 찍힌다).
센서만 보고 바퀴를 돌리지 않으려면 `skip_motion:=true`.

**리모컨(수동 모드) 확인은 이 단계에서 사람이 같이 한다** — 5절.

---

## 2-A. 실차 1회차 — 첫 바닥 주행 전후에 하는 네 가지 (처음 한 번만)

근거는 시뮬 스트레스 시험(`NOTES.md`, 주행 60회, 접촉 0, 실패는 전부 "끼여서 5 s 이상 정지")이다.
시뮬이 측정한 한계 안에 실차가 들어오는지를 보는 절차다. **2절의 처음 점검이 PASS 한 뒤에 하고**, 순서는 1 → 2 → 3 → 4 다
(1·2 는 바퀴를 띄운 채, 3·4 는 바닥에서). **측정 전에는 `real/config/robot.yaml` 을 바꾸지 않는다.**

| 순위 | 위험 | 시뮬에서 무해 | 무너지는 값 |
|---|---|---|---|
| 1 | 명령 지연 | 0.16 s | 0.20 s 부터 붕괴, 0.25 s 완전 실패 |
| 2 | 라이다 거리 잡음 → 유령 장애물 | σ 0.04 m | σ 0.06 m 에서 정적 world 전멸 |
| 3 | 휠 오돔 드리프트 | 슬립 4% | 슬립 8% + 요 12% 에서 정적 절반 실패 |
| 4 | 스캔 주기 | 5.33 Hz | 4 Hz 에서 기동 거부 |

네 항목 모두 **로봇 화면의 컨테이너 셸**에서 친다. 주행 launch 를 쓰는 3·4번은 **그 launch 터미널에서**
`go`·`stop` 을 치면 된다(0-B 의 네 단어).

### 2-A-1. 명령 지연 측정 (바퀴 띄우고, 가장 먼저)

```bash
python3 real/diag/ackermann_test.py --stand --latency-only --yes
python3 real/diag/ackermann_test.py --stand --latency-only --latency-load $(nproc) --yes
```

0 → 0.2 m/s 스텝을 5회 반복하고, 매회 **명령 시작부터 `/odom` 속도가 0.02 m/s 를 넘기까지의 시간**을 잰다.
두 번째 줄은 코어 수만큼 바쁜 프로세스를 띄운 채 같은 측정을 한다.
요약은 `logs/<model>_<host>_<stamp>/ackermann_test.md` **0절**에 중간값·최댓값과 판정으로 찍힌다.

| 측정된 중간값 (부하 측정 쪽이 큰 값을 쓴다) | 판정 | 할 일 |
|---|---|---|
| ≤ 0.15 s | 통과 | `robot.yaml` 그대로. `cmd_latency_s` 는 `0.0` |
| 0.15 ~ 0.20 s | 선택 | 시뮬에서 0.16 s 는 무해했다. 켜면 정적 2종을 내주므로 Q2 를 중시하면 끈 채로 간다 — `NOTES.md` |
| 0.20 ~ 0.25 s | **켠다** | 11절 1항의 한 줄. 정적 장애물이 약해지는 대가를 받아들인다 |
| > 0.25 s | 켜고 속도도 내린다 | 11절 1항 + `limits.speed_max_mps` 를 0.8 이하로. 노드가 경고를 한 줄 찍는다 |
| 5회 중 움직이지 않은 스텝이 있다 | 측정 실패 | 바퀴가 떠 있는지, `/odom` 이 오는지, 모터 드라이버 전원을 먼저 본다. 지연 판정에 쓰지 않는다 |
| 부하 측정이 무부하보다 0.05 s 이상 크다 | CPU 부족 신호 | 8절을 순서대로 적용하고(`align.cpp` → 카메라 없는 bringup → `exam_log:=true` → `light_stage: 3`) 다시 잰다 |

### 2-A-2. 스캔 주기 확인 (바퀴 띄운 채 이어서)

`race.selfcheck.scan_min_hz = 5.0` 이라 **5 Hz 밑이면 주행 노드가 아예 출발하지 않는다**(안전한 실패).

```bash
timeout 20 ros2 topic hz /scan
# 부하 상태에서 한 번 더: 주행 중 다른 셸에서
bash real/diag/jetson_load.sh ~/load.csv 60 2
```

| 보이는 값 | 판정 | 할 일 |
|---|---|---|
| ≥ 7 Hz | 통과 | 그대로 |
| 5 ~ 7 Hz | 주의 | 주행은 된다(5.33 Hz 에서 3랩 정상, 1랩만 +2 s). **먼저 11절 2항의 `align.cpp` 를 켜고** 8절로 CPU 를 비운다 |
| < 5 Hz | 실패 | 출발하지 못한다. 라이다 USB·전원과 bringup 을 보고, CPU 때문이면 `align.cpp` → 8절. 그래도 안 되면 `scan_min_hz` 를 내리지 말고 **왜 떨어지는지**를 고친다 |

주행 뒤에는 `race_node_real.json` 의 `scan_hz`(시뮬 참고값 7.8)와 `scan_cb_overruns`(0 이어야 한다)를 확인한다.

### 2-A-3. 빈 트랙 30초 유령 장애물 확인 (바닥, 장애물 없이)

거리 잡음은 **없는 장애물**을 만들고, 그것이 계획을 막아 끼임으로 이어진다(2순위 위험).
장애물 검출은 `go` 뒤에만 돌기 때문에 **세워 두고는 측정이 안 된다.** 속도 상한을 0.1 m/s 로 묶고 30 초 기어가게 해서 본다(약 3 m).

```bash
ros2 launch real/launch/race.launch.py speed_cap:=0.1 timeout:=60
```

같은 터미널에서 `출발 준비 완료` 뒤에 `go`, **30 초 뒤에 `stop`** 을 친다.

| 보는 값 | 통과 | 실패일 때 |
|---|---|---|
| 주행 로그의 `static tracks N (nearest ...)` 줄 | **한 줄도 없다** | 유령이 보인다. 라이다 창·반사체·유리벽을 먼저 치운다 |
| `race_node_real.json` 의 `tracks_seen` | **0** | 0 이 아니면 아래 순서로 하나씩 |
| `ghost_avoid_events` | **0** | 1 이상이면 유령이 회피까지 유발했다 — 반드시 잡고 넘어간다 |

실패 시 순서(하나씩, 매번 다시 30 초 측정):

1. 라이다 표면·고정 상태와 반사체(유리·금속·검은 천) 제거. **대부분 여기서 끝난다.**
2. `race.obs2.cluster_min_points` 4 → 6.
3. `race.obs2.confirm_frames` 3 → 4.
4. 그래도 남으면 라이다 자체를 의심한다(σ 0.06 m 급이면 정적 world 가 전멸한다). 교체 전까지 Q2 기대치를 낮춘다.

2·3 을 올리면 진짜 장애물의 검출도 그만큼 늦어진다. 유령이 0 이면 **올리지 않는다.**

### 2-A-4. 1랩 뒤 위치 오차·정렬 품질 확인 (바닥, 빈 트랙 1랩)

오돔 드리프트는 벽을 지우지 못하게 만들고, 그 벽 조각이 다시 유령 장애물이 된다(3순위 위험).
2-A-3 에 이어서 **같은 빈 트랙을 1랩** 돈다. 출발선 바닥에 마크를 먼저 붙인다.

```bash
ros2 launch real/launch/race.launch.py timeout:=180
```

같은 터미널에서 `출발 준비 완료` 뒤에 `go`, **1랩 뒤에 `stop`** 을 친다.

판정은 `logs/run_*/race_node_real.json`(요약은 같은 폴더의 `.md`)으로 한다.
실차에서 `loc_err_*` 는 `/odom` 기준이라 참값이 아니다 — **마크·정렬·재시드**로 본다.

| 보는 값 | 통과 | 실패일 때 |
|---|---|---|
| 1랩 뒤 차체가 마크에서 벗어난 거리(줄자) | < 0.3 m | 1-C 보정(바퀴 반경·휠베이스)이 틀렸다. `python3 real/diag/quick_calib.py --floor` 를 다시 하고 `vehicle.wheelbase_m`·`track_m` 을 맞춘다 |
| `align.applied_frac` | ≤ 0.35 (시뮬 깨끗한 주행 0.17~0.21) | 매 프레임 보정이 들어간다 = 자세가 계속 밀린다. 위와 같이 보정부터 다시 |
| `align.quality_mean` | ≤ 0.25 (시뮬 0.155~0.168) | 같음. 벽이 깨끗하게 지워지지 않는다는 뜻이다 |
| `reseed_events` | 0 (1회는 허용) | 시뮬에서도 1회는 나온다(그 랩이 +2 s 느려진다). **2회 이상**이면 맵·출발 자세·라이다 최대거리(8 m)를 본다 |
| 출발 전 `지도 일치` | < 0.14 m (맞는 자세 0.05~0.06 m) | 넘으면 출발 준비가 뜨지 않는다 — 12절 |
| `plan_age_max` | < 0.8 s | **0.8 s 를 넘으면 11절 2항의 `align.cpp` 를 가장 먼저 켠다**, 그 다음 8절 |
| `scan_ms_max` | 작을수록 좋다(시뮬 파이썬 58 ms, C++ 9 ms) | 수십 ms 대이고 `plan_age_max` 도 크면 `align.cpp` 를 켠다 |
| `max_stop_s` | < 1.0 s (시뮬 0.2~0.9) | 5 s 를 넘으면 규칙상 실패다. 로그에서 멈춘 이유(`stop reasons`)를 먼저 읽는다 |
| 접촉 | 0 | 접촉이 있으면 즉시 멈추고 속도를 내린다. 시뮬 60회에서 접촉은 0이었다 |

### 2-A-5. 네 항목이 끝난 뒤

| 결과 | 들고 갈 설정 |
|---|---|
| 1~4 전부 통과 | `robot.yaml` 그대로. 두 스위치는 꺼진 채로 둔다 |
| 1 만 실패(지연 > 0.15 s) | 11절 1항. 정적 장애물에서 손해를 본다는 것을 알고 간다 |
| `plan_age_max` 0.8 s 초과 또는 `scan_ms_max` 가 큼 | 11절 2항. 랩타임을 깎지 않는 유일한 수단이다 |
| 3 또는 4 실패 | **Q2(정적 장애물)를 먼저 포기하지 말고 하드웨어부터 고친다.** 잡음·드리프트는 설정으로 덮을 수 없다는 것이 시뮬 측정 결과다 |
| 2 실패(스캔 주기) | 출발 자체가 막힌다. CPU → 라이다 순서로 본다. CPU 라면 11절 2항이 가장 먼저다 |

측정값은 그날 10절 기록과 함께 남긴다.

---

## 3. 매핑 launch

```bash
ros2 launch real/launch/mapping.launch.py
```

1. 출발 위치·방향을 바닥에 테이프로 표시한다(이후 모든 AMCL 초기 위치가 된다).
2. 리모컨으로 **0.2~0.3 m/s 로 천천히 한 바퀴** 돈다. 벽에서 0.5 m 이상 떨어져 돈다.
3. 한 바퀴가 끝나면 그 터미널에서 **Ctrl+C 를 한 번만** 누른다.
4. 그 뒤 맵 저장 → 전역 경로 계산이 이어진다. **끝날 때까지 기다린다**(x86 측정 10.5 s, Orin 환산 35~55 s).
   Ctrl+C 를 두 번 누르면 경로 계산이 끊긴다.
5. 끝에 **PASS / WARN / FAIL** 과 다음 행동이 찍힌다. 맵은 `real/race/maps/track/` 에,
   보고서는 `logs/run_*/mapping_real.md` 와 `precompute_real.md` 에 남는다.
   **경로 판정이 WARN 이면 PASS 라고 찍지 않는다** — `!!!!` 줄과 함께 사유가 나오고 **그대로 주행하지 말고
   다시 매핑하라고** 안내한다(`real-final-3` 에서 고쳤다. 그전에는 맵·경로 파일만 있으면 PASS 라고 찍었다).

**매핑 요령 (방 바닥이 아니라 트랙에서)**

- 트랙과 **같은 루프**를 한 바퀴만 돈다. 빠져나가거나 되돌아오면 경로 길이 검사가 걸린다.
- **통로 가운데**로 돈다. 벽에 붙으면 차체 여유가 0 으로 찍히고 경로가 WARN 이 된다.
- **0.2~0.3 m/s 로 천천히**. 빠르면 벽이 끊기고 곡률이 폭발한다(방 바닥 측정: max \|kappa\| 67~125, 여유 0).
- **출발점에 정확히 멈춘다.** 폐합 오차(`closure gap`)는 거기서 정해진다 — **0.3 m 이하**를 목표로 한다.
- 매핑 동안만 리모컨을 켜고, 끝나면 **다시 끈다**.

판정 기준: 경로 계산이 **`PASS`**(이게 가장 중요하다), `max |kappa|` ≤ 1.5, 차체 여유 ≥ 0.20 m,
궤적 폐합 오차 < 0.20 m, 벽이 끊김 없이 이어짐, 트랙 밖 큰 미지 영역 없음.
폐합 오차는 **마지막에 차를 세운 자리**로 정해진다 — 출발 표시에 맞춰 세우면 작아진다(시뮬에서 0.4 m 앞에
세웠을 때 0.43 m 였고, 그 맵으로도 경로 PASS·주행 정상이었다, `NOTES.md`).
떨어진 점 덩어리(사람·다른 차)는 `removed ... blobs` 줄로 자동 제거된다.

선택 인자:

| 인자 | 뜻 |
|---|---|
| `fast_path:=true` | 경로 계산을 빠른 설정으로 한다(Orin 에서 오래 걸릴 때). 길이·여유 차이는 7절 표 |
| `path_only:=true` | 매핑을 건너뛰고 저장된 맵에서 경로만 다시 만든다 |
| `duration:=90` | 지정한 초가 지나면 Ctrl+C 없이 스스로 끝낸다 |

맵 이름은 `track` 으로 고정이다. 차체 치수를 고쳤으면(`robot.yaml` 의 `body`) 경로를 반드시 다시 만든다
(`path_only:=true` 로 충분하다).

---

## 3-A. 매핑 결과는 한 폴더에 있다 — 다른 로봇으로 옮기기

매핑 launch 가 만드는 것은 **전부 `real/race/maps/<맵이름>/` 한 폴더**에 들어간다. 맵 이름은 `track` 으로 고정이므로
실차에서는 **`real/race/maps/track/`** 이다(시뮬은 `sim_track`). `map.yaml` 이 이미지를 `image: map.pgm` 처럼
**상대 경로**로 가리키므로 이 폴더는 그대로 옮겨도 된다.

| 파일 | 무엇 | 주행에 필요한가 |
|---|---|---|
| `map.yaml` | 해상도·원점·이미지 이름 | **필요** |
| `map.pgm` | 점유 격자 지도 | **필요** |
| `global_path.npz` | 전역 경로(+ 지도 해시, 차체 치수) | **필요** |
| `start_pose.yaml` | 저장된 출발 자세 (AMCL 시드와 `pose` 가 쓴다) | **필요** |
| `map_traj.npy` | 매핑 때 지나간 궤적. 경로를 **다시 만들 때** 입력 | 경로 재생성에만 |
| `map_traj_odom.npy` | 위 궤적의 odom 좌표 사본 | 진단용 |
| `map.pbstream` | cartographer 상태(약 5 MB). AMCL 주행에는 쓰지 않는다 | 아니다 |

### 옮기는 명령 (USB 로 두 줄)

실습실 Wi-Fi 로는 로봇끼리 통신이 안 되므로 `scp` 는 쓸 수 없다. USB 를 쓴다 — 보내는 로봇에서:

```bash
cp -r ~/Documents/limo-roboracer-final/real/race/maps/track /media/$USER/<USB>/track
```

받는 로봇에서:

```bash
cp -r /media/$USER/<USB>/track ~/Documents/limo-roboracer-final/real/race/maps/
```

- **폴더째로 옮긴다.** `global_path.npz` 에 지도 이미지의 SHA256 이 들어 있어서, 지도만 바꾸거나 경로만 바꾸면
  주행 노드가 `the map image changed since the path was built` 로 **출발을 거부한다.**
- 받는 쪽 경로는 **클론 디렉터리 안**이다. 컨테이너는 호스트 홈을 그대로 마운트하므로 호스트에 넣으면 컨테이너가 본다.
- 받는 로봇의 **차체 치수(`robot.yaml` 의 `body`)가 다르면 경로를 다시 만든다**(경로에 차체 폭이 들어가 있다):
  `ros2 launch real/launch/mapping.launch.py path_only:=true` — 맵은 그대로 두고 경로만 다시 만든다.
- 받은 뒤 확인: `ros2 launch real/launch/race.launch.py` 를 띄워 `SELF CHECK` 가 통과하는지 본다.
  출발 자세가 다른 자리면 12절대로 한다.

---

## 4. 설정 파일은 기종마다 하나다

| 기종 | 파일 | 누가 읽나 |
|---|---|---|
| PRO | `real/config/robot.yaml` | launch 전부, `handover_check`, 중계 노드 |
| LIMO1 | `real/config/default_LIMO1.yaml` | 같다 (기종 판별로 자동) |

두 파일은 **다음 여섯 값만 다르고 나머지는 글자까지 같다** — `model`, `description`,
`vehicle.max_inner_steer_rad`, `vehicle.max_central_steer_rad`, `vehicle.kappa_max_theoretical`,
`bridge.enable`. 라이다 기대값(`lidar:` 블록)도 기종마다 다르다. 한쪽을 고치면 **다른 쪽도 같이 고친다.**

맨 위 두 블록만 고친다. 나머지는 손대지 않는다.

```yaml
body:
  length_m: 0.322      # 줄자로 잰 차체 길이(앞바퀴 최대 조향 포함 외곽)
  width_m: 0.22        # 폭
  ...
  lidar_x_m: 0.103     # base_link 원점에서 라이다 중심까지 전방 거리 (URDF 값)
  lidar_z_m: -0.034    # 높이. TF 가 있으면 TF 를 쓰고 이 값은 대체값이다
light_stage: 2         # 계산량 단계. 2 = 기본, 3 = CPU 가 모자랄 때만
```

`vehicle` 블록은 **공용 드라이버 소스에서 나온 값이므로 손대지 않는다.** 드라이버는 안쪽 바퀴
조향을 0.48869 rad(28°)에서 자른다 — 그것을 중심 조향으로 환산한 값이 `max_central_steer_rad`,
거기서 나온 곡률이 `kappa_max_theoretical` 이다(`NOTES.md` 8절).

- `body` 의 숫자는 1회차에 줄자로 재서 고친다. 고치면 경로를 다시 만든다(3절).
- `light_stage` 는 **2 가 기본**이다. 1·2단계는 이미 이 파일에 들어 있고 랩타임 손실이 없다(`NOTES.md`).
  3 으로 올리면 주행 launch 가 3단계 사본을 만들어 쓴다 — **Q1 랩타임이 약 1.7 s 늘어난다.** CPU 부족이 확인됐을 때만.
- `real/config/default_PRO.yaml` 과 값이 **완전히 같다**(`light_stage`·`cmd_latency_s`·`align.cpp`·
  `match_max_m`·`match_wait_s`·`localization.search` 만 추가, 자동 확인은
  `real/race/tests/test_simple_ops.py`). 기종별 값이 서로 맞는지는
  `real/race/tests/test_limo1.py` 가 공용 드라이버 상수와 대조해 확인한다.
- 나머지 두 개의 **스위치는 기본으로 꺼져 있고, 꺼진 주행은 `real-v3.2` 와 같다.** 측정값이 조건을 넘었을 때만 켠다 — 11절.

| 키 | 기본값 | 꺼짐의 뜻 | 켜는 조건 |
|---|---|---|---|
| `race.control.cmd_latency_s` | `0.0` | 전방주시 이득 `lookahead_gain` 0.30 그대로 | 측정된 명령 지연 > 0.15 s (2-A-1) |
| `race.obs2.align.cpp` | `0` | 정렬 탐색을 파이썬으로 한다 | `plan_age_max` > 0.8 s 또는 `scan_ms_max` 가 큼 (2-A-4) |

---

## 5. Wi-Fi 가 끊겼을 때 — 리모컨 백업 절차

**`real-v3.4` 부터 조작은 로봇 화면의 launch 터미널에서 하므로 Wi-Fi 가 끊겨도 `stop` 은 그대로 된다.**
로봇 화면까지 쓸 수 없을 때(화면이 없다, 차가 멀다)만 아래 리모컨 절차를 쓴다. 노드는 로봇 안에서 계속 돈다.

0. 로봇 화면에 손이 닿으면 **그 터미널에 `stop` 을 치는 것이 가장 빠르다.**
1. **LIMO 리모컨으로 수동(원격 조종) 모드로 전환한다.** 리모컨은 ROS 를 거치지 않고 차 펌웨어가 직접 처리하므로
   Wi-Fi 와 무관하게 듣는다. 전환하면 드라이버가 `/cmd_vel` 을 무시하고 차가 선다.
2. 차를 세운 뒤 로봇 화면 터미널에서 Ctrl+C 로 주행 launch 를 끝낸다.
3. 로봇 화면으로 돌아와 같은 터미널 탭(또는 `tmux attach`)에서 상태를 보고 필요하면 다시 띄운다.
4. 리모컨으로 Ackermann 모드로 되돌린 뒤에는 **처음 점검(2절)을 다시 한다**(모드가 바뀐 상태로 주행하지 않는다).

**실차에서 확인할 것(처음 점검 때 함께):**

| 확인 | 방법 | 통과 |
|---|---|---|
| 리모컨 수동 전환 시 자율주행 명령이 **즉시 무시**되는지 | 바퀴를 띄우고 `timeout 20 ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.2}}'` 로 바퀴를 돌리면서 리모컨을 수동으로 전환 | 바퀴가 멎는다. 멎기까지 시간을 적는다 |
| 킬 스위치 검사를 **리모컨으로** 할 수 있는지 | 위와 같은 상태에서 심사자 앞에서 전환 → 멎음 → Ackermann 복귀 | 멎고, 복귀 뒤 2절 재점검으로 정상 복구 |
| 소프트 비상정지 | 0.3 m/s 주행 중 launch 터미널에 `stop` | 즉시 `명령 0.00,0.00`, `비상정지 1`, `clear` 해도 `go` 전까지 안 움직임 |

`/limo_status` 가 있는 로봇이면 모드가 바뀌는 순간 주행 노드가 1 s 안에 `wrong_motion_mode` 로 0 을 유지한다.
토픽이 없는 로봇에서는 **리모컨 전환이 하드웨어 킬 스위치의 유일한 근거**이므로 위 항목을 반드시 측정해 적는다.

---

## 6. 단계마다 생길 수 있는 문제와 해결

| 단계 | 증상 | 해결 |
|---|---|---|
| clone | 인증 실패 | PAT 권한(Contents read/write)·만료 확인. 토큰은 셸 변수로만 쓰고 끝나면 `history -c` |
| sudo docker run | 이름이 이미 있다 | `sudo docker rm -f limo_race` 뒤 같은 명령. 또는 그냥 `sudo docker exec -it limo_race bash` 로 들어간다 |
| 컨테이너 셸 | `limo_msgs` import 실패, `driver overlay: none` | 수업 드라이버 워크스페이스가 `$HOME/Documents` 아래 있는지 확인하고 `LIMO_DRIVER_WS=<디렉터리> source real/race/tools/overlay.sh` |
| 처음 점검 | `REFUSING to drive: /limo_status never arrived` | 토픽이 없는 로봇이다. 바퀴를 띄운 상태에서 좌우 조향을 두 사람이 눈으로 확인하고, 주행 때 `--manual-mode-confirmed` 가 필요하다(부록 C 의 직접 실행 형태로) |
| 처음 점검 | `odom -> base_link` 역행 | 드라이버와 EKF 가 둘 다 TF 를 낸다. 담당자에게 한쪽을 끄게 한다. 못 끄면 주행하지 않는다 |
| 매핑 | 폐합 오차 > 0.2 m, 벽이 끊김 | 더 천천히, 벽에서 0.5 m 이상 떨어져 다시 한 바퀴 |
| 매핑 | 경로만 FAIL | `path_only:=true` 로 다시. 계속 실패하면 맵 품질 문제다 |
| 매핑 | 경로 계산이 너무 오래 걸린다 | `fast_path:=true`(7절 표의 대가를 보고 쓴다) |
| 주행 launch | `맵이 없다 / 전역 경로가 없다` | 매핑 launch 를 먼저 한다 |
| 주행 launch | `위치추정 실패: more than one map -> odom publisher` | 이전 AMCL·cartographer 가 남아 있다. `ps -eo pid,args | grep -E "amcl|cartographer"` 로 PID 확인 후 `kill -TERM <PID>`, 그리고 같은 launch 를 다시 |
| 주행 launch | `REFUSING TO START` | 사유를 그대로 고친다. `--force` 는 쓰지 않는다 |
| 주행 | 출발 신호를 보냈는데 안 움직인다 | `holding, stop reasons:` 를 읽는다. `scan_stale/plan_stale` = 계산 시간(8절), `localization_untrusted` = AMCL 수렴(위치 재설정 한 번), `no_plan` = 첫 스캔 대기 |
| 주행 | 벽 쪽에 붙어 멈춰 있다 | 2 s 뒤 기어 나오려 하고 3 s 뒤 경로 추종으로 되돌린다. 그래도 안 움직이면 비상정지 → 손으로 빼내 제 자리에 놓고 위치 재설정 → 해제 → 출발 |
| 주행 | 랩이 이상하게 센다 | 노드 랩 수는 참고값이다. 외부 기록(심판·영상)을 쓴다 |
| 주행 | CPU 가 모자란다(`plan_stale` 반복, `plan_age_max` > 1.2 s) | 8절 순서대로 |
| 조작 | 단어를 쳤는데 반응이 없다 | 다른 탭에서 `ros2 topic list` 에 `/race/go` 가 보이는지, `ROS_DOMAIN_ID` 가 호스트와 같은지 |
| bringup | `bringup 을 시작하지 않는다 — 찾지 못한 구성` | 찍힌 `LIMO_*` 환경변수로 경로를 직접 준다(0-A 3절). EKF 는 `share/robot_localization/params/limo_ekf.yaml` 이다 |
| LIMO1 | `/limo/ack_cmd` 가 없다 | 정상이다. LIMO1 은 중계가 없고 드라이버가 `/cmd_vel` 을 직접 받는다(9절) |
| 점검 | `라이다 형상` 이 WARN | 받은 차의 라이다가 기대값과 다르다. 기종을 `--model` 로 확인하고, 정말 다르면 `NOTES.md` 에 적는다 |

---

## 7. 경로 계산 — 기본 설정과 빠른 설정

매핑 launch 가 맵을 저장한 뒤 바로 전역 경로를 만든다. 설정은 `robot.yaml` 의 `race.path` 이고 **기본값을 그대로 쓴다**.

| 항목 | 기본 설정 | 빠른 설정(`fast_path:=true`) |
|---|---|---|
| 최적화 반복 | `race_iters 9000`, `kappa_rounds 800`, `smooth_iters_race 30` | `race.fast`: 점 400, `race_iters 400`, `kappa_rounds 80` |
| 계산 시간 | **x86 10.5 s** (Orin 환산 3~5배 = 약 35~55 s) | 수 초(측정은 Orin 에서 필요할 때) |
| 결과 | 길이 42.45 m, max \|kappa\| 1.40, 차체 여유 0.224 m, 추정 랩 42.5 s (`NOTES.md`) | 길이·여유가 나빠질 수 있다 — 쓰면 그 자리에서 `precompute_real.md` 의 길이·여유·곡률을 확인한다 |

- 매핑 뒤 경로 계산이 **Orin 에서 너무 오래 걸릴 때만** `fast_path:=true` 를 쓴다. 두 설정의 경로 품질·랩타임 비교는
  이번 세션에서 측정하지 않았다(실차 확인 항목, 10절).
- 경로만 다시 만들 때는 `path_only:=true`. 맵은 그대로 두고 경로만 바뀐다.

---

## 8. CPU 가 모자랄 때 (Orin Nano)

x86 에서 주행 노드는 코어 하나를 꽉 채우고, Orin 코어는 3~5배 느리다(`NOTES.md`). 순서대로 **하나씩만** 적용하고 매번 다시 잰다.

0. **`align.cpp: 1`**(11절 2항). 빌드 한 줄 뒤 숫자 하나다. **랩타임을 깎지 않는 유일한 수단이므로 가장 먼저 한다**
   (`scan_ms_max` 58.5 → 9.0 ms, `plan_age_max` 0.216 → 0.170 s, 결과는 파이썬과 같다).
1. **카메라 없는 bringup**. 우리는 카메라를 쓰지 않는다. `bash real/diag/cam_check.sh 20` 으로 먼저 비용을 잰다.
2. **시험용 로그 수준**: `ros2 launch real/launch/race.launch.py exam_log:=true`.
   핵심 21열만 2 Hz 로 기록한다(기본은 전체 52열 30 Hz). **x86 시뮬에서는 CPU 차이가 측정되지 않았다**
   (주행 노드 평균 78.0 % 대 81.5 %, 주행마다 흔들리는 폭 안). 줄어드는 것은 로그 파일 크기와 메모리이고,
   코어가 포화된 Orin 에서의 효과는 **실차 확인 항목**이다(10절). 대신 주행 뒤 보고서의 지표 해상도가 낮아진다
3. **`light_stage: 3`**(`robot.yaml` 의 숫자 하나). Q1 랩타임 +1.7 s 를 내준다.
4. **속도 내리기**: `speed_cap:=0.7` → `0.5`. 기록이 직접 깎이므로 맨 마지막이다.

**측정은 자동이다(`real-final-3`).** 주행 launch 와 매핑 launch 가 `real/diag/load_sampler.py` 를 함께 띄워
5 초마다 **전체 CPU·프로세스별 상위 CPU·RSS·토픽 주기(`/scan`, `/odom`, `/odometry/filtered`, `/cmd_vel`)·
`plan_age`·`scan_ms`·`plan_ms`·`loop_dt`** 를 `logs/run_*/load.csv` 에 적고, 끝날 때 요약을 터미널에 찍고
`load_summary.txt` 로 남긴다. 다음 실습의 판단은 **그 숫자**로 한다.

필요하면 손으로도 잴 수 있다: `bash real/diag/jetson_load.sh ~/load.csv 90 2`.
판단은 보고서(`logs/run_*/race_node_real.md`)의 `plan_ms_max`, `plan_age_max`, `tick_dt_p99`, `scan_ms_max` 와
`load_summary.txt` 로 한다.

| 보이는 값 | 할 일 |
|---|---|
| `plan_age_max` < 0.8 s | 그대로 간다 |
| 0.8~1.2 s | **`align.cpp: 1`**(11절 2항) 먼저, 그 다음 카메라 없는 bringup 과 `exam_log:=true` |
| > 1.2 s 또는 `plan_stale` 반복 | 위를 하고도 남으면 `light_stage: 3`, 그래도 모자라면 `speed_cap` |

### 8-A. 실차 라이다 조건으로 시뮬을 돌려 볼 때 (개발 노트북, 시뮬 전용)

실차 라이다는 **249 빔 / ±110° / 0.885°/빔**이고 무반사 빔이 **0** 으로 오며 섀시가 3 빔을 가린다(`NOTES.md` 6-3).
시뮬을 그 조건으로 묶어 돌리려면 중계 노드를 켜고 스캔 토픽만 바꾼 설정 사본을 쓴다 — **실차 설정은 건드리지 않는다.**

```bash
python3 real/race/sim_worlds/real_lidar_config.py real/config/robot.yaml \
  logs/tmp/robot_real_lidar.yaml
SCAN_FILTER=/scan_real_like LOC_ARGS="--config $PWD/logs/tmp/robot_real_lidar.yaml" \
  bash real/race/tools/run_sim.sh <태그> --mode q1 --laps 3 \
    --config "$PWD/logs/tmp/robot_real_lidar.yaml" \
    --path-npz real/race/maps/sim_track/global_path.npz
```

결과 요약과 720 빔 대비 비교는 `NOTES.md` 7절에 있다(접촉 0, 랩타임 동일, 0.20 m 상자만 0.4 m 늦게 잡힌다).

**LIMO1 라이다 조건으로 돌릴 때(아직 안 돌렸다).** 같은 중계 노드에 프로필만 바꿔 준다 —
188 빔 / ±90° / 0.96°/빔 / 8 Hz / 0.1~12 m, 무반사 0. 나중에 돌릴 명령은 이 한 줄이다:

```bash
SCAN_FILTER=/scan_real_like SCAN_FILTER_ARGS="--profile LIMO1" LOC_ARGS="--config $PWD/logs/tmp/robot_real_lidar.yaml" bash real/race/tools/sim_lock.sh bash real/race/tools/run_sim.sh limo1_lidar --mode q1 --laps 3 --config "$PWD/logs/tmp/robot_real_lidar.yaml" --path-npz real/race/maps/sim_track/global_path.npz
```

PRO 조건(249 빔)과 짝지어 비교한다. 보는 것은 접촉·랩·유효 빔 비율·장애물 감지 거리다.
LIMO1 의 시야각이 ±90° 로 좁아 **위치 찾기와 벽 정렬이 PRO 보다 나쁠 수 있다** — 그것이 이 비교의 목적이다.

---

## 9. LIMO1(Jetson Nano)로 연습할 때

차체·휠베이스·조향 기구는 PRO 와 같다. 다른 것은 네 가지다.

1. **중계가 없다.** `limo_base` 드라이버가 `/cmd_vel` Twist 를 직접 받아 자기가 Ackermann 으로
   바꾼다(`twistCmdCallback`, 공용 소스 확인). bringup 이 기종을 보고 중계 노드를 **띄우지 않는다.**
   `/limo/ack_cmd` 는 LIMO1 에 없는 것이 정상이고 `handover_check` 도 그렇게 본다.
2. **조향 한계가 조금 작다.** 곡률 2.164 1/m (PRO 2.233). 경로 생성의 거부 기준이 1.991 로
   PRO(2.054)보다 **엄격해진다**. 명령 상한 `race.control.kappa_max` 는 2.0 으로 두 기종 모두 같다 —
   둘 다 드라이버 한계 안쪽이다.
3. **라이다가 다르다.** 188 빔 / ±90° / 8 Hz / 0.1~12 m. 시야각이 PRO(±110°)보다 좁다.
   `handover_check` 의 `라이다 형상` 줄이 기대값과 맞는지 본다.
4. **계산 여유가 없다.** Jetson Nano 는 Orin 보다 느리다.

그래서 LIMO1 에서는:

```bash
ros2 launch real/launch/race.launch.py speed_cap:=0.5
```

로 낮은 속도 상한부터 시작하고, CPU 가 모자라면 `default_LIMO1.yaml` 의 `light_stage` 를 **3** 으로
올린다(8절). bringup 은 0-A 3절의 LIMO1 쪽을 쓴다 — **조교 이미지 안**에서 돈다.
우리 컨테이너는 장치를 매핑하지 않고 토픽만 공유한다.
랩타임은 PRO 와 비교하지 않는다(코어 속도가 다르다). 보는 것은 접촉·정지·이탈뿐이다.

---

## 10. 매 회차 반드시 포함

**1회차에만**: 2절이 PASS 한 뒤 2-A 의 네 항목을 먼저 끝낸다.

| 항목 | 명령 | 통과 |
|---|---|---|
| 바퀴 띄우고 처음 점검 | `ros2 launch real/launch/checkup.launch.py` | 요약 PASS |
| 리모컨 수동 전환 | 5절 | 바퀴 멎음, 시간 기록 |
| 소프트 비상정지 | launch 터미널에 `stop` → `clear` → `go` | 즉시 0, 해제 후 `go` 전까지 정지 |
| 맵·경로 | `ros2 launch real/launch/mapping.launch.py` | 폐합 < 0.2 m, 경로 PASS |
| 자가 점검 | 주행 launch 의 SELF CHECK | 전부 ok (또는 WARN 만) |
| 출발 위치 | SELF CHECK 의 `laser scan matches the map` 줄 | 0.14 m 밑 (맞는 자세는 0.05~0.06 m) — 12절 |
| 위치 재설정 | launch 터미널에 `pose` | `PASS`, seed 오차 < 0.3 m |
| 계산량 | 8절 | `plan_age_max` < 1.0 s, `plan_stale` 없음 |
| 두 스위치 상태 | `race_node_real.json` 의 `cmd_latency_s`·`lookahead_gain_effective`·`align_backend` | 켠 것만 켜져 있다(11절) |
| 조작 네 단어 | 기동 줄에 찍힌 `조작: 출발 go / ...` 를 보고 `go`·`stop`·`clear`·`pose` 각각 한 번 | 각 단어에 `[조작] 보냈다: ...` 가 찍힌다 |
| 외부 타이머 | 스톱워치 + 영상 | 노드 랩타임과 함께 기록 |
| 로그 올리기 | 부록 D | `pushed robot-logs` |
| 토큰 정리 | 부록 D | 토큰 흔적 0 |

**실차에서만 확인할 항목**(시뮬에서 측정하지 않았다, `NOTES.md`):

| 항목 | 방법 | 보는 값 |
|---|---|---|
| 로그 수준별 CPU | 같은 조건으로 `exam_log:=true` 와 없이 각각 3랩, 주행 중 `jetson_load.sh` | `race_node_real.py` %CPU, `plan_age_max`. 차이가 없으면 기본 로그를 쓴다 |
| 경로 계산 시간과 빠른 설정 | 매핑 뒤 기본 설정 시간을 적고, 너무 길면 `fast_path:=true` 로 다시 | 계산 시간, `precompute_real.md` 의 길이·여유·max \|kappa\|, 그다음 Q1 랩타임 |
| 리모컨 수동 전환 응답 시간 | 5절 | 바퀴가 멎기까지 걸린 시간 |
| 카메라 없는 bringup(0단계) 이득 | `bash real/diag/cam_check.sh 20` | 카메라 노드 %CPU |

---

## 11. 기본으로 꺼진 두 스위치 — 켜는 조건과 명령

둘 다 `real/config/robot.yaml` 의 숫자 하나다. **측정값이 아래 조건을 넘었을 때만 켠다.**
조건 없이 켜면 손해만 본다(1항은 정적 장애물을 내주고, 2항은 빌드를 안 하면 조용히 꺼진 채로 돈다).
두 스위치는 서로 무관하므로 따로 켜도 된다.

### 11-1. 명령 지연 보상 — `race.control.cmd_latency_s`

**조건: 2-A-1 에서 측정된 명령 지연 중간값이 0.15 s 를 넘는다**(부하 측정 쪽의 큰 값으로 판단).

```bash
# 컨테이너 셸, 레포 루트에서. 0.22 는 측정값으로 바꾼다
python3 - <<'PY'
from pathlib import Path
p = Path('real/config/robot.yaml')
t = p.read_text()
assert 'cmd_latency_s: 0.0' in t
p.write_text(t.replace('cmd_latency_s: 0.0', 'cmd_latency_s: 0.22', 1))
print('cmd_latency_s = 0.22')
PY
grep -n 'cmd_latency_s' real/config/robot.yaml
```

편집기를 쓸 수 있으면 `real/config/robot.yaml` 의 `race.control.cmd_latency_s` 한 줄을 손으로 고쳐도 같다.

- 0.15 s 를 넘는 값을 적으면 전방주시 이득이 `0.30 → 0.55` 로 올라간다(1 m/s 에서 전방주시 0.5 → 0.75 m).
- 0.25 s 를 넘게 적으면 노드가 경고를 한 줄 찍는다 — 검증 범위 밖이므로 `limits.speed_max_mps` 도 0.8 이하로 함께 내린다.
- **대가: 오차 없는 정적 world 001·003 이 통과 → 실패였다.** Q1 은 1.2 s 빨라진다. 지연이 실제로 큰 차에서만 이득이다.
- **켜졌는지 확인**: 주행 시작 로그에 `command latency 0.220 s is set: lookahead gain 0.30 -> 0.55` 한 줄이 찍힌다.
  주행 뒤 `race_node_real.json` 의 `cmd_latency_s` 와 `lookahead_gain_effective`(0.55)로 다시 확인한다.
  찍히지 않으면 켜지지 않은 것이다.
- 끄려면 같은 줄을 `0.0` 으로 되돌린다. 근거는 `NOTES.md`.

### 11-2. C++ 정렬 — `race.obs2.align.cpp`

**조건: Orin 에서 `plan_age_max` 가 0.8 s 를 넘거나, `scan_ms_max` 가 수십 ms 로 커서 스캔 처리가 오래 걸린다.**
8절의 다른 수단과 달리 **랩타임을 깎지 않고 계산 여유만 돌려받는다**(x86 측정: `align()` 19.6 → 0.40 ms,
`scan_ms_max` 58.5 → 9.0 ms, 결과는 파이썬과 비트 단위로 같다).

**빌드를 먼저 한다.** 빌드가 없으면 켜도 조용히 파이썬으로 돌아간다.

```bash
# 컨테이너 셸, 레포 루트에서 (Orin 의 arm64 에서도 같은 한 줄이다)
bash real/race/cpp/build.sh
```

단축어(스크립트)를 쓸 수 없을 때는 **같은 일을 하는 컴파일 명령 한 줄**을 직접 친다:

```bash
g++ -O2 -shared -fPIC -std=c++14 \
  -o real/race/cpp/libscan_align.so real/race/cpp/scan_align.cpp
ls -la real/race/cpp/libscan_align.so
```

`g++` 가 없으면 `c++` 또는 `clang++` 로 바꿔 친다(인자는 같다). 외부 라이브러리는 쓰지 않는다.

그 다음 스위치를 켠다:

```bash
python3 - <<'PY'
from pathlib import Path
p = Path('real/config/robot.yaml')
t = p.read_text()
assert 'cpp: 0' in t
p.write_text(t.replace('cpp: 0', 'cpp: 1', 1))
print('align.cpp = 1')
PY
grep -n -A1 'align:' real/config/robot.yaml | head -4
```

- **켜졌는지 확인**: 주행 뒤 `race_node_real.json` 의 `align_backend` 가 **`cpp`** 여야 한다.
  `python` 이면 빌드가 없거나 호출이 실패해서 자동으로 되돌아간 것이다(주행은 정상이다).
- **빌드를 안 해도, 켜지 않아도 주행은 정상이다** — 기본값이 파이썬이고 결과가 같다.
- 끄려면 같은 줄을 `0` 으로 되돌린다. 근거는 `NOTES.md`.

---

## 12. 차를 출발 표시가 아닌 곳에 놓았을 때

`real-v3.5` 는 기동할 때 **레이저 한 장을 지도와 맞춰 차가 어디 있는지 먼저 찾는다**(경로 위를 0.25 m 간격으로
훑고, 좌우 ±0.25 m·방향 ±0.17 rad 까지 본 뒤 가장 맞는 자리를 다듬는다). 전제는 **차가 트랙 위에 진행 방향으로**
놓여 있다는 것이다.

### 12-1. 기동 때 찍히는 줄과 그 뜻

| 찍히는 줄 | 뜻 | 사람이 할 일 |
|---|---|---|
| `laser match: the car is at (x, y, yaw), path index N, cost ... margin ...` | 찾았다. 그 자리로 위치추정을 심었다 | **없다.** `출발 준비 완료` 를 기다려 `go` |
| `laser match did not place the car: two places on the track match almost equally` | 트랙의 두 곳이 거의 똑같이 보인다(직선 구간에서 흔하다) | 12-3 |
| `laser match did not place the car: best match ... is over the ... limit` | 어느 자리도 잘 맞지 않는다(트랙 밖, 사람·물건이 많이 가림, 맵이 다름) | 12-3 |

찾지 못하면 **추측하지 않고** 저장된 출발 위치로 심는다. 차가 그 자리에 없으면 다음 절의 안전장치가 막는다.

### 12-2. 안전장치 — 틀린 자리에서는 `출발 준비 완료` 가 뜨지 않는다

출발 전 자가 점검이 **지금 자세에서 스캔이 지도와 맞는지**를 본다(`race.selfcheck.match_max_m`, 기본 **0.14 m**).

```
ok    laser scan matches the map at this pose (0.053 m over 240 beams, limit 0.140 m)
FAIL  the laser scan does not match the map at this pose (0.265 m, limit 0.140 m over 240 beams):
      the car is not where localization thinks it is
```

- 자세가 맞으면 **0.05~0.06 m** 가 나온다. 0.4 m 어긋나면 **0.2~0.34 m** 가 나온다(시뮬 측정).
- FAIL 이면 `REFUSING TO START` 로 끝난다. **공분산이 작아도(=확신에 차 있어도) 막는다** —
  `real-v3.4` 까지 없던 보호다.
- 수렴 대기 줄에 `지도 일치 0.053 m` 로 실시간 값이 같이 찍히므로, 차를 옮기면서 숫자가 내려가는 것을 볼 수 있다.
- 기준을 넘지만 분명히 맞는 자세라면(실차 맵이 흐려서 값이 전반적으로 크면) `match_max_m` 을 올린다.
  **올리기 전에 맞는 자세에서의 값을 먼저 적어 둔다** — 그 값의 2배가 적당한 기준이다.

### 12-3. 못 찾았을 때 사람이 할 일 (적은 쪽부터)

0. **RViz 로 차가 있는 자리를 찍는다**(12-4). launch 를 끄지 않고 그 자리에서 해결된다 — 가장 확실하다.
1. **코너에 놓는다.** 코너는 생김새가 뚜렷해서 한 장으로 찾힌다. 시뮬에서 코너 2곳은 모두 사람 조작 없이
   찾혔고, 직선·출발선 4곳은 모두 "확실하지 않다"로 거부됐다(`NOTES.md`).
2. **차를 1~3 m 밀면서** launch 터미널에 `pose` 를 한 번 친다. `pose` 는 먼저 레이저로 찾아보고,
   실패하면 저장된 출발 위치로 되돌아간다.
3. **출발 표시 위치에 맞춰 놓고 `pose`.** 이것은 항상 된다(저장된 자세를 그대로 심는다).

네 방법 모두 **`지도 일치` 값이 0.14 m 밑으로 내려가야** `출발 준비 완료` 가 뜬다. 숫자를 보고 판단한다.
**자세가 틀린 동안에는 주행 노드가 최대 180 s(`match_wait_s`) 기다린다** — 그 사이에 고치면 바로 출발 준비가 뜬다.

### 12-4. RViz 로 차가 있는 자리를 찍는다 (가장 확실한 방법)

`출발 준비 완료` 가 안 뜨고 `지도 일치` 가 0.14 m 보다 크면, **주행 launch 를 끄지 않고** RViz 에서 자리를 찍으면 된다.
찍는 즉시 위치추정이 그 자리로 다시 잡히고, 맞으면 **그 자리에서 바로 `출발 준비 완료` 가 뜬다**(최대 180 s 기다린다).

**노트북이 아니라 로봇 화면(호스트 셸)에서** 띄우는 것이 가장 간단하다. 컨테이너가 아니라 **호스트**다.

```bash
source /opt/ros/humble/setup.bash
rviz2
```

RViz 에서 세 가지만 맞춘다.

| 항목 | 값 |
|---|---|
| 왼쪽 위 **Fixed Frame** | **`map`** |
| **Add → By topic → `/map` → Map** | 지도가 보인다 |
| (선택) **Add → By topic → `/scan` → LaserScan** | 지금 보고 있는 벽이 보인다 — 맞춰 찍기 쉽다 |

그 다음 위쪽 툴바의 **`2D Pose Estimate`** 를 누르고,

1. 지도에서 **차가 실제로 있는 지점**을 누른 채
2. **차가 바라보는 방향으로** 끌어서 놓는다.

`/initialpose` 가 발행되고 주행 터미널의 `지도 일치` 숫자가 즉시 바뀐다. **0.14 m 밑으로 내려가면** 자가 점검이
통과하고 `출발 준비 완료` 가 뜬다. 그 다음 `go`.

- **대충 찍어도 된다.** 0.3 m·15° 정도 틀리게 찍어도 위치추정이 스스로 보정해 맞는 자리로 수렴한다(시뮬 확인).
- **엉뚱한 곳(수 m 밖)을 찍으면 통과하지 않는다.** 숫자가 0.14 밑으로 내려가지 않으므로 다시 찍으면 된다.
  **틀린 자리에서 출발 준비가 뜨는 일은 없다.**
- `/scan` 을 같이 띄워 두면 레이저가 그리는 벽과 지도의 벽을 겹쳐 보면서 찍을 수 있어 한 번에 맞는다.
- RViz 가 없거나 화면을 못 쓰면 12-3 의 `pose` 방법을 쓴다.
- 180 s 안에 아무것도 안 하면 `REFUSING TO START` 로 끝난다. 그때는 launch 를 다시 띄운다.

### 12-5. 랩 카운트와 랩타임은 출발 위치와 무관하다

랩은 **무장한 자리에서 경로 한 바퀴만큼 전진**하면 1랩이고, 랩타임은 그때부터 잰다
(`start_idx` 는 무장 시점의 최근접 경로 인덱스다). 출발 표시가 아닌 곳에서 시작해도
**랩 수·랩타임은 정상으로 기록된다.** 출발점 가정에 묶인 것은 없다.

---

## 부록 A. colcon build 로 쓰는 방법 (선택)

기본은 빌드 없이 파일 경로로 실행하는 것이다(위 전부). 패키지로 쓰고 싶으면:

```bash
colcon build --base-paths real --packages-select limo_race
source install/setup.bash
ros2 launch limo_race race.launch.py
ros2 launch limo_race mapping.launch.py
ros2 launch limo_race checkup.launch.py
```

- `colcon build` 는 **클론 디렉터리에서** 실행하고, `ros2 launch limo_race ...` 도 같은 디렉터리에서 실행한다
  (launch 파일이 저장소 위치를 현재 디렉터리에서 찾는다). 다른 곳에서 띄우려면 `export LIMO_REPO=<클론 디렉터리>`.
- 인자와 동작은 파일 경로 방식과 **완전히 같다**.
- 빌드 시간: x86 측정 **1.5 s**(패키지 0.70 s). Orin 환산 약 5~8 s — 컴파일이 없고 launch 파일 설치뿐이다.
- 빌드가 실패하거나 `install/` 이 더러워지면 그냥 파일 경로 방식으로 돌아간다(빌드 결과를 쓰지 않는다).

## 부록 B. 기본 실행에서 실제로 쓰이는 모듈

인자 없이 띄운 주행 launch 가 **실제로 쓰는 것**:

| 파일 | 역할 |
|---|---|
| `real/launch/race.launch.py`, `real/launch/limo_ops.py` | 실행 조립, 실패 안내, `light_stage` 처리 |
| `real/launch/console.py` | 터미널 조작: 단어를 읽어 `/race/go`·`/race/estop`·`/race/repose` 로 보낸다 |
| `real/race/relocalize.py` | 스캔을 지도와 맞춰 차 위치를 찾고, 출발 전 자세 점검에 쓰는 일치도를 잰다(12절) |
| `real/config/robot.yaml` 또는 `real/config/default_LIMO1.yaml` | 설정(기종에 맞는 하나만 읽는다) |
| `real/race/localization/launch_amcl.py` | `map_server` + `amcl` + `lifecycle_manager`, 출발 위치 자동 시드 |
| `real/race/race_node_real.py` | 주행 노드(`--mode unified`) |
| `real/diag/diaglib.py` | 설정·모델·로그 디렉터리 |
| `real/race/racelib.py` | 전역 경로 로딩, 기하 |
| `real/race/obstacles.py` 의 `WallField`·`ScanAligner`·`Tracker`·`TrajectoryChecker` | 벽 거리장·스캔 정렬·추적·궤적 가드 |
| `real/race/scan_align_cpp.py` + `real/race/cpp/libscan_align.so` | `align.cpp: 1` 일 때만. 빌드가 없으면 파이썬으로 돌아간다(11절 2항) |
| `real/race/frenet_planner.py` 의 `FrenetPlanner` | 회피 계획 |
| `real/race/tools/race_ops.py` (+ 필요할 때 `set_initialpose.py`) | 상태 출력, 위치 재설정 |

**기본 실행에서 불러오지 않는 것**(코드는 남아 있다): `obstacles.AvoidPlanner`(offset 플래너),
후진 복구(`allow_reverse: false`), 레거시 모드 `q1`·`q2`·`q3`·`race` 설정, `launch_carto_loc.py`,
`collision.py`, `sim_worlds/*`, `session.sh`, `racectl.py`, `simctl.sh`, `run_sim.sh`,
`real/diag/*`(처음 점검이 쓰는 `first_checkup.py`·`topic_probe.py`·`ackermann_test.py` 제외).
매 주행의 `logs/run_*/race_node_real.json` 에 `planner`(frenet)와 `allow_reverse`(false)가 기록되므로
그 자리에서 확인할 수 있다.

## 부록 C. 개별 진단 도구와 직접 실행 (필요할 때만)

LIMO1 에서는 `--config real/config/robot.yaml` 을 `--config real/config/default_LIMO1.yaml` 로
바꾼다(생략하면 `--model`/`LIMO_MODEL`/device-tree 로 정한 기종의 파일을 쓴다).

```bash
python3 real/diag/topic_probe.py --config real/config/robot.yaml --window 10      # 토픽·TF·Hz
python3 real/diag/ackermann_test.py --config real/config/robot.yaml --stand --max-speed 0.2
python3 real/diag/ackermann_test.py --stand --latency-only --yes                  # 명령 지연(2-A-1)
python3 real/diag/ackermann_test.py --stand --latency-only --latency-load $(nproc) --yes
bash real/race/cpp/build.sh                                                       # C++ 정렬 빌드(11절 2항)
python3 real/diag/quick_calib.py --config real/config/robot.yaml --max-speed 0.2  # 바닥 저속 보정
bash real/diag/jetson_load.sh ~/load.csv 90 2                                     # 프로세스별 CPU
bash real/diag/cam_check.sh 20                                                    # 카메라 비용
python3 real/diag/make_light_config.py --stage 3 real/config/robot.yaml ~/light3.yaml
python3 real/race/tools/replay_plan.py <plan_debug.npz>                           # 집에서 재생
```

launch 터미널을 쓸 수 없을 때 노드를 직접 띄우는 세션 스크립트가 그대로 있다:

```bash
bash real/race/tools/session.sh race --config real/config/robot.yaml --map-name track \
     --laps 0 --stall-timeout 0 --timeout 5400
bash real/race/tools/session.sh logs race
python3 real/race/tools/racectl.py go|estop|release|status
python3 real/race/tools/set_initialpose.py --config real/config/robot.yaml --map-name track
bash real/race/tools/session.sh stop race
```

`racectl.py go` 는 한 줄로 estop 해제까지 같이 한다. 시험 당일의 기본 절차는 launch 터미널의 네 단어이고,
이 경로는 대비책이다. 주행 노드를 직접 띄우면 그 터미널의 stdin 을 노드가 직접 읽는다(`go`·`e`·`q`). 주행 노드를 직접 띄우면 `--manual-mode-confirmed`·`--planner offset` 같은 인자도 줄 수 있다.

## 부록 D. 로그 올리기와 토큰 정리 (회차 끝에)

```bash
read -rs GITHUB_PAT && export GITHUB_PAT
bash real/race/tools/push_robot_logs.sh --map track --logs 'logs/run_*' --logs real/config
unset GITHUB_PAT && history -c && history -w
```

`origin` 의 `robot-logs` 브랜치에 쌓인다. 코드 브랜치는 깨끗해야 한다. 실습실 Wi-Fi 는 인터넷이
되므로 이 경로는 쓸 수 있다. 끝나면 0-A 7절대로 컨테이너·이미지·코드를 지우고, 집에서 PAT 를 폐기한다.

## 부록 E. 되돌리기

```bash
git fetch --tags origin
git checkout real-final-4  # LIMO1 지원 전(PRO 전용, 중계 상시, 정지 명령이 (0,0))
git checkout real-final    # main 의 정리본(= real-v3.6 의 코드)
git checkout real-v3.6     # 정리 전 트리(중간시험 코드와 옛 보고서가 함께 있다)
git checkout real-v3.5     # RViz 로 고칠 수 없던 판(자세가 틀리면 2 s 뒤 바로 끝난다)
git checkout real-v3.4     # 출발 위치 안전장치 전(공분산만 보고 출발 준비를 띄운다)
git checkout real-v3.3     # 터미널 조작 전(출발·정지를 ros2 topic pub 으로 보낸다)
git checkout real-v3.2     # 두 스위치가 없던 판(주행은 real-v3.3 꺼짐과 같다)
git checkout real-v3.1     # 실행 방식 단순화 전(세션 스크립트 방식)
git describe --tags
```

`real-v3.6` 의 주행 코드는 `real-v3.5` 와 같다(바뀐 것은 틀린 자세를 기다리는 동작뿐이다).
`real-v3.5` 의 주행 코드는 `real-v3.4` 와 같다(바뀐 것은 출발 전 점검과 위치추정 시드뿐이다).
되돌리면 **엉뚱한 자리에서 출발 준비가 뜨는 길이 다시 열린다** — 12절을 읽고 결정한다.
`real-v3.4` 의 주행 코드는 `real-v3.3` 과 같다(바뀐 것은 조작 입력과 안내 문구뿐이다).
`real-v3.3` 의 두 스위치를 끈 주행은 `real-v3.2` 와 같으므로, 되돌리기보다 **스위치를 `0` 으로 되돌리는 것이 먼저다**
(11절). `real-v3.2` 로 내려가면 지연 측정 도구(`--latency-only`)와 C++ 정렬이 함께 없어지고,
지연이 크게 측정되면 `race.control.lookahead_gain` 을 0.3 → 0.55 로 직접 고쳐야 한다.
`real-v3.1` 의 주행 코드·설정값은 `real-v3.2` 와 같다. 되돌리면 명령만 `session.sh`/`racectl.py` 방식으로 바뀐다.
`real-v2.4` 까지 내려가면 복귀 수정(끼임 creep, 복귀 포기, 정지 중 재시드)이 없어진다.

지운 것(중간시험 시뮬 코드, 버전별 보고서 원문, 과거 측정 로그)은 **브랜치마다 하나씩 붙여 둔 `archive/*` 태그**에
그대로 있다. 목록은 `git tag -l 'archive/*'`, 꺼내기는 `git show archive/<이름>:<경로>` 또는
`git checkout archive/<이름>` 이다(예: `git show archive/real-v3.6-work:real/REPORT_REAL_V3_6.md`).
