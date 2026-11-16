# real-v3.4 — 조작을 주행 터미널의 단어 네 개로 줄였다

2026-11-16. `real-v3.3` 위에서 **주행 코드는 그대로 두고 조작만** 바꿨다.
주행 launch 를 띄운 그 터미널에 단어를 치고 Enter 하면 된다.

| 하고 싶은 것 | 단어 | 보내는 토픽 | 같이 받는 말 |
|---|---|---|---|
| 출발 | **`go`** | `/race/go` `true` | `g`, `start` |
| 비상정지 | **`stop`** | `/race/estop` `true` | `e`, `estop` |
| 비상정지 해제 | **`clear`** | `/race/estop` `false` | `release`, `c` |
| 위치 재설정 | **`pose`** | `/race/repose` `true` | `repose`, `p` |

기동할 때 한 줄로 안내한다:
`조작: 출발 go / 비상정지 stop / 해제 clear / 위치 재설정 pose — 이 터미널에 단어를 치고 Enter (종료는 Ctrl+C)`

## 1. 왜 launch 과정 안에 넣었는가

주행 노드(`race_node_real.py`)에는 예전부터 stdin 을 읽는 `Keyboard` 스레드가 있다. 그런데 **`ros2 launch` 로 띄우면
자식 프로세스에 터미널 stdin 이 전달되지 않는다.** 그래서 `real-v3.3` 까지는 조작을 노트북 ssh 의
`ros2 topic pub` 으로 보낼 수밖에 없었다.

이번에 최소 재현으로 확인했다: launch 가 띄운 자식에서 `sys.stdin.isatty()` 는 `False` 이고,
터미널(또는 파이프)로 넣은 줄이 **자식에 도달하지 않는다**.

따라서 터미널을 쥐고 있는 **launch 과정 자신**이 입력을 읽어야 한다. `real/launch/console.py` 가 그 일을 한다:
단어를 읽어 기존 세 토픽으로 보낸다. 주행 노드·상태 노드는 **무엇이 보냈는지 구분하지 않으므로
`/race/go`·`/race/estop`·`/race/repose` 는 그대로 살아 있다**(ssh 예비 경로).

## 2. 요구한 동작과 구현

| 요구 | 구현 | 확인 |
|---|---|---|
| `출발 준비 완료` 뒤 `go` 엔터로 출발 | 단어 → `/race/go` | 2-A, 2-B |
| 비상정지·해제·위치 재설정도 단어 하나 | `stop` / `clear` / `pose` | 2-B |
| 준비 완료 전에 친 `go` 는 기억했다가 출발 | **두 겹**으로 기억한다 | 2-A |
| 잘못 친 입력은 무시 | 표에 없는 말은 한 줄 찍고 버린다 | 2-A, 2-B, 단위 시험 3 |
| 입력이 멈추거나 죽어도 주행·안전 정지는 그대로 | 데몬 스레드, 모든 예외를 잡는다 | 단위 시험 6·7 |
| Ctrl+C 는 정지 명령 후 종료 | 손대지 않았다 | 2-C |
| 기존 토픽도 그대로 | 토픽을 바꾸지 않았다 | 2-B 의 `/race/...` 출력 |

**`go` 를 기억하는 두 겹**(둘 다 실측했다):

1. **주행 노드가 뜨기 전**에 친 `go` 는 `console.py` 가 들고 있다가 `/race/go` 에 구독자가 생기면 보낸다
   (`get_subscription_count() > 0` 을 0.1 s 마다 본다).
2. **위치추정 수렴 전**에 도착한 `/race/go` 는 주행 노드가 `go_pending` 으로 기억한다(`real-v3.2` 부터 있던 동작).

입력 큐는 16개로 묶여 있고(`QUEUE_MAX`), 순서는 친 순서 그대로 나간다.

## 3. 안전에 손대지 않았다는 근거

`real-v3.3` 대비 **주행 코드 diff 는 로그 문자열 두 줄이 전부다.**

```
real/race/race_node_real.py
-        self.log('estop %s from %s; type go after release to restart'
+        self.log('estop %s from %s; clear 로 해제한 뒤 go 를 다시 친다'
-                print('  출발 준비 완료.  type  go  then Enter to start.  '
-                      'e = estop toggle,  q = quit')
+                print('  출발 준비 완료 — launch 터미널에 go 를 치고 Enter. '
+                      '비상정지 stop, 해제 clear, 위치 재설정 pose')
```

`real/config/robot.yaml` 은 한 글자도 바뀌지 않았다. 계획·제어·안전 정지 경로에는 **줄 하나도 닿지 않았다.**

조작 입력이 죽어도 주행이 그대로인 이유:

- `Console` 은 **데몬 스레드**이고 `run()` 이 `BaseException` 까지 잡는다. 죽으면 한 줄 찍고 끝난다
  (`[조작] 입력 처리를 멈췄다 ... 주행과 안전 정지는 그대로다`).
- stdin 에 `fileno()` 가 없거나 EOF 면 조용히 폴링만 계속한다 — 예외를 올리지 않는다.
- rclpy 를 못 올리면 `start()` 가 `None` 을 돌려주고 launch 는 그대로 진행한다(ssh 예비 경로를 안내한다).
- **`rclpy.init(signal_handler_options=NO)`** 로 띄우므로 launch 의 Ctrl+C 처리에 끼어들지 않는다.
  시험으로 못 박았다(단위 시험 9): `console.start()` 전후의 `signal.getsignal(SIGINT)` 가 **같고**
  여전히 인터프리터 기본값이다.

## 4. 검증

### 4-A. 검사 스위트 — 12종 전부 PASS

기존 11종 + **`test_console_v34`** 9개 항목(`logs/tmp/v34/checks_final`).
`test_simple_ops` 의 "거부 사유" 확인 문구를 새 조작에 맞게 고쳤다(`/race/estop` → `stop`).

| 시험 | 보는 것 |
|---|---|
| 1 | 네 단어와 별칭이 각각 한 토픽·한 값으로 간다. 대소문자·공백을 턴다. 모르는 말은 `None` |
| 2 | **구독자가 없으면 보내지 않고 기다렸다가**, 생기면 **한 번만** 보낸다 |
| 3 | 빈 줄·`GOO`·`go go`·`estp`·`1`·`?`·`rm -rf /`·한글 등 7개를 버리고, 그 다음 `go` 는 정상 동작 |
| 4 | `go` → `stop` → `clear` → `go` 가 **친 순서 그대로** 나간다 |
| 5 | 큐가 16개에서 멈추고 초과분을 버린다 |
| 6 | 진짜 파이프로 쳐 넣기: 순서 보존, **개행 전 반쪽 줄은 보내지 않는다**, EOF 를 만나도 스레드가 산다 |
| 7 | `fileno()` 가 터지는 stdin, 발행이 터지는 publisher — **스레드만 끝나고 한 줄로 알린다** |
| 8 | 토픽 이름이 기존 셋과 같다 |
| 9 | `start()` 가 **SIGINT 처리를 바꾸지 않는다** |

### 4-B. 입력 처리 실측 (시뮬, `run_sim.sh` + 진짜 `ros2 launch`)

세 번 모두 실제 launch 에 stdin 으로 단어를 넣었다.

**(1) 조기 `go` + 잘못된 입력** (`logs/tmp/v34_early`) — 친 것: `oops`, `oopsie`, `go` (전부 launch 직후)

```
[조작] 모르는 입력: oops — 무시했다. 조작: 출발 go / ...
[조작] 모르는 입력: oopsie — 무시했다. 조작: 출발 go / ...
[조작] 보냈다: 출발 (/race/go)                        <- 주행 노드가 뜨자마자
[race-2] 출발 신호를 받았다 (/race/go). 위치추정이 수렴한 뒤 출발한다
[race-2]   출발 준비 완료 — 먼저 받아 둔 출발 신호로 출발한다
```

3랩 주행, 접촉 0, 최대 정지 0.140 s.

**(2) 주행 중 비상정지 → 해제 → 출발** (`logs/tmp/v34_estop`) — 친 것: `go`, (1랩 뒤) `pose`, `stop`, `oops`, `clear`, `go`

```
[race-2] lap 1: 43.78 s
[조작] 보냈다: 위치 재설정 (/race/repose)
[ops-3] [위치 재설정] 거부: 주행 중에는 위치 재설정을 받지 않는다. 먼저 stop 을 치고 비상정지를 건다
[조작] 보냈다: 비상정지 (/race/estop)
[race-2] estop ENGAGED from /race/estop
[조작] 모르는 입력: oops — 무시했다. ...
[조작] 보냈다: 비상정지 해제 (/race/estop)
[race-2] estop released from /race/estop
[조작] 보냈다: 출발 (/race/go)
[race-2] GO from /race/go
[race-2] lap 2: 59.45 s   <- 15.0 s 비상정지가 들어 있다
[race-2] lap 3: 43.45 s / lap 4: 43.51 s
```

4랩, 접촉 0. 주행 중 `pose` 가 **거부**되는 것, 비상정지 중 잘못된 입력이 **무시**되는 것,
`clear` → `go` 로 **정상 복귀**하는 것이 한 주행에서 모두 나왔다.

**(3) Ctrl+C** (`logs/tmp/v34_ctrlc2`) — 주행 95 s 뒤 launch 과정에 SIGINT

```
[INFO] [race-2]: sending signal 'SIGINT' to process[race-2]
[race-2] last published command: (0.0, 0.0)
[race-2] run ended: signal 2
[INFO] [ops-3]: process has finished cleanly
[INFO] [localization-1]: process has finished cleanly
```

**정지 명령을 보낸 뒤 세 노드가 차례로 끝난다** — `real-v3.3` 과 같다.

### 4-C. Q1 3랩 1회 (`logs/tmp/v34_q1`)

`real-v3.3` 의 Q1 과 **같은 명령·같은 경로**로 한 번 돌렸다(조작 입력이 없는 경로, 주행 코드 비교용).

| 항목 | `real-v3.3` (`v33_q1_off`) | **`real-v3.4`** (`v34_q1`) |
|---|---|---|
| 판정 | 통과 3랩 (`pass_run: true`) | **통과 3랩 (`pass_run: true`)** |
| 랩타임 | 43.72 / 43.46 / 43.63 = 130.81 s | **44.68 / 43.42 / 43.49 = 131.59 s** |
| 물리 접촉 | 0 | **0** |
| 최대 정지 | 0.132 s | **0.132 s** |
| `align_backend` | python | **python** |
| `cmd_latency_s` / `lookahead_gain_effective` | 0.0 / 0.30 | **0.0 / 0.30** |
| `plan_age_max` | 0.217 s | **0.217 s** |
| 재시드 | 0 | **0** |

2·3랩은 0.04 s 안에서 같고, 차이는 **1랩 44.68 s 하나뿐**이다(+0.96 s). 1랩은 출발 직후 AMCL 이 자리를 잡는
구간이라 원래 흔들린다 — 같은 코드의 1랩이 43.72~44.68 s 로 관측된다(`cppq1_py` 43.73, `ops_qual` 43.96,
`v34_estop` 43.78, `v34_ctrlc2` 43.95). 합계 131.59 s 도 `real-v3.2` 의 131.54 s 와 같은 범위다.
**주행 코드 diff 가 로그 문자열 두 줄뿐**이므로(3절) 이 차이는 랩 변이로 읽는다.

## 5. 런북·점검 문서

- `real/REAL_RUNBOOK.md` 를 `real-v3.4` 기준으로 고쳤다: 머리말의 네 단어 표, 0-A(처음 준비), 0-B(당일 조작),
  1절(launch 가 하는 일 0번에 조작 입력 추가), 2-A(1회차 네 항목), 5절(Wi-Fi), 10절(매 회차), 부록 B·C·E.
- **5절이 달라졌다**: 조작이 로봇 화면으로 들어왔으므로 **Wi-Fi 가 끊겨도 `stop` 이 그대로 된다.**
  리모컨 절차는 로봇 화면까지 쓸 수 없을 때로 내려갔다.
- `real/FIRST_DRIVE_CHECKS.md` 를 이 브랜치로 가져와 조작을 새 방식으로 고쳤다.
  내용은 런북 2-A 와 같고, 다르면 런북을 따른다고 맨 앞에 적었다.

### 처음 준비 명령에서 뺀 것

| 뺀 것 | 이유 |
|---|---|
| `GIT_TERMINAL_PROMPT=0`, `read -rs GITHUB_PAT`, URL 안의 토큰, `git remote set-url`, `unset`, `history -c` | 토큰을 **비밀번호 칸에 입력**하므로 셸 변수·URL·히스토리에 토큰이 남지 않는다. 지울 것이 없으면 지우는 줄도 필요 없다 |
| `--single-branch` | 태그 하나만 받는 이득보다, 되돌릴 때(`부록 E`) 다른 태그를 바로 못 꺼내는 불편이 크다 |
| `--restart no` | `docker run` 의 기본값이라 아무 일도 하지 않는다 |
| `-e ROS_DOMAIN_ID=0` | 설정하지 않으면 ROS 2 기본값이 0 이다. 코드가 이 변수를 읽는 곳은 **없다**(`real/` 전체에서 쓰는 곳은 시험 도구 `test_ros_faults.py` 뿐) |

### `-e LIMO_MODEL=PRO` 는 **남겼다**

코드가 **실제로 쓴다.** `real/diag/diaglib.py` 의 `detect_model()` 이
`--model` → **`LIMO_MODEL`** → `/proc/device-tree/model` 순서로 기종을 정하고(88-93줄),
주행 도구는 기종이 `SIM` 으로 떨어지면 **출발을 거부한다**(`Session.__init__`, 162-167줄:
`model detection returned SIM on what is not a --sim run`). 주행 launch 는 `--model` 을 주지 않으므로
이 변수가 유일한 명시 경로다. Orin 에서는 device-tree 만으로도 `PRO` 가 나오지만,
컨테이너에서 device-tree 를 못 읽는 경우에 **출발 거부**로 끝나는 길을 이 한 줄이 막는다. 그래서 빼지 않았다.

## 6. 판정

**`real-v3.4` 로 태그한다.** 검사 12종 PASS, 입력 처리 3종 실측(조기 `go`·잘못된 입력·주행 중 비상정지와 해제 후 출발),
Ctrl+C 정상, Q1 3랩 통과(접촉 0, 최대 정지 0.132 s, 꺼진 두 스위치 그대로).
이미지는 내용이 바뀌지 않으므로(레포는 컨테이너 밖에서 clone 한다) **태그만 추가**한다.

증거: `logs/tmp/v34/checks_final`, `logs/tmp/v34_early`, `logs/tmp/v34_estop`, `logs/tmp/v34_ctrlc2`,
`logs/tmp/v34_q1`, 비교 대상 `logs/tmp/v33_q1_off`. 재현 스크립트 `logs/tmp/v34/*.sh`.

---

## 7. 실차에서 치는 명령 — 전부

### 처음 한 번 (로봇 화면, 호스트 셸)

```bash
cd ~/Documents
git clone --branch real-v3.4 https://github.com/wjchoi777/limo-roboracer-final.git
cd limo-roboracer-final
docker pull wj7777/limo_race:real-v3.4
docker run -d --name limo_race --network host --privileged \
  -v /home/agilex:/home/agilex -w /home/agilex/Documents/limo-roboracer-final \
  -e LIMO_MODEL=PRO wj7777/limo_race:real-v3.4 sleep infinity
docker exec -it limo_race bash
```

`clone` 이 물어보면 사용자 이름 `wjchoi777`, **비밀번호 칸에 토큰(PAT)** 을 붙여 넣는다.
로봇 사용자 이름이 `agilex` 가 아니면 `-v`·`-w` 의 `/home/agilex` 를 그 홈으로 바꾼다.

### 컨테이너에 들어가면 매번 (로봇 화면)

```bash
source /opt/ros/humble/setup.bash && source real/race/tools/overlay.sh
```

### 1회차 순서 (로봇 화면)

```bash
ros2 launch real/launch/checkup.launch.py                        # 바퀴 띄우고. PASS/FAIL 요약

python3 real/diag/ackermann_test.py --stand --latency-only --yes                      # 2-A-1
python3 real/diag/ackermann_test.py --stand --latency-only --latency-load $(nproc) --yes
timeout 20 ros2 topic hz /scan                                                        # 2-A-2

ros2 launch real/launch/race.launch.py speed_cap:=0.1 timeout:=60                     # 2-A-3
#   go  →  30 초 뒤  stop

ros2 launch real/launch/race.launch.py timeout:=180                                   # 2-A-4
#   go  →  1랩 뒤  stop

ros2 launch real/launch/mapping.launch.py                        # 한 바퀴 돌린 뒤 Ctrl+C 한 번
```

### 시험 당일 (로봇 화면, 이게 전부다)

```bash
docker exec -it limo_race bash
source /opt/ros/humble/setup.bash && source real/race/tools/overlay.sh
ros2 launch real/launch/race.launch.py
```

그리고 **같은 터미널에서**:

```
go        출발 (준비 완료 전에 쳐 두어도 된다)
stop      비상정지
clear     해제
pose      위치 재설정 (멈춰 있을 때만)
Ctrl+C    종료 (정지 명령을 보낸 뒤 끝난다)
```

### 두 스위치를 켤 때만 (조건은 런북 11절)

```bash
bash real/race/cpp/build.sh
# 단축어를 못 쓰면
g++ -O2 -shared -fPIC -std=c++14 -o real/race/cpp/libscan_align.so real/race/cpp/scan_align.cpp
```

그 다음 `real/config/robot.yaml` 에서 `cmd_latency_s` 에 측정값을, `align.cpp` 에 `1` 을 적는다.

### 노트북 ssh — 예비 경로 (로봇 화면을 쓸 수 없을 때만)

```bash
ssh agilex@<로봇 IP>
docker exec -it limo_race bash
source /opt/ros/humble/setup.bash && source real/race/tools/overlay.sh
ros2 topic pub --once /race/go std_msgs/msg/Bool "{data: true}"      # 출발
ros2 topic pub --once /race/estop std_msgs/msg/Bool "{data: true}"   # 비상정지
ros2 topic pub --once /race/estop std_msgs/msg/Bool "{data: false}"  # 해제
ros2 topic pub --once /race/repose std_msgs/msg/Bool "{data: true}"  # 위치 재설정
```

### 회차 끝에 (로그 올리기)

```bash
read -rs GITHUB_PAT && export GITHUB_PAT
bash real/race/tools/push_robot_logs.sh --map track --logs 'logs/run_*' --logs real/config
unset GITHUB_PAT && history -c && history -w
```
