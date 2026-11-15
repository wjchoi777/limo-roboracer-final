# 실차 런북 — LIMO PRO, 실습 1회 2시간 기준

**실차 기준 태그: `real-v3.1`**

2026-11-15. 기준 소스 **`real-v3.1` 태그**(기말 저장소 `limo-roboracer-final`). `real-v3.1` 은 real-v3 에 **주행 모드 통합**과 **경량화 1·2단계 기본값**을 더한 것이다(근거는 `real/FINAL_REPORT.md` 8절). 저장소 이전 경위는 `real/MIGRATION.md`. 계보와 측정은 `real/FINAL_REPORT.md`, 단계별 변경은 `real/REAL_V2_3.md`·`real/REAL_V2_4.md`·`real/race/REPORT_DYN_V1.md`. 이 문서가 실차 운영 지침이다.
`real/race/REAL_V1.md` 는 이전 기준본의 기록이며 절차가 다르면 이 문서를 따른다.

원칙: 2시간을 맞추기 위해 점검을 건너뛰지 않는다. `--force`, `--yes`, `--allow-reverse`, `--sim` 은
실차 명령에 쓰지 않는다. 구동 명령을 보내는 프로그램(teleop·진단·레이스)은 한 번에 하나만 띄운다.
바퀴를 띄운 상태의 확인이 끝나기 전에는 바닥에 내려놓지 않는다.
매핑·AMCL·레이스 노드는 ssh 셸에서 직접 띄우지 않고 `real/race/tools/session.sh` 로 로봇 안에 분리해 띄운다
(Wi-Fi 끊김은 이의신청 불가: ssh 가 끊겨도 노드는 계속 돌고, 다시 접속해 `racectl.py` 로 go/estop 을 보낸다).

세션·원격 제어 명령 요약(컨테이너 셸, 공통 머리말 뒤):

```bash
bash real/race/tools/session.sh amcl|mapping|race <python 인자...>   # 분리 실행(tmux 있으면 tmux, 없으면 setsid+로그)
bash real/race/tools/session.sh status                              # 살아 있는지, pid, 로그 끝
bash real/race/tools/session.sh logs race                           # 로그 따라가기(Ctrl+C 는 노드를 안 죽임)
bash real/race/tools/session.sh attach race                         # tmux 일 때만 키보드 go/e/q, 나올 때 Ctrl+b d
bash real/race/tools/session.sh stop race                           # SIGINT → SIGTERM → SIGKILL 순서로 종료(=q)
python3 real/race/tools/racectl.py go|estop|release|status          # 터미널 없이 출발·정지·해제·상태
python3 real/race/tools/set_initialpose.py --model PRO --config real/config/measured_PRO.yaml --map-name track_real [--pose x,y,yaw]
```

## 주행 명령은 하나다 (Fully Autonomous)

예선은 Q1 → buffer 1랩(장애물 설치) → Q2 → buffer 1랩(제거) → Q3 가 **끊기지 않고** 이어지고,
그 전 과정에서 키보드·컴퓨터 조작이 금지된다(출발 신호·위치 재설정·비상정지만 예외).
그래서 **Q 마다 노드를 다시 띄우지 않는다.** 모드 구분을 없앤 통합 설정 하나로 예선 전체와 본선을 달린다.

```bash
bash real/race/tools/session.sh race --model PRO --config real/config/measured_PRO.yaml \
     --map-name track_real --laps 0 --stall-timeout 0 --timeout 5400
bash real/race/tools/session.sh logs race        # 다른 셸에서 로그만 본다(노드는 안 죽는다)
python3 real/race/tools/racectl.py go            # 출발 신호 때 한 번
```

- `--mode` 는 쓰지 않는다. 기본값이 `unified`(frenet, v ≤ 1.0 m/s, a_lat ≤ 1.4, 후진 금지)이고 Q1·Q2·Q3·본선이 같은 설정이다.
- `--laps 0` 은 랩 수 제한이 없다는 뜻이고, `--stall-timeout 0` 은 멈춰 있어도 노드를 끝내지 않는다는 뜻이다.
  `--timeout` 은 0 으로 둘 수 없으므로(0 은 즉시 만료다) 예선 전 과정보다 긴 **5400 s** 를 쓴다. 예선은 8랩 ≈ 8분, 본선 10랩 ≈ 8분이다.
  `--duration` 은 주지 않는다. 즉 Q1 부터 Q3 까지, 본선 10랩까지 한 노드가 끊기지 않고 돈다.
- 장애물이 중간에 생기거나 사라져도, 앞차가 있어도 같은 설정이 대응한다(추종은 간격 유지가 기본, 추월은 공간이 확실할 때만).
- 비상정지 → 재출발: `racectl.py estop` 으로 즉시 0, 다시 `racectl.py go` 한 번으로 재출발한다(`go` 가 걸려 있는 estop 을 먼저 풀어 준다).
- 끝낼 때만 `session.sh stop race`(SIGINT → SIGTERM → SIGKILL, 마지막에 0 발행).
- 속도를 낮춰야 할 때만 `--speed-cap <값>` 을 더한다. 예선 전체에 같은 값을 쓴다(중간에 바꾸려면 노드를 다시 띄워야 하므로 FA 위반이다).

회차별 연습(2-B, 3-B, 4-B …)은 랩·시간을 잘라 보기 위해 `--laps`·`--duration` 을 쓰지만,
**예선·본선 당일에는 위 한 줄만 쓴다.**

로봇 이미지에 tmux 가 있는지는 1-B 에서 확인한다(`command -v tmux`). 시뮬 검증은 setsid 경로로 했다
(`real/race/tools/test_session_detach.sh`: 실행 셸 `kill -9` 후 노드 유지, racectl go/estop/release/go, 1랩 완주).

## 0. 실습 전 집에서 (30분)

목적: 로봇 앞에서 네트워크·인증 때문에 시간을 쓰지 않는다.

1. GitHub fine-grained PAT 발급(이 저장소 Contents: read/write, 만료 **실습 다음 날**로 짧게). 비밀번호 관리자에 저장.
   로봇에서는 토큰을 **셸 변수로만** 쓴다(`read -rs`). 파일·URL·`git config`·`gh auth login`·credential helper 에 넣지 않는다.
   실습이 끝나면 아래 "토큰 정리"를 하고, 집에 와서 PAT 를 폐기(revoke)한다.
2. 태그와 이미지 확인(집 PC):
   ```bash
   GIT_TERMINAL_PROMPT=0 git ls-remote --tags https://github.com/wjchoi777/limo-roboracer-final.git real-v3.1
   docker manifest inspect wj7777/limo_race:latest | grep -E '"architecture"|"os"' | sort -u
   ```
   통과: `refs/tags/real-v3.1` 한 줄, `arm64`/`linux` 표시. 실패: 태그가 보이지 않으면 네트워크·저장소 권한을 확인한다(다른 태그로 대체하지 않는다).
3. 준비물: 줄자(3 m), 받침대(바퀴를 띄울 상자 2개), 마스킹 테이프, 스톱워치(스마트폰), 영상 촬영 거치대,
   노트북(ssh), 장애물용 상자 2개(한 변 0.5 m 미만), 이 문서 인쇄본.
4. 이 문서의 명령을 메모 앱에 복사해 둔다. 로봇 사용자 이름(`agilex` 추정)과 홈 경로는 현장에서 확인.

## 1회차: 정지 확인·센서·실측·맵 (2시간)

### 1-A. 설치 (호스트 셸, 15분)

목적: 코드와 이미지를 받고 올바른 커밋인지 확인한다.

```bash
set +o history
read -rs GITHUB_PAT && export GITHUB_PAT
set -o history
git config --global --get-regexp credential ; ls -la "$HOME/.git-credentials" 2>&1 | tail -1
mkdir -p "$HOME/Documents" && cd "$HOME/Documents"
GIT_TERMINAL_PROMPT=0 git clone --branch real-v3.1 --single-branch "https://wjchoi777:${GITHUB_PAT}@github.com/wjchoi777/limo-roboracer-final.git" limo-roboracer-final
cd "$HOME/Documents/limo-roboracer-final"
git remote set-url origin https://github.com/wjchoi777/limo-roboracer-final.git
grep -c "${GITHUB_PAT}" .git/config
git describe --tags --exact-match && git rev-parse HEAD && git status --short
docker pull wj7777/limo_race:latest
docker image inspect --format '{{.Os}}/{{.Architecture}} {{.Id}}' wj7777/limo_race:latest
OVERLAY_FUNCTIONS_ONLY=1 source real/race/tools/overlay.sh && limo_driver_ws "$HOME/Documents"
```

통과: `real-v3.1` 출력, 상태 비어 있음, `linux/arm64`, 드라이버 워크스페이스 경로 한 줄(`~/Documents/limo_basic_ws` 또는 `~/Documents/limo_ws`,
수업 자료에 둘 다 나오므로 이 순서로 찾는다), `grep -c` 가 `0`(원격 URL 에 토큰 없음),
`credential` 설정 없음과 `~/.git-credentials` 없음(있으면 수업 공용 계정의 것일 수 있으니 지우지 말고 기록만 한다. 우리 토큰은 거기에 저장되지 않는다).
`read -rs` 앞뒤의 `set ±o history` 는 토큰 줄이 bash history 에 남지 않게 한다. 토큰이 들어간 `git clone` 줄도 history 에 남으므로 종료 때 `history -c` 를 한다.
실패: clone 인증 실패 → PAT 권한/만료 확인. 워크스페이스 없음 → 같은 명령이 `~/Documents` 아래 `install/setup.bash` 후보를 출력한다.
그중 드라이버 것을 골라 `export LIMO_DRIVER_WS=<워크스페이스 디렉터리>` 로 지정하고(호스트에서 run_robot.sh 를 띄우기 전에),
후보도 없으면 담당자에게 `limo_status` 메시지 패키지 위치 확인(2-A 의 `--manual-mode-confirmed` 절차로 넘어갈 수 있다).
기록: 커밋 해시, 이미지 ID, 로봇 사용자 이름, 호스트 ROS_DOMAIN_ID/RMW(`printenv ROS_DOMAIN_ID RMW_IMPLEMENTATION`).

### 1-B. 기존 bringup 확인과 컨테이너 진입 (호스트 셸, 10분)

```bash
source /opt/ros/humble/setup.bash && source real/race/tools/overlay.sh "$HOME/Documents"
ros2 topic list
ros2 topic info /limo_status --verbose | head -20
ros2 topic info /cmd_vel --verbose | grep -c "Publisher count\|Subscription count"
WORKDIR_HOST="$HOME/Documents" ./docker/run_robot.sh --model PRO
```

통과: `/scan /odom /tf /limo_status` 가 보이고 `/cmd_vel` 구독자(드라이버)가 1개. bringup 이 없으면 담당자의
기존 방식으로 띄운다(우리 쪽에서 드라이버를 띄우지 않는다). 컨테이너 안에서는 `pwd` 가 호스트 Documents 경로다.
`run_robot.sh` 는 찾은 드라이버 워크스페이스를 `driver workspace:` 줄로 출력하고 컨테이너에 `LIMO_DRIVER_WS` 로 넘긴다.
`/limo_status` 가 목록에 없으면 기록하고 2-A 의 `--manual-mode-confirmed` 절차를 따른다(수업 자료의 필수 토픽 목록에는 없다).

컨테이너 셸 공통 머리말(모든 컨테이너 셸에서 먼저 실행):

```bash
cd limo-roboracer-final
source /opt/ros/humble/setup.bash && source real/race/tools/overlay.sh
python3 -c "import limo_msgs.msg; print('limo_msgs ok')"
ros2 topic echo /limo_status --once | head -20
command -v tmux || echo "no tmux: session.sh uses setsid + log files, commands via racectl.py"
bash real/race/tools/session.sh status
```

통과: `driver overlay: <경로>`, `limo_msgs ok`, `motion_mode: 1`, 배터리 전압 > 10.5 V. 실패: `driver overlay: none` 이면 출력된 후보 중
드라이버 워크스페이스를 `LIMO_DRIVER_WS=<디렉터리> source real/race/tools/overlay.sh` 로 지정. import 실패면 그 워크스페이스에 `limo_msgs` 가 없는 것이다.
`motion_mode` 가 1이 아니면 리모컨/스위치로 Ackermann 모드로 바꾼다(소프트웨어로 못 바꿈).
기록: tmux 유무(세션 백엔드 `tmux` 또는 `setsid`). 이전 회차의 세션이 남아 있으면 `session.sh stop <이름>` 으로 먼저 정리.

### 1-C. 바퀴 띄우고 정지·방향 확인 (컨테이너 셸, 20분) — 필수

목적: 공용 드라이버의 (0,0) 정지, 전진·조향 방향, 명령 중단 시 정지를 눈으로 확인한다. 받침대 위, 물리 비상정지 담당자 배치.

자동 절차(바퀴 띄움 모드, 0.2 m/s):

```bash
python3 real/diag/ackermann_test.py --model PRO --config real/config/default_PRO.yaml --stand --max-speed 0.2 --timeout 300
```

`/limo_status` 가 없어 `REFUSING to drive: /limo_status never arrived` 가 나오면(1-B 에서 토픽이 없던 경우) 바퀴가 떠 있는지
다시 확인한 뒤 같은 명령에 `--force-mode` 를 붙여 돈다. 이 플래그는 받침대 위에서만 쓴다.

수동 절차(자동 절차가 거부되거나 눈으로 다시 보고 싶을 때):

```bash
timeout 3 ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.2}, angular: {z: 0.0}}'
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.0}, angular: {z: 0.0}}'
timeout 3 ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.2}, angular: {z: 0.4}}'
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.0}, angular: {z: 0.0}}'
timeout 3 ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.2}, angular: {z: -0.4}}'
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.0}, angular: {z: 0.0}}'
```

명령 중단·강제 종료 시 정지(드라이버 timeout) 확인:

```bash
timeout 20 ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.2}, angular: {z: 0.0}}' & PUB=$!
sleep 3; kill -9 $PUB; date +%T.%N
```

통과 기준(모두 충족해야 1-D 로 진행):
- 바퀴가 돌던 상태에서 `(0,0)` 한 번에 **멎는다**(처음부터 멎어 있던 것은 확인이 아님).
- `x:0.2` 에서 바퀴가 **앞으로** 돈다. `z:+0.4` 에서 앞바퀴가 **왼쪽**으로, `z:-0.4` 에서 **오른쪽**으로 꺾인다.
- 송신 프로세스를 `kill -9` 한 뒤 바퀴가 멎는다. 멎을 때까지 걸린 시간을 기록(드라이버 timeout). 멎지 **않으면**
  바닥 주행을 하지 않고 담당자에게 알린다. 이 경우 레이스 노드는 종료 시 0을 10회 이상 보내므로 정상 종료는 안전하지만,
  프로세스 강제 종료·통신 단절은 물리 비상정지에만 의존한다는 뜻이다.
기록: 세 방향 결과, kill 후 정지까지 시간, `logs/PRO_*/ackermann_*.md`.

**`/limo_status` 가 없는 로봇의 Ackermann 모드 확인(수동 모드 확인).** 수업 자료의 필수 토픽 목록에는 `/limo_status` 가 없으므로
없을 수 있다. 그 경우 레이스 노드는 `motion_mode` 를 읽을 수 없어 `REFUSING TO START` 한다. 위 1-C 에서 `z:+0.4` 에
**앞바퀴가 실제로 왼쪽으로 꺾이고** `z:-0.4` 에 오른쪽으로 꺾이는 것을 두 사람이 눈으로 확인했을 때만(차동 모드면 앞바퀴는 꺾이지 않고
좌우 바퀴 속도만 달라진다) 레이스 명령에 `--manual-mode-confirmed` 를 붙인다. 이 플래그는 `motion_mode` 검사 **하나만** 경고로
바꾸고, `/limo_status` 가 없으면 배터리도 확인되지 않는다는 경고를 남긴다. 나머지 자가 점검(scan, TF, 위치추정, 공분산)과 주행 중
watchdog 은 그대로다. 리모컨으로 모드를 바꾼 뒤에는 1-C 를 다시 해야 플래그를 쓸 수 있다. 기록: 확인한 사람 2명, 시각.

### 1-D. 센서·TF (컨테이너 셸, 15분) — 필수

```bash
python3 real/diag/topic_probe.py --model PRO --config real/config/default_PRO.yaml --window 10
ros2 run tf2_ros tf2_echo base_link $(ros2 topic echo /scan --once --field header.frame_id | tr -d '[:space:]') 2>&1 | head -8
ros2 topic hz /scan --window 50 & sleep 6; kill $!
ros2 topic hz /odom --window 50 & sleep 6; kill $!
```

`probe.md`(출력 경로가 마지막 줄에 찍힌다)에서 확인:
- `/scan` frame_id 와 `base_link -> <scan frame>` 변환이 **있음**. 없으면 장착 위치를 실측해 임시로 발행(새 컨테이너 셸):
  `ros2 run tf2_ros static_transform_publisher --x 0.124 --y 0 --z 0.10 --yaw 0 --pitch 0 --roll 0 --frame-id base_link --child-frame-id <scan frame>`
  (x: base_link 원점에서 라이다 중심까지 전방 거리, 실측값으로 바꾼다). 이 셸은 세션 내내 유지한다.
- `odom -> base_link` 가 **단일 발행**(stamp 역행 0). 역행이 있으면 드라이버와 EKF 가 둘 다 TF 를 내는 상태다. 담당자에게
  어느 쪽을 끌지 확인한다. 끌 수 없으면 `launch_amcl.py` 와 `race_node_real.py` 의 selfcheck 가 거부하므로 그날은 1-E·1-F 까지만 한다.
- `/scan` ≥ 5 Hz(10 Hz 기대), `/odom` ≥ 10 Hz, `/odom/filtered` 존재 여부(없어도 됨, `/odom` 사용).
- 라이다 240° 범위·사각 방향(후방)을 `scan_report` 의 angle_min/max 로 확인.
기록: scan frame 이름, TF 값, 각 토픽 Hz, probe.json.

### 1-E. 차체·라이다 실측 (10분) — 필수

줄자로 측정해 기록하고, 설정 사본을 만든다. 원본 YAML 은 바꾸지 않는다.

- 차체 외곽 길이·폭(앞바퀴를 최대로 꺾은 상태의 외곽 포함). 기본값 0.322 × 0.220 m 와 비교.
- base_link 원점(뒷축 중앙으로 가정, 담당자에게 확인) → 라이다 회전 중심 전방 거리 x, 좌우 y.

```bash
cp real/config/default_PRO.yaml real/config/measured_PRO.yaml
sed -n '/^body:/,/^race:/p' real/config/measured_PRO.yaml
```

`measured_PRO.yaml` 의 `body.length_m`, `body.width_m`, `body.lidar_x_m` 을 실측값으로 고친다(`nano` 또는 `sed -i`).
이후 모든 명령은 `--config real/config/measured_PRO.yaml` 을 쓴다. 차체 치수를 바꾸면 경로는 다시 만든다(1-G).

### 1-F. 바닥 저속 보정 (15분) — 필수, 1-C 통과 후

빈 바닥 2 m × 2 m, 비상정지 담당자.

```bash
python3 real/diag/quick_calib.py --model PRO --config real/config/measured_PRO.yaml --max-speed 0.2 --timeout 300
```

통과: `PASS` 또는 경고 수준. 기록할 값: 속도 비율(실측/명령), 좌·우 곡률 실측 비율, 정지 거리·지연, 직진 편향.
`INCOMPLETE`/`FAIL` 은 이유를 로그에서 읽고 재시도 1회. 계속 실패하면 값만 기록하고 진행(출발 거부 사유는 아님).

### 1-G. 맵 (30분) — 필수

출발 위치·방향을 바닥에 테이프로 표시한다(이후 모든 AMCL 초기 위치가 된다).
teleop 담당자가 **천천히(0.2–0.3 m/s) 한 바퀴** 돌린다. 매핑은 세션으로 띄우고, 한 바퀴가 끝나면 `session.sh stop mapping`
(SIGINT 를 보내 저장한다. Ctrl+C 와 같다) 으로 끝낸다. 도중에 ssh 가 끊겨도 매핑은 계속된다.

```bash
bash real/race/tools/session.sh mapping --model PRO --config real/config/measured_PRO.yaml --map-name track_real --no-precompute
bash real/race/tools/session.sh logs mapping
bash real/race/tools/session.sh stop mapping
```

매핑 품질 판정(`logs/PRO_*/mapping_real.md`, `real/race/maps/track_real/`):
- 궤적 폐합 오차(closure gap) **< 0.20 m**, 궤적 길이가 걸어서 잰 트랙 길이의 ±15 % 안.
- `map.pgm` 을 노트북으로 복사해 열어 본다(`scp`). 벽이 끊김 없이 이어지고 트랙 밖 큰 미지(회색) 덩어리가 없다.
  분리된 점 덩어리(사람·다른 차)가 남아 있으면 `removed blobs` 줄을 확인한다.
- 실패 시: 더 천천히, 벽에서 0.5 m 이상 떨어져 다시 한 바퀴. 2회 실패면 다음 회차로 넘기고 로그만 push.

경로 생성과 AMCL 확인(시간이 남을 때):

```bash
python3 real/race/precompute_real.py --model PRO --config real/config/measured_PRO.yaml --map-name track_real
bash real/race/tools/session.sh amcl --model PRO --config real/config/measured_PRO.yaml --map-name track_real
bash real/race/tools/session.sh logs amcl
```

통과: 경로 `PASS`(WARN 이면 사유 기록), AMCL 로그에 `localization is up`, `map -> base_link available`, 공분산 xx/yy < 0.05, aa < 0.03,
`odom -> base_link: single publisher`. AMCL 세션은 다음 단계까지 유지하고, 끝낼 때 `session.sh stop amcl` 로 끝낸다.

### 1-G2. 계산량 측정 (컨테이너 셸, 10분) — 필수, 맵이 끝난 뒤

로봇이 우리 노드를 돌릴 수 있는지 먼저 숫자로 본다. 시뮬 x86 에서 레이스 노드는 **코어 하나를 꽉 채우고**
(평균 100.7 %), 그 중 scan 콜백이 79~93 ms, 그 안에서 `ScanAligner.align` 이 45 ms 다(`FINAL_REPORT.md` 4b절).
Orin Nano 는 코어당 3~5배 느리므로 **경량화 없이는 `plan_stale` 정지가 반복될 수 있다.**

```bash
bash real/diag/cam_check.sh 20                       # 카메라 노드가 도는지, 얼마나 먹는지
bash real/race/tools/session.sh race --model PRO --config real/config/measured_PRO.yaml --map-name track_real --speed-cap 0.3 --laps 1 --timeout 240
bash real/diag/jetson_load.sh ~/load_lap1.csv 90 2   # 주행 중 다른 셸에서
python3 real/race/tools/racectl.py go
```

기록: `race_node_real.py` 평균·p95 %CPU, `amcl` %, bringup 합계 %, 코어 수, 그리고 주행 보고서의
`plan_ms_max`, `plan_age_max`, `tick_dt_p99`, `scan_ms_max`.

| 보이는 값 | 뜻 | 할 일 |
|---|---|---|
| race_node < 90 %, `plan_age_max` < 0.8 s | 여유 있음 | 그대로 간다 |
| race_node ≈ 100 %, `plan_age_max` 0.8~1.2 s | 한 코어가 포화 | 경량화 0단계(카메라)만 적용하고 2회차에서 다시 본다 |
| `plan_age_max` > 1.2 s 또는 로그에 `plan_stale` 반복 | 못 따라감 | 아래 순서대로 **가장 낮은 단계만** 적용하고 매번 다시 측정 |

```bash
bash real/diag/cam_check.sh 20                                   # 0단계: 카메라 없는 bringup 사본(절차는 스크립트 출력)
python3 real/diag/make_light_config.py --stage 3 real/config/measured_PRO.yaml ~/light3_PRO.yaml
# 쓸 때: --config ~/light3_PRO.yaml
```

**1·2단계는 이미 기본 설정에 들어 있다.** `real-v3.1` 의 통합 설정이 정렬 격자(1단계)와 탐지 범위·셀(2단계)을
그대로 담고 있고, 그 근거는 `FINAL_REPORT.md` **4g절·11절**(랩타임 손실 없이 scan −47 %)이다.
남은 선택지는 0단계(로봇에서만 측정 가능)와 3단계뿐이다.

| 단계 | 상태 | 시뮬 검증 결과 | 쓸 때 |
|---|---|---|---|
| 0 (카메라) | 로봇에서만 | 시뮬 측정 불가 — `cam_check.sh` 로 직접 잰다 | **가장 먼저**. 우리는 카메라를 쓰지 않는다 |
| 1 (정렬 격자) | **기본에 포함** | scan −42 %, 랩타임 기본과 동일 | 따로 할 일 없음 |
| 2 (+탐지 범위·셀) | **기본에 포함** | scan −47 %(가장 큼), 랩타임 동일하거나 더 빠름 | 따로 할 일 없음 |
| ⚠ **3** (+`check_stride`·롤아웃·**제어 20 Hz**) | 선택 | 통과 4/4지만 **Q1 랩타임 +1.7 s**(130.95 → 132.66 s), `plan_age` 상승, x86 에서 추가 CPU 이득 없음 | **0단계로도 부족할 때만.** 기록이 깎인다 |

`make_light_config.py --stage 3` 은 1·2단계 값을 다시 같은 값으로 쓰고 3단계만 더한다(기본 설정에 대고 돌려도 안전하다).
CPU 부족이 1-G2 측정으로 확인됐을 때만 적용하고, **적용 뒤 Q1 3랩을 다시 재서 랩타임이 기본과 같은지 확인**한다.
속도를 내리는 것(`--speed-cap`)은 경량화보다 **뒤**에 쓴다(기록이 직접 깎인다).

### 1-H. 로그 push (호스트 셸, 5분) — 매 회차 마지막에

```bash
cd "$HOME/Documents/limo-roboracer-final"
[ -n "${GITHUB_PAT:-}" ] || { set +o history; read -rs GITHUB_PAT && export GITHUB_PAT; set -o history; }
bash real/race/tools/push_robot_logs.sh --map track_real --logs 'logs/PRO_*' --logs real/config
git -C "$HOME/Documents/limo-roboracer-final" status --short
```

통과: `pushed robot-logs to origin (<해시>)`. `origin` 은 기말 저장소(`limo-roboracer-final`)이므로 로그도 거기 `robot-logs` 브랜치에 쌓인다. 코드 브랜치 상태는 비어 있어야 한다(설정 사본 `measured_PRO.yaml` 은 `real/config` 를
함께 올렸으므로 보존된다). push 가 실패해도 커밋은 로컬 `robot-logs` 에 남고 **다음 실행이 그 커밋을 push 한다**.
스크립트는 토큰을 push 명령 한 번에만 쓰고 git 설정·credential store 에 쓰지 않는다(push 중 수 초간 `ps` 에 URL 이 보일 수 있다).

### 1-I. 토큰 정리 (호스트 셸, 2분) — 매 회차 마지막에 반드시

```bash
unset GITHUB_PAT
grep -c "github_pat\|ghp_" "$HOME/.bash_history" 2>/dev/null; history | grep -c "github_pat\|ghp_"
history -c && history -w
ls -la "$HOME/.git-credentials" 2>&1 | tail -1
git config --global --get-regexp credential ; echo "(no output above = no helper)"
grep -rl "github_pat\|ghp_" "$HOME/Documents/limo-roboracer-final/.git/config" 2>/dev/null; echo "(no output = clean)"
docker exec limo_race bash -lc 'history -c; rm -f /root/.bash_history /root/.git-credentials; git config --global --get-regexp credential; echo container-clean'
```

통과: 두 `grep -c` 가 `0` 이 되거나(`history -c` 뒤 다시 확인) 파일이 없음, `~/.git-credentials` 없음(또는 실습 전부터 있던 것 그대로),
`.git/config` 에 토큰 없음. 그 뒤 수업 규칙대로 `docker rm -f limo_race`, `docker rmi wj7777/limo_race:latest`, 코드 삭제
(`rm -rf "$HOME/Documents/limo-roboracer-final"`)를 하고, 집에서 PAT 를 폐기한다.

## 2회차: Q1 저속 → 1.0 m/s (2시간)

전제: 1회차 1-C/1-D 통과, `track_real` 맵·경로 PASS. 매 회차 1-A(clone)·1-B 는 다시 한다(코드는 지워졌다고 가정).
맵은 `robot-logs` 브랜치에서 되돌린다:

```bash
git fetch origin robot-logs && mkdir -p real/race/maps && git --work-tree=/tmp/rl checkout origin/robot-logs -- . 2>/dev/null; \
  ls /tmp/rl/*/maps/track_real && cp -r /tmp/rl/*/maps/track_real real/race/maps/ && cp /tmp/rl/*/config/measured_PRO.yaml real/config/ 2>/dev/null; git reset -q
```

(복원이 번거로우면 1-G 를 10분에 다시 한다. 차체 설정이 바뀌면 경로는 반드시 재생성.)

### 2-A. AMCL 과 첫 20초 (20분)

AMCL 세션(유지, 한 회차 내내):

```bash
bash real/race/tools/session.sh amcl --model PRO --config real/config/measured_PRO.yaml --map-name track_real
bash real/race/tools/session.sh logs amcl
```

차를 테이프 표시에 정확히 놓는다. 다른 위치에서 시작하려면 `--initial-pose x,y,yaw` 를 주거나, AMCL 이 뜬 뒤
`set_initialpose.py --pose x,y,yaw` 로 다시 보낸다(2-D).
레이스 세션(같은 컨테이너 셸에서):

```bash
bash real/race/tools/session.sh race --model PRO --config real/config/measured_PRO.yaml --map-name track_real --speed-cap 0.2 --laps 0 --duration 20 --timeout 180
bash real/race/tools/session.sh logs race
```

로그의 SELF CHECK 가 모두 `ok`(또는 `WARN` 만, 2-A 아래 참고)이고 `type  go` 가 보이면 Ctrl+C 로 로그만 빠져나온 뒤:

```bash
python3 real/race/tools/racectl.py status
python3 real/race/tools/racectl.py go
```

`status` 는 `state=... started= estop= laps= cmd= pose=` 한 줄을 보여 준다. tmux 백엔드이면 `session.sh attach race` 안에서
`go`/`e`/`q` 를 직접 쳐도 된다(나올 때 Ctrl+b d, Ctrl+C 금지). 종료는 `session.sh stop race`(`q` 와 같은 정상 종료, 0 발행).
소프트 estop 은 **토글** 이다: 키보드 `e` 는 켜고/끄고를 번갈아, `racectl.py estop` 은 켜기, `racectl.py release` 는 끄기.
켜지면 즉시 0 을 발행하고 **출발 상태가 해제**되어, 끈 뒤에도 `go` 를 다시 보내기 전에는 움직이지 않는다.
외부에서 estop 확인(한 번은 반드시, 2-E 의 시연 절차와 같다):

```bash
python3 real/race/tools/racectl.py estop
python3 real/race/tools/racectl.py status
python3 real/race/tools/racectl.py release
python3 real/race/tools/racectl.py status
python3 real/race/tools/racectl.py go
```

통과: 차가 경로를 따라 20초 주행, `estop ENGAGED` 에서 즉시 정지(status `started=0 estop=1 cmd=0.00,0.00`),
해제 후 `go` 전까지 출발하지 않음(status `state=wait started=0 estop=0`), `go` 뒤 재출발.

**ssh 가 끊겼을 때**: 노드는 그대로 돈다. 노트북에서 다시 접속 → 호스트에서 `./docker/run_robot.sh --model PRO` 로 컨테이너에 다시
들어가 공통 머리말 → `session.sh status` → `session.sh logs race`. 정지가 필요하면 `racectl.py estop`, 끝내려면 `session.sh stop race`.
Wi-Fi 가 끊긴 동안은 물리 비상정지 담당자만 차를 세울 수 있다(상한 `--duration`/`--laps` 를 항상 준다).
보고서(`logs/PRO_*/race_node_real.md`)에서 `max |lateral error| < 0.20 m`, `tick_dt_max < 0.10 s`, `plan() max < 45 ms`,
`tf age max < 0.3 s`, `stop reasons` 가 estop 외에 없음.
실패 시: `REFUSING TO START` 사유를 고친다(TF 중복, status 없음, 공분산). 보호를 끄지 않는다.
`no /limo_status message, cannot confirm Ackermann mode` 만 남고 1-C 의 수동 모드 확인을 마쳤으면 레이스 명령에
`--manual-mode-confirmed` 를 붙인다(SELF CHECK 에 `WARN` 줄로 남고 보고서에 기록된다). `--force` 는 쓰지 않는다. 출발 후 바로 정지하면
`holding, stop reasons:` 줄을 읽는다(`scan_stale/plan_stale` 은 계산 시간, `localization_untrusted` 는 AMCL 수렴).

### 2-B. 1랩 → 3랩, 속도 단계 상향 (70분)

속도를 올릴 때마다 1-G2 의 `jetson_load.sh` 를 한 번씩 같이 돌려 `race_node_real.py` %CPU 와
`plan_age_max` 가 어떻게 변하는지 기록한다(속도가 오르면 탐지 범위가 늘어 scan 비용도 오른다).


한 번에 한 가지만 바꾼다. 순서: 0.2 → 0.3 → 0.5 → 0.7 → 1.0 m/s. 각 단계 3랩, 외부 스톱워치·영상 병행.

```bash
bash real/race/tools/session.sh race --model PRO --config real/config/measured_PRO.yaml --map-name track_real --speed-cap 0.3 --laps 0 --duration 300 --timeout 420
bash real/race/tools/session.sh logs race
python3 real/race/tools/racectl.py go
```

`--laps 0` 으로 두고 외부 관찰자가 3랩을 세면 `session.sh stop race`(tmux 면 `q`)로 끝낸다(노드의 랩 수는 참고값; 위치가 튀어 랩이 과소·과다 계수될 수 있다.
`laps_rejected` 가 보고서에 있으면 그 구간을 영상으로 확인). 자동 종료를 쓰려면 `--laps 4` 처럼 한 바퀴 여유를 둔다.

단계 상향 기준(모두 충족 시 다음 속도): 3랩 벽 접촉 0, `max_stop_s < 2 s`, `depart_over_0_6_m = 0`, `tick_late` 가 전체 tick 의 1 % 미만.
한 단계에서 2회 실패하면 그 속도에서 멈추고 기록한다. 속도를 올리기 전에 `lookahead` 나 경로를 만지지 않는다.

기록(단계별): 외부 랩타임 3개와 노드 랩타임, `max_stop_s`, `lat_err_max_m`, `tick_dt_max/p99`, `plan_ms_max`, `scan_ms_max`,
`tf_age_max`, `v_meas/v_cmd` 비율(CSV 평균), 곡률 실현 비율(`kappa_cmd` 대 odom yaw rate/v).

### 2-C. 종료 안전 확인 (10분)

주행 중(0.3 m/s) `session.sh stop race` → SIGINT 로 즉시 정지, 로그 마지막 `last published command: (0.0, 0.0)`.
다시 띄워 주행 중 `session.sh status race` 로 PID 를 읽고 `kill -TERM <PID>` → 정지 확인(stop 이 TERM 까지 가는 경우와 같다).
둘 다 기록.

### 2-D. 차를 뺐다가 다시 놓는 경우 (재위치 추정)

규정: 트랙에서 뺀 차는 **나갔던 위치**에 다시 놓고, 초기 위치 전송은 키보드 사용 예외다. AMCL 은 들어 옮기는 동안 odom 이 멈추므로
다시 놓은 자리로 알려 줘야 한다.

1. 빼기 전에 `racectl.py estop`(또는 이미 멈춘 상태) → `racectl.py status` 의 `pose=x,y,yaw` 를 적는다. 노드가 죽어 있으면
   `logs/PRO_*/race_raw.csv` 마지막 줄의 pose 를 쓴다.
2. 차를 들어 올려 옮긴다. AMCL·레이스 세션은 끄지 않는다.
3. 나갔던 자리(또는 테이프 출발 표시)에 바퀴 방향까지 맞춰 놓는다.
4. 초기 위치 전송(한 줄):
   ```bash
   python3 real/race/tools/set_initialpose.py --model PRO --config real/config/measured_PRO.yaml --map-name track_real --pose <x>,<y>,<yaw>
   ```
   출발 표시에 놓았으면 `--pose` 없이(저장된 `start_pose.yaml` 사용). 출력의 `PASS: covariance within the self check limits` 와
   `m from the seed` 가 0.3 m 안인지 본다. `WARN` 이면 2초 뒤 한 번 더 보내고, 그래도 크면 차 위치를 다시 맞춘다.
5. `racectl.py release` → `racectl.py status` 가 `state=wait` → `racectl.py go`. AMCL 공분산이 아직 크면 노드가
   `localization_untrusted` 로 스스로 홀드하고 수렴 뒤 출발한다.
기록: 뺀 이유, 적어 둔 pose, set_initialpose 출력, 재출발까지 시간.

### 2-E. 킬 스위치 시연 (검사용, 5분)

소프트 estop 은 토글식이다(`/race/estop` true/false, 키보드 `e`). 심사자 앞에서 0.3 m/s 주행 중:

1. `python3 real/race/tools/racectl.py estop` → 차가 즉시 멈추고 로그에 `estop ENGAGED from /race/estop`, status `started=0 estop=1 cmd=0.00,0.00`.
2. `python3 real/race/tools/racectl.py release` → 차는 **움직이지 않는다**. status `state=wait started=0 estop=0`.
3. `python3 real/race/tools/racectl.py go` 를 보내기 전까지 재출발하지 않음을 보여 준 뒤, 필요하면 `go` 로 재출발.
tmux 백엔드면 attach 한 창에서 `e`(켜기) → `e`(끄기) → `go` 로 같은 시연을 한다.

하드웨어 킬 스위치(실차 확인 항목, 1회차 받침대 위에서): 리모컨으로 모드를 바꾸면(원격 조종 모드 또는 Ackermann 이 아닌 모드)
드라이버가 `/cmd_vel` 을 무시하는지, `/limo_status` 가 있으면 `motion_mode` 가 바뀌어 노드가 1 s 안에 `wrong_motion_mode` 로
0 을 유지하는지 확인한다. 방법: `timeout 20 ros2 topic pub --rate 10 /cmd_vel ... x: 0.2` 로 바퀴를 돌리며 리모컨 모드를 전환 →
바퀴가 멎는지, 멎기까지 시간을 기록. `/limo_status` 가 없는 로봇은 소프트웨어가 모드 전환을 알 수 없으므로 이 결과가 하드웨어
킬 스위치의 유일한 근거다. 리모컨 모드 전환 뒤 Ackermann 으로 돌아오면 1-C 를 다시 한다.

## 3회차: Q2 정적 장애물 (2시간)

전제: 2회차에서 0.5 m/s 이상 3랩 안정. 장애물: 한 변 0.5 m 미만 상자 2개, 간격 1 m 이상, 통과 폭 0.5 m 이상, 출발선 3 m 안에는 놓지 않음.

### 3-A. 장애물 없이 재확인 (15분)
2-A 와 같이 0.5 m/s 1랩. AMCL 수렴과 경로 상태 확인.

### 3-B. 장애물 1개 → 2개, 저속 (60분)

```bash
bash real/race/tools/session.sh race --model PRO --config real/config/measured_PRO.yaml --map-name track_real --speed-cap 0.5 --laps 0 --duration 300 --timeout 420 --debug-plans
python3 real/race/tools/racectl.py go
```

장애물 위치를 매 시도 바꾼다(직선 중앙, 코너 입구, 코너 출구, 벽 쪽 붙임). 시도별로 기록:
접촉 여부, 회피 오프셋 방향·크기(`obstacle idx ... offset` 로그), `max_stop_s`, `relax_stats`, `rejoin_count`, 정지 4.5 s 초과 횟수.
`--debug-plans` 는 불가능 판정 입력을 `plan_debug_*.npz` 로 남긴다(집에서 재생).
통과: 2개 장애물 3랩 무접촉 2회 연속. 그 뒤 `--speed-cap 0.8`(q2 상한)로 한 번.
실패 패턴별 대처: 장애물 앞 정지 지속 → 장애물 간격·통과 폭을 규칙 하한보다 넉넉히 놓고 재시도(규칙 하한에서만 실패하면 기록하고 넘어감).
벽 접촉 → 속도 한 단계 내림. 유령 장애물(`ghost_avoid_events` > 0) → AMCL 공분산·scan 정렬 품질(`align q`) 확인.

### 3-C. 로그 push (5분)
1-H 와 같다. `plan_debug_*.npz` 는 수 MB 이므로 함께 올린다.

### 3-D. Frenet 플래너로 바꿔 보기 — 선택, 3-B 가 규칙 하한에서 실패할 때만

`real-v2.4` 부터 두 플래너가 한 태그 안에 있다. **통합 설정의 기본값은 예선·본선 모두 frenet 하나다**(근거는 `real/FINAL_REPORT.md` 3절·11절). 바꾸는 방법은 셋 중 하나다.
코드·안전 장치·명령·로그는 같고 계획 생성만 다르다.

```bash
# (1) 그 주행만 바꾸기 — 권장
python3 real/race/race_node_real.py --model PRO --config real/config/measured_PRO.yaml --map-name track_real \
  --planner offset --speed-cap 0.5 --laps 0 --duration 300 --timeout 420 --debug-plans
#   (통합 설정의 기본값은 frenet 이므로, 위 명령은 offset 으로 되돌려 보는 쪽이다. 반대로 바꿀 때는 --planner frenet)

# (2) 설정으로 고정 — config 한 줄 (race.modes.unified.planner)
#     race: modes: unified: { planner: frenet, speed_max: 1.0, a_lat_max: 1.4, allow_reverse: false }

# (3) 설정과 무관하게 전부 — config 한 줄 (race.obs2.planner: frenet)
```

우선순위는 `--planner` > `race.modes.<mode>.planner` > `race.obs2.planner` 다.
`race_node_real.json` 의 `planner` 항목에 실제로 쓴 플래너가 남는다.

- 먼저 장애물 없이 1랩: `planner` 가 `frenet`, `plan_ms_max` 가 2 ms 아래(장애물 없으면 계획 비용 ≈ 0)인지 본다.
- 장애물 1개 → 2개(간격 1 m, 지그재그 배치 포함). 3-B 와 같은 항목을 기록하고, 추가로 `relax_stats` 의
  `stage0/1/2`, `tried_creep`, `yield`, `dynamic_treated_static`, `no_feasible_plan`, `budget_exhausted` 를 적는다.
- **Jetson 계산 시간**(시뮬 `--plan-slowdown 5` 로 측정한 결론, `REAL_V2_4.md`):
  `plan_age_max` 가 1.2 s 를 넘거나 로그에 `plan_stale` 이 반복되면 **`race.obs2.frenet.check_stride` 를 2 로** 올린다
  (010 world ×5 에서 plan_stale 38행 → 11행, plan_age 1.64 → 1.54 s). 대신 각진 통과에서 여유를 2~3 cm 낙관하므로,
  이때는 `--speed-cap` 을 한 단계 내려서 쓴다.
  **`budget_ms` 를 내리거나 `beam`·`max_gates` 를 줄이는 것은 하지 말 것**: 탐색이 실패해 완화 단계가 더 돌기 때문에
  오히려 느려진다(예산 30·beam 2·게이트 2: plan_stale 37~40행, plan_age 1.72~1.75 s). `rollout_candidates` 만 1 로
  줄이는 것도 더 나빴다(stale 69행).
- 정지 뒤 재출발: 멈춘 지 2 s(`restart_after_s`)가 지나면 여유 양수 후보를 0.1 m/s(`creep_mps`)로 허용한다. 이때도 접촉하면 `creep_obs_clear_m` 을 0.03 으로 올리고 기록한다.
- 돌아가기: `--planner offset`(또는 플래그를 빼면 기본 offset). 후진 플래그는 쓰지 않는다.
- 시뮬 근거: 정적 20종 frenet 대 offset, Q1 회귀, slowdown 5 는 `real/REAL_V2_4.md` 와 `real/race/REPORT_PLANNER_V1.md` 11절.

## 4회차: 동적 장애물·본선 race·Q3 (2시간)

3회차까지 Q1(2회차)·Q2 정적(3회차)이 끝난 상태에서 시작한다. 이 회차는 **다른 차량이 있는 상황**과 Q3 기록이 목표다.
시뮬 근거는 `real/race/REPORT_DYN_V1.md`(차량형 상대차 8종)와 `real/FINAL_REPORT.md` 성능표다.

### 4-A. 장애물 없이 재확인 (10분)
```bash
bash real/race/tools/session.sh race --model PRO --config real/config/measured_PRO.yaml --map-name track_real --speed-cap 0.5 --laps 1 --timeout 180
python3 real/race/tools/racectl.py go
```
통과: 1랩 완주, `planner` 가 의도한 값, `plan_ms_max` < 50 ms, `plan_age_max` < 1.0 s, 정지 4.5 s 초과 0.
실패: 3회차와 같은 대처. 이 단계가 안 되면 4회차의 나머지를 하지 않는다.

### 4-B. 앞차 추종 — 사람이 끄는 상자 또는 다른 차 (40분)
한 사람이 트랙 위를 **같은 방향으로** 0.3 m/s 정도로 걸으며 LIMO 크기 상자(또는 상대 차)를 앞에서 끈다.
우리 차는 통합 설정 그대로 `--speed-cap 0.5` 만 붙여 출발한다. 간격이 1 m 이하로 좁아지면 걷는 사람이 멈춰 보고, 다시 걷는다.
```bash
bash real/race/tools/session.sh race --model PRO --config real/config/measured_PRO.yaml --map-name track_real --speed-cap 0.5 --laps 3 --stall-timeout 0 --timeout 600
python3 real/race/tools/racectl.py go       # 사람이 먼저 걷기 시작한 뒤
python3 real/race/tools/racectl.py estop    # 위험하면 즉시
```
기록: 최소 간격(줄자·영상), `max_stop_s`, `stop_reasons` 분포, `rejoin_giveups`, `wall_creep_events`, `reseed_events`, 접촉 여부.
통과: 3랩 무접촉, 5 s 이상 정지 0회, 앞사람이 멈췄을 때 우리 차도 멈추고 **다시 움직인다**.
실패 패턴:
- 앞차 뒤에서 멈춘 채 안 움직임 → 로그에서 `rejoin_blocked` 또는 `localization_untrusted` 를 본다.
  전자면 `rejoin_giveups` 가 올라가는지(3 s 뒤 경로 추종으로 되돌아오는지) 확인, 후자면 2-D 의 `set_initialpose.py`.
- 앞차를 들이받음 → 즉시 `estop`, 속도 한 단계 내림(0.5 → 0.3), 간격 기록. 시뮬에서 접촉이 난 유일한 조건은
  **상대차가 우리보다 빠른데 뒤에서 들어온 경우**다(후방 추돌, 규칙상 들어온 쪽 경고).

### 4-C. 본선 연습 — 상대 차 1:1 (30분)
반대편 출발선에서 같은 방향, 예선과 **같은 통합 설정**(후진 플래그는 거부된다). 정적 장애물 3개는 규칙대로 놓고,
선두가 절반 랩을 돌면 심판이 치운다는 가정으로 사람이 치운다.
```bash
bash real/race/tools/session.sh race --model PRO --config real/config/measured_PRO.yaml --map-name track_real --speed-cap 0.7 --laps 10 --stall-timeout 0 --timeout 900
python3 real/race/tools/racectl.py go
```
기록: 완주 랩, 접촉(가벼운 접촉·후방 추돌은 경고), 추월 시도 횟수와 결과, `max_stop_s`.
통과: 10랩 또는 심판 종료까지 큰 충돌 없이 완주, 5 s 이상 정지 0회.
맵은 **혼자 만든다**(다른 차가 맵에 찍히면 영구 장애물이 된다).

### 4-D. Q3 최단 랩 (20분)
```bash
bash real/race/tools/session.sh race --model PRO --config real/config/measured_PRO.yaml --map-name track_real --speed-cap <2회차 최고 안정 속도> --laps 0 --duration 60 --timeout 180
python3 real/race/tools/racectl.py go
```
외부 스톱워치와 `race_node_real.json` 의 `laps` 를 함께 기록한다. 통과: 1분 안에 최소 1랩, 이탈·접촉 0.

### 4-E. 로그 push (5분)
1-H 와 같다.

## 플래너와 되돌리기

통합 설정의 기본 플래너는 frenet 하나다(근거는 `real/FINAL_REPORT.md` 11절). 바꾸는 방법은 3-D 와 같다:
`--planner offset|frenet` > `race.modes.unified.planner` > `race.obs2.planner`.

| 상황 | 할 일 |
|---|---|
| 한 주행만 다른 플래너로 | 그 주행에 `--planner <값>` 을 붙인다 |
| 회차 내내 고정 | config 의 `race.modes.unified.planner` 한 줄 |
| 전부 offset(= real-v2.3 거동) | `race.modes.unified.planner: offset`, 또는 주행마다 `--planner offset` |
| **real-v3 가 의심스러울 때 태그째 되돌리기** | 아래 절차 |

```bash
# 로봇에서 real-v2.4 로 되돌리기 (clone 디렉터리에서)
cd ~/limo-roboracer-final
git fetch --tags origin
git checkout real-v2.4
git status --short            # 비어 있어야 한다
git describe --tags           # real-v2.4
# 경로·설정은 태그에 들어 있으므로 재생성 없이 2-A 부터 다시 시작한다.
# measured_PRO.yaml 처럼 회차 중에 만든 설정 파일은 태그 밖이므로 따로 보관한다(1-E).
```
`real-v2.4` 는 offset 기본·frenet 옵션까지만 있는 기준이고, 작업 3 의 복귀 수정(끼임 creep, 복귀 포기,
정지 중 AMCL 재seed)은 들어 있지 않다. 되돌린 뒤에는 "앞차 뒤에서 영구 정지" 가 다시 날 수 있으므로
4-B 는 하지 않는다.

## 매 회차 반드시 포함

| 항목 | 명령/방법 | 통과 |
|---|---|---|
| 바퀴 띄우고 0 명령 | 1-C | 멎음 |
| 전진·좌우 조향 방향 | 1-C | x+ 전진, z+ 좌회전 |
| Ackermann 모드 | `/limo_status` motion_mode 1, 없으면 1-C 수동 모드 확인 + `--manual-mode-confirmed` | 받침대에서 좌우 조향 확인 |
| 세션 백엔드 | 1-B `command -v tmux`, `session.sh status` | tmux 또는 setsid 기록, 이전 세션 없음 |
| estop(킬 스위치 시연) | 2-A/2-E `racectl.py estop`→`release`→`go` 또는 `e` | 즉시 0, 해제 후 `go` 필요 |
| 하드웨어 킬 스위치 | 2-E 리모컨 모드 전환(받침대) | 바퀴 멎음, 시간 기록 |
| 노드 강제 종료 시 정지 | 2-C(`session.sh stop`, SIGTERM), 1-C(kill -9 송신기) | 0 발행 또는 드라이버 timeout 정지 |
| ssh 끊김 뒤 복귀 | 2-A 재접속 → `session.sh status`/`logs`, `racectl.py status` | 노드 유지, 명령 전달 |
| 재위치 추정 | 2-D `set_initialpose.py` | `PASS`, seed 오차 < 0.3 m |
| 차체·라이다 TF 실측 → 설정 | 1-E, `measured_PRO.yaml` | 경로 재생성 후 selfcheck 통과 |
| odom TF 중복 | 1-D probe, selfcheck | stamp 역행 0 |
| 매핑 품질 | 1-G | 폐합 < 0.2 m, 벽 연속 |
| AMCL 초기 위치 | 테이프 표시 위치, `--initial-pose` 또는 `set_initialpose.py` | 공분산 xx/yy < 0.05 |
| 속도 단계 상향 | `--speed-cap` 0.2→0.3→0.5→0.7→1.0 | 단계 기준 충족 |
| 외부 타이머 | 스톱워치 + 영상 | 노드 랩타임과 함께 기록 |
| 로그 push | 1-H `push_robot_logs.sh` | `pushed robot-logs` |
| 토큰 정리 | 1-I `unset`, `history -c`, `~/.git-credentials`·`.git/config` 확인 | 토큰 흔적 0 |

## 다음 판단을 위한 지표

보고서 `race_node_real.json` 의 키와 외부 기록을 회차·시도별 표로 모은다.

| 지표 | 출처 | 판단 |
|---|---|---|
| 박힘(정지 후 복구 실패) 빈도 | `max_stop_s`, `rejoin_count`, `rejoin_handovers`, 영상 | 회당 1회 이상이면 속도 내림 또는 국소 플래너 교체 검토 |
| 정지 4.5 s 초과 횟수 | `max_stop_s`, CSV `stop_reasons` 구간 | 1회라도 있으면 원인(`stop_reasons`)별 분류 |
| 곡률 실현 비율 | quick_calib `kappa_realized`, CSV `kappa_cmd` 대 odom yaw/v | 0.85 미만이면 `kappa_max`·경로 cap 재검토(드라이버 변환 먼저 확인) |
| 속도 실현 비율 | quick_calib `speed_ratio`, CSV `v_meas/v_cmd` | 0.9–1.1 벗어나면 `speed_cmd_gain` 이 아니라 드라이버/배터리 확인 |
| 계획 시간 | `plan_ms_max`, `scan_ms_max`, `scan_cb_overruns` | frenet 에서 50 ms 상회가 지속되면 `check_stride` 2(3-D). **`budget_ms`·`beam`·`rollout_candidates` 를 줄이면 오히려 느려진다**(`REAL_V2_4.md` 3절 측정) |
| 제어 주기 | `tick_dt_max`, `tick_dt_p99`, `tick_late` | p99 > 0.05 s 면 `--threads`, CPU 점유 확인 |
| 위치추정 | `tf_age_max`, `/amcl_pose` 공분산, `align quality_mean`, `laps_rejected` | 튐이 있으면 AMCL `alpha*`·`max_beams` 조정보다 맵 품질 먼저 |
| 벽/장애물 여유 | `body_wall_clr` 최소, `relax_min_obs_clear` | 0.05 m 미만 반복이면 차체 치수·맵 재확인 |
| 유령 장애물 | `ghost_avoid_events`, `tracks_seen` | > 0 이면 scan 정렬·yaw 공분산 확인 |
| 복귀 포기(경로 추종 반환) | `rejoin_giveups`, 로그 `handing back to path following` | 회당 3회 이상이면 그 지점의 자세·벽 여유를 기록하고 속도 한 단계 내림 |
| 끼임 creep | `wall_creep_events`, 로그 `rejoin wedged` | 0 이 정상. 반복되면 벽 여유 0.05 m 이하로 붙는 구간을 맵·경로에서 확인 |
| 정지 중 AMCL 재seed | `reseed_events`, 로그 `re-seeded AMCL` | 1회는 정상 회복. 3회 이상이면 맵 품질·주변 장애물(차량) 배치를 기록 |

## 실패 시 공통 대처

- `REFUSING TO START`: 사유별로 고친다. `--force` 는 쓰지 않는다.
- `vehicle_status_missing`: `source real/race/tools/overlay.sh` 로 overlay 확인, `/limo_status` 발행 확인. 노드는 토픽이 나타나면 2 s 안에 자동 구독한다.
  토픽 자체가 없는 로봇이면 1-C 수동 모드 확인 후 `--manual-mode-confirmed`(motion_mode 검사만 생략, 받침대 조향 확인이 전제).
- `map -> odom` 이중 발행: 이전 AMCL 이 남아 있는 경우. `session.sh status` 로 남은 amcl 세션을 보고 `session.sh stop amcl`.
  세션 밖에서 띄운 것이면 `ps -eo pid,args | grep -E "amcl|map_server|lifecycle" | grep -v grep` 로 PID 확인 후 `kill -TERM <PID>`.
- `racectl.py` 가 `no subscriber` / `no /race/state`: 레이스 노드가 없거나 다른 ROS_DOMAIN_ID 다. `session.sh status race` 와
  `printenv ROS_DOMAIN_ID` 를 같은 컨테이너 셸에서 확인.
- 랩이 이상하게 빨리 찍힘: `laps_rejected` 확인, 외부 랩 수를 기록으로 쓴다.
- 차가 벽 쪽으로 붙어 멈춤: real-v3 는 2 s 뒤 벽 여유 없이 0.15 m/s 로 기어 나오려 하고(`wall_creep_events`), 3 s 동안
  복귀 목표를 못 찾고 정상 플랜이 열려 있으면 경로 추종으로 되돌린다(`rejoin_giveups`). 그래도 안 움직이면
  `racectl.py estop` → 리모컨 또는 손으로 빼내 2-D 절차(`set_initialpose.py --pose`)로 재시작. 후진 플래그는 쓰지 않는다.
- 앞차·상대차 옆에서 멈춘 뒤 `localization_untrusted` 가 계속됨: real-v3 는 정지 상태에서 2 s 뒤 마지막으로 믿은
  자세로 AMCL 을 다시 심는다(`reseed_events`). 그래도 공분산이 한계를 넘으면 차를 빼고 2-D 절차.
