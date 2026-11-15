# 실차 런북 — LIMO PRO, Roboracer 기말

**실차 기준 태그: `real-v3.2`**  (이미지 `wj7777/limo_race:real-v3.2`)

2026-11-15. 기준 소스는 `real-v3.2` 태그(저장소 `wjchoi777/limo-roboracer-final`)다.
`real-v3.2` 는 `real-v3.1`(주행 모드 통합 + 경량화 1·2단계 기본값)의 **주행 코드와 설정값을 그대로 두고 실행 방식만 단순화**한 것이다.
무엇이 어떻게 바뀌었는지와 검증 결과는 `real/REPORT_SIMPLE_OPS.md`, 성능·설계 근거는 `real/FINAL_REPORT.md`,
저장소 이전 경위는 `real/MIGRATION.md` 에 있다. 절차가 다르면 **이 문서를 따른다**.

사람이 치는 명령은 세 가지 launch 와 네 줄의 `ros2 topic pub` 뿐이다. 래퍼 스크립트도, alias 도 쓰지 않는다.

- **로봇 화면**(로봇에 붙은 모니터·키보드): 컨테이너에 들어가서 launch 를 띄운다.
- **노트북**: ssh 로 로봇에 접속해 같은 컨테이너에 들어가서 출발·비상정지·해제·위치 재설정만 보낸다.

---

## 0-A. 처음 차를 받았을 때 치는 명령

### 로봇 화면에서 (호스트 셸)

```bash
cd ~/Documents
read -rs GITHUB_PAT
GIT_TERMINAL_PROMPT=0 git clone --branch real-v3.2 --single-branch \
  "https://wjchoi777:${GITHUB_PAT}@github.com/wjchoi777/limo-roboracer-final.git" limo-roboracer-final
cd limo-roboracer-final && git remote set-url origin https://github.com/wjchoi777/limo-roboracer-final.git
unset GITHUB_PAT && history -c
docker pull wj7777/limo_race:real-v3.2
docker run -d --name limo_race --network host --privileged --restart no \
  -v /home/agilex:/home/agilex -w /home/agilex/Documents/limo-roboracer-final \
  -e ROS_DOMAIN_ID=0 -e LIMO_MODEL=PRO wj7777/limo_race:real-v3.2 sleep infinity
docker exec -it limo_race bash
```

로봇 사용자 이름이 `agilex` 가 아니면 위 두 곳(`-v`, `-w`)의 `/home/agilex` 를 그 사용자의 홈으로 바꾼다
(`echo $HOME` 으로 확인). 컨테이너 이름은 `limo_race` 로 고정이고, 로봇 화면과 노트북 ssh 가 **같은 이 컨테이너**에
`docker exec -it limo_race bash` 로 들어간다. 수업 bringup 은 호스트(또는 수업 컨테이너)에서 돌고, 우리 컨테이너는
`--network host` 로 토픽만 공유한다 — 장치는 매핑하지 않는다.

### 로봇 화면에서 (컨테이너 셸 — 들어가면 매번 이 두 줄부터)

```bash
source /opt/ros/humble/setup.bash && source real/race/tools/overlay.sh
ros2 topic list
```

그 다음 순서대로:

```bash
ros2 launch real/launch/checkup.launch.py            # 바퀴를 띄워 놓고. PASS/FAIL 요약이 나온다
ros2 launch real/launch/mapping.launch.py            # 한 바퀴 돌린 뒤 Ctrl+C 한 번
ros2 launch real/launch/race.launch.py               # 주행. 이 터미널은 그대로 둔다
```

### 노트북에서 (ssh)

```bash
ssh agilex@<로봇 IP>
docker exec -it limo_race bash
source /opt/ros/humble/setup.bash && source real/race/tools/overlay.sh
ros2 topic pub --once /race/go std_msgs/msg/Bool "{data: true}"
```

---

## 0-B. 시험 당일 사람이 치는 명령

### 로봇 화면 (3줄)

```bash
docker exec -it limo_race bash
source /opt/ros/humble/setup.bash && source real/race/tools/overlay.sh
ros2 launch real/launch/race.launch.py
```

맵이 전날 것이고 트랙이 같다면 매핑은 다시 하지 않는다. 트랙이 바뀌었으면 `race` 대신
`mapping.launch.py` 를 먼저 한 번 돌린다(0-A 와 같다).

### 노트북 ssh (4줄, 필요한 것만)

```bash
ssh agilex@<로봇 IP>
docker exec -it limo_race bash
source /opt/ros/humble/setup.bash && source real/race/tools/overlay.sh

# 출발 신호
ros2 topic pub --once /race/go std_msgs/msg/Bool "{data: true}"

# 비상정지 (즉시 0, 출발 상태도 풀린다)
ros2 topic pub --once /race/estop std_msgs/msg/Bool "{data: true}"

# 비상정지 해제 (해제만 한다. 차는 움직이지 않는다)
ros2 topic pub --once /race/estop std_msgs/msg/Bool "{data: false}"

# 위치 재설정 (차를 들어 옮긴 뒤, 저장된 출발 위치로 AMCL 재시드)
ros2 topic pub --once /race/repose std_msgs/msg/Bool "{data: true}"
```

- 비상정지 뒤 재출발은 **해제 → 출발** 두 줄이다.
- 위치 재설정은 **차가 멈춰 있을 때만** 받는다(출발 대기 또는 비상정지 상태). 주행 중에 보내면
  `[위치 재설정] 거부: 주행 중에는 ...` 이 찍힌다 — 먼저 비상정지를 보낸다. 주행 중 재시드는 위치가 튀어
  유령 장애물과 긴 정지를 만든다(시뮬에서 확인).
- 위치 재설정 한 줄은 **저장된 출발 표시 위치**로 다시 심는다. 다른 자리에 놓았으면 부록 C 의
  `set_initialpose.py --pose x,y,yaw` 를 쓴다.
- `--once` 는 구독자가 붙을 때까지 기다린 뒤 발행하고 0.1 s 더 살아 있다가 끝난다. 그래서 `racectl.py` 에서 고친
  "발행 직후 노드 파괴로 메시지 유실" 문제가 이 방식에는 없다(시뮬에서 estop·해제·출발·재설정 각각 확인했다,
  `real/REPORT_SIMPLE_OPS.md` 4절). 그래도 비상정지는 **로봇 화면 터미널에 `비상정지 1` 이 찍히는지 눈으로 확인한다.**
- 한 번 보낸 뒤 반응이 없으면 같은 줄을 한 번 더 보낸다. 그래도 없으면 `ros2 topic list` 로 `/race/go` 가 보이는지,
  `ROS_DOMAIN_ID` 가 같은지 본다.

---

## 1. 주행 launch 가 하는 일

`ros2 launch real/launch/race.launch.py` 한 줄이 다음을 순서대로 한다.

1. `real/config/robot.yaml` 을 읽는다(설정 파일은 이 하나다). `light_stage` 가 3이면 그 사본을 만들어 쓴다.
2. 맵과 전역 경로(`real/race/maps/track/`)가 있는지 보고, 없으면 **매핑을 먼저 하라고 화면에 안내하고 끝낸다.**
3. `map_server` + `amcl` + `lifecycle_manager` 를 띄우고 **저장된 출발 위치(`start_pose.yaml`)로 자동 시드**한다.
4. 위치추정이 올라오면(실패하면 사유와 다음 행동을 찍고 끝낸다) 주행 노드와 상태 출력 노드를 띄운다.
5. 주행 노드가 먼저 **위치추정 수렴**을 기다린다. 화면에 `위치추정 수렴 대기 N s: /amcl_pose ...` 가 1 초마다 찍히고,
   공분산이 한계 안에서 1.5 s 이상 유지되면 자가 점검(SELF CHECK)을 찍고 **출발 준비 완료** 를 띄운다.
   - 수렴하기 전에는 "출발 준비 완료" 가 나오지 않는다. 45 s 안에 수렴하지 않으면 사유와 다음 행동을 찍고 끝낸다.
   - **출발 신호를 먼저 보내 두어도 된다.** 수렴 전에 도착한 출발 신호는 기억해 두고 수렴 직후 자동으로 출발한다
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

## 3. 매핑 launch

```bash
ros2 launch real/launch/mapping.launch.py
```

1. 출발 위치·방향을 바닥에 테이프로 표시한다(이후 모든 AMCL 초기 위치가 된다).
2. 리모컨으로 **0.2~0.3 m/s 로 천천히 한 바퀴** 돈다. 벽에서 0.5 m 이상 떨어져 돈다.
3. 한 바퀴가 끝나면 그 터미널에서 **Ctrl+C 를 한 번만** 누른다.
4. 그 뒤 맵 저장 → 전역 경로 계산이 이어진다. **끝날 때까지 기다린다**(x86 측정 10.5 s, Orin 환산 35~55 s).
   Ctrl+C 를 두 번 누르면 경로 계산이 끊긴다.
5. 끝에 PASS/FAIL 과 다음 행동이 찍힌다. 맵은 `real/race/maps/track/` 에, 보고서는 `logs/run_*/mapping_real.md` 에 남는다.

판정 기준: 경로 계산이 **`PASS`**(이게 가장 중요하다), `max |kappa|` ≤ 1.5, 차체 여유 ≥ 0.20 m,
궤적 폐합 오차 < 0.20 m, 벽이 끊김 없이 이어짐, 트랙 밖 큰 미지 영역 없음.
폐합 오차는 **마지막에 차를 세운 자리**로 정해진다 — 출발 표시에 맞춰 세우면 작아진다(시뮬에서 0.4 m 앞에
세웠을 때 0.43 m 였고, 그 맵으로도 경로 PASS·주행 정상이었다, `real/REPORT_SIMPLE_OPS.md` 7절).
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

## 4. 설정 파일은 하나다 — `real/config/robot.yaml`

맨 위 두 블록만 고친다. 나머지는 손대지 않는다.

```yaml
body:
  length_m: 0.322      # 줄자로 잰 차체 길이(앞바퀴 최대 조향 포함 외곽)
  width_m: 0.22        # 폭
  ...
  lidar_x_m: 0.124     # base_link 원점에서 라이다 중심까지 전방 거리
light_stage: 2         # 계산량 단계. 2 = 기본, 3 = CPU 가 모자랄 때만
```

- `body` 의 숫자는 1회차에 줄자로 재서 고친다. 고치면 경로를 다시 만든다(3절).
- `light_stage` 는 **2 가 기본**이다. 1·2단계는 이미 이 파일에 들어 있고 랩타임 손실이 없다(`FINAL_REPORT.md` 8c).
  3 으로 올리면 주행 launch 가 3단계 사본을 만들어 쓴다 — **Q1 랩타임이 약 1.7 s 늘어난다.** CPU 부족이 확인됐을 때만.
- `real-v3.1` 의 `real/config/default_PRO.yaml` 과 값이 **완전히 같다**(`light_stage` 키만 추가, 확인 절차는
  `real/REPORT_SIMPLE_OPS.md` 2절). `default_PRO.yaml`·`default_LIMO1.yaml` 은 지우지 않았고 비교용으로만 남아 있다.

---

## 5. Wi-Fi 가 끊겼을 때 — 리모컨 백업 절차

ssh 가 끊기면 **비상정지 명령도 보낼 수 없다.** 노드는 로봇 안에서 계속 돈다.

1. **LIMO 리모컨으로 수동(원격 조종) 모드로 전환한다.** 리모컨은 ROS 를 거치지 않고 차 펌웨어가 직접 처리하므로
   Wi-Fi 와 무관하게 듣는다. 전환하면 드라이버가 `/cmd_vel` 을 무시하고 차가 선다.
2. 차를 세운 뒤 로봇 화면 터미널에서 Ctrl+C 로 주행 launch 를 끝낸다.
3. Wi-Fi 가 돌아오면 다시 ssh → 같은 컨테이너(`docker exec -it limo_race bash`) → 상태를 보고 필요하면 다시 띄운다.
4. 리모컨으로 Ackermann 모드로 되돌린 뒤에는 **처음 점검(2절)을 다시 한다**(모드가 바뀐 상태로 주행하지 않는다).

**실차에서 확인할 것(처음 점검 때 함께):**

| 확인 | 방법 | 통과 |
|---|---|---|
| 리모컨 수동 전환 시 자율주행 명령이 **즉시 무시**되는지 | 바퀴를 띄우고 `timeout 20 ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.2}}'` 로 바퀴를 돌리면서 리모컨을 수동으로 전환 | 바퀴가 멎는다. 멎기까지 시간을 적는다 |
| 킬 스위치 검사를 **리모컨으로** 할 수 있는지 | 위와 같은 상태에서 심사자 앞에서 전환 → 멎음 → Ackermann 복귀 | 멎고, 복귀 뒤 2절 재점검으로 정상 복구 |
| 소프트 비상정지 | 0.3 m/s 주행 중 `/race/estop {data: true}` | 즉시 `명령 0.00,0.00`, `비상정지 1`, 해제해도 출발 신호 전까지 안 움직임 |

`/limo_status` 가 있는 로봇이면 모드가 바뀌는 순간 주행 노드가 1 s 안에 `wrong_motion_mode` 로 0 을 유지한다.
토픽이 없는 로봇에서는 **리모컨 전환이 하드웨어 킬 스위치의 유일한 근거**이므로 위 항목을 반드시 측정해 적는다.

---

## 6. 단계마다 생길 수 있는 문제와 해결

| 단계 | 증상 | 해결 |
|---|---|---|
| clone | 인증 실패 | PAT 권한(Contents read/write)·만료 확인. 토큰은 셸 변수로만 쓰고 끝나면 `history -c` |
| docker run | 이름이 이미 있다 | `docker rm -f limo_race` 뒤 같은 명령. 또는 그냥 `docker exec -it limo_race bash` 로 들어간다 |
| 컨테이너 셸 | `limo_msgs` import 실패, `driver overlay: none` | 수업 드라이버 워크스페이스가 `/home/agilex/Documents` 아래 있는지 확인하고 `LIMO_DRIVER_WS=<디렉터리> source real/race/tools/overlay.sh` |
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
| 노트북 | 명령을 보냈는데 반응이 없다 | 같은 줄을 한 번 더. `ros2 topic list` 에 `/race/go` 가 보이는지, `ROS_DOMAIN_ID` 가 같은지 |
| 노트북 | ssh 가 끊겼다 | 5절. 노드는 계속 돈다 |

---

## 7. 경로 계산 — 기본 설정과 빠른 설정

매핑 launch 가 맵을 저장한 뒤 바로 전역 경로를 만든다. 설정은 `robot.yaml` 의 `race.path` 이고 **기본값을 그대로 쓴다**.

| 항목 | 기본 설정 | 빠른 설정(`fast_path:=true`) |
|---|---|---|
| 최적화 반복 | `race_iters 9000`, `kappa_rounds 800`, `smooth_iters_race 30` | `race.fast`: 점 400, `race_iters 400`, `kappa_rounds 80` |
| 계산 시간 | **x86 10.5 s** (Orin 환산 3~5배 = 약 35~55 s) | 수 초(측정은 Orin 에서 필요할 때) |
| 결과 | 길이 42.45 m, max \|kappa\| 1.40, 차체 여유 0.224 m, 추정 랩 42.5 s (`FINAL_REPORT.md` 3a) | 길이·여유가 나빠질 수 있다 — 쓰면 그 자리에서 `precompute_real.md` 의 길이·여유·곡률을 확인한다 |

- 매핑 뒤 경로 계산이 **Orin 에서 너무 오래 걸릴 때만** `fast_path:=true` 를 쓴다. 두 설정의 경로 품질·랩타임 비교는
  이번 세션에서 측정하지 않았다(실차 확인 항목, 10절).
- 경로만 다시 만들 때는 `path_only:=true`. 맵은 그대로 두고 경로만 바뀐다.

---

## 8. CPU 가 모자랄 때 (Orin Nano)

x86 에서 주행 노드는 코어 하나를 꽉 채우고, Orin 코어는 3~5배 느리다(`FINAL_REPORT.md` 4f). 순서대로 **하나씩만** 적용하고 매번 다시 잰다.

1. **카메라 없는 bringup**(0단계). 우리는 카메라를 쓰지 않는다. `bash real/diag/cam_check.sh 20` 으로 먼저 비용을 잰다.
2. **시험용 로그 수준**: `ros2 launch real/launch/race.launch.py exam_log:=true`.
   핵심 21열만 2 Hz 로 기록한다(기본은 전체 52열 30 Hz). **x86 시뮬에서는 CPU 차이가 측정되지 않았다**
   (주행 노드 평균 78.0 % 대 81.5 %, 주행마다 흔들리는 폭 안). 줄어드는 것은 로그 파일 크기와 메모리이고,
   코어가 포화된 Orin 에서의 효과는 **실차 확인 항목**이다(10절). 대신 주행 뒤 보고서의 지표 해상도가 낮아진다
3. **`light_stage: 3`**(`robot.yaml` 의 숫자 하나). Q1 랩타임 +1.7 s 를 내준다.
4. **속도 내리기**: `speed_cap:=0.7` → `0.5`. 기록이 직접 깎이므로 맨 마지막이다.

측정은 주행 중 다른 컨테이너 셸에서 `bash real/diag/jetson_load.sh ~/load.csv 90 2`,
판단은 보고서(`logs/run_*/race_node_real.md`)의 `plan_ms_max`, `plan_age_max`, `tick_dt_p99`, `scan_ms_max` 로 한다.

| 보이는 값 | 할 일 |
|---|---|
| `plan_age_max` < 0.8 s | 그대로 간다 |
| 0.8~1.2 s | 0단계(카메라)와 `exam_log:=true` |
| > 1.2 s 또는 `plan_stale` 반복 | `light_stage: 3`, 그래도 모자라면 `speed_cap` |

---

## 9. LIMO1(Jetson Nano)로 연습할 때

드라이버와 차체는 PRO 와 같고 라이다 차이는 코드가 `/scan` 에서 자동으로 맞춘다. **설정도 PRO 것(`robot.yaml`)을 그대로 쓴다.**
다른 점은 계산 여유뿐이므로:

1. bringup 은 **수업 컨테이너로 따로** 띄운다(우리 컨테이너는 장치를 매핑하지 않고 토픽만 공유한다).
2. `robot.yaml` 의 `light_stage` 를 **3** 으로 올려 시작한다.
3. 주행은 **낮은 속도 상한**으로 시작한다: `ros2 launch real/launch/race.launch.py speed_cap:=0.5`.
4. 명령은 PRO 와 **똑같다**. `--model` 같은 기종 인자는 어디에도 없다.
5. 랩타임은 PRO 와 비교하지 않는다(코어 속도가 다르다). 보는 것은 접촉·정지·이탈뿐이다.

---

## 10. 매 회차 반드시 포함

| 항목 | 명령 | 통과 |
|---|---|---|
| 바퀴 띄우고 처음 점검 | `ros2 launch real/launch/checkup.launch.py` | 요약 PASS |
| 리모컨 수동 전환 | 5절 | 바퀴 멎음, 시간 기록 |
| 소프트 비상정지 | `/race/estop {data: true}` → 해제 → 출발 | 즉시 0, 해제 후 출발 신호 전까지 정지 |
| 맵·경로 | `ros2 launch real/launch/mapping.launch.py` | 폐합 < 0.2 m, 경로 PASS |
| 자가 점검 | 주행 launch 의 SELF CHECK | 전부 ok (또는 WARN 만) |
| 위치 재설정 | `/race/repose {data: true}` | `PASS`, seed 오차 < 0.3 m |
| 계산량 | 8절 | `plan_age_max` < 1.0 s, `plan_stale` 없음 |
| 외부 타이머 | 스톱워치 + 영상 | 노드 랩타임과 함께 기록 |
| 로그 올리기 | 부록 D | `pushed robot-logs` |
| 토큰 정리 | 부록 D | 토큰 흔적 0 |

**실차에서만 확인할 항목**(시뮬에서 측정하지 않았다, `real/REPORT_SIMPLE_OPS.md` 10절):

| 항목 | 방법 | 보는 값 |
|---|---|---|
| 로그 수준별 CPU | 같은 조건으로 `exam_log:=true` 와 없이 각각 3랩, 주행 중 `jetson_load.sh` | `race_node_real.py` %CPU, `plan_age_max`. 차이가 없으면 기본 로그를 쓴다 |
| 경로 계산 시간과 빠른 설정 | 매핑 뒤 기본 설정 시간을 적고, 너무 길면 `fast_path:=true` 로 다시 | 계산 시간, `precompute_real.md` 의 길이·여유·max \|kappa\|, 그다음 Q1 랩타임 |
| 리모컨 수동 전환 응답 시간 | 5절 | 바퀴가 멎기까지 걸린 시간 |
| 카메라 없는 bringup(0단계) 이득 | `bash real/diag/cam_check.sh 20` | 카메라 노드 %CPU |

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
| `real/config/robot.yaml` | 설정(이 하나만 읽는다) |
| `real/race/localization/launch_amcl.py` | `map_server` + `amcl` + `lifecycle_manager`, 출발 위치 자동 시드 |
| `real/race/race_node_real.py` | 주행 노드(`--mode unified`) |
| `real/diag/diaglib.py` | 설정·모델·로그 디렉터리 |
| `real/race/racelib.py` | 전역 경로 로딩, 기하 |
| `real/race/obstacles.py` 의 `WallField`·`ScanAligner`·`Tracker`·`TrajectoryChecker` | 벽 거리장·스캔 정렬·추적·궤적 가드 |
| `real/race/frenet_planner.py` 의 `FrenetPlanner` | 회피 계획 |
| `real/race/tools/race_ops.py` (+ 필요할 때 `set_initialpose.py`) | 상태 출력, 위치 재설정 |

**기본 실행에서 불러오지 않는 것**(코드는 남아 있다): `obstacles.AvoidPlanner`(offset 플래너),
후진 복구(`allow_reverse: false`), 레거시 모드 `q1`·`q2`·`q3`·`race` 설정, `launch_carto_loc.py`,
`collision.py`, `sim_worlds/*`, `session.sh`, `racectl.py`, `simctl.sh`, `run_sim.sh`,
`real/diag/*`(처음 점검이 쓰는 `first_checkup.py`·`topic_probe.py`·`ackermann_test.py` 제외).
매 주행의 `logs/run_*/race_node_real.json` 에 `planner`(frenet)와 `allow_reverse`(false)가 기록되므로
그 자리에서 확인할 수 있다.

## 부록 C. 개별 진단 도구와 원격 실행 (필요할 때만)

```bash
python3 real/diag/topic_probe.py --config real/config/robot.yaml --window 10      # 토픽·TF·Hz
python3 real/diag/ackermann_test.py --config real/config/robot.yaml --stand --max-speed 0.2
python3 real/diag/quick_calib.py --config real/config/robot.yaml --max-speed 0.2  # 바닥 저속 보정
bash real/diag/jetson_load.sh ~/load.csv 90 2                                     # 프로세스별 CPU
bash real/diag/cam_check.sh 20                                                    # 카메라 비용
python3 real/diag/make_light_config.py --stage 3 real/config/robot.yaml ~/light3.yaml
python3 real/race/tools/replay_plan.py <plan_debug.npz>                           # 집에서 재생
```

원격에서 노드를 직접 띄워야 할 때(Wi-Fi 가 불안하거나 launch 터미널을 쓸 수 없을 때)는 기존 세션 스크립트가 그대로 있다:

```bash
bash real/race/tools/session.sh race --config real/config/robot.yaml --map-name track \
     --laps 0 --stall-timeout 0 --timeout 5400
bash real/race/tools/session.sh logs race
python3 real/race/tools/racectl.py go|estop|release|status
python3 real/race/tools/set_initialpose.py --config real/config/robot.yaml --map-name track
bash real/race/tools/session.sh stop race
```

`racectl.py go` 는 한 줄로 estop 해제까지 같이 한다. 시험 당일의 기본 절차는 launch + `ros2 topic pub` 이고,
이 경로는 대비책이다. 주행 노드를 직접 띄우면 `--manual-mode-confirmed`·`--planner offset` 같은 인자도 줄 수 있다.

## 부록 D. 로그 올리기와 토큰 정리 (회차 끝에)

```bash
read -rs GITHUB_PAT && export GITHUB_PAT
bash real/race/tools/push_robot_logs.sh --map track --logs 'logs/run_*' --logs real/config
unset GITHUB_PAT && history -c && history -w
```

`origin` 의 `robot-logs` 브랜치에 쌓인다. 코드 브랜치는 깨끗해야 한다. 끝나면 수업 규칙대로
`docker rm -f limo_race`, 코드 삭제, 집에서 PAT 폐기.

## 부록 E. 되돌리기

```bash
git fetch --tags origin
git checkout real-v3.1     # 실행 방식 단순화 전(세션 스크립트 방식)
git describe --tags
```

`real-v3.1` 의 주행 코드·설정값은 `real-v3.2` 와 같다. 되돌리면 명령만 `session.sh`/`racectl.py` 방식으로 바뀐다.
`real-v2.4` 까지 내려가면 복귀 수정(끼임 creep, 복귀 포기, 정지 중 재시드)이 없어진다.
