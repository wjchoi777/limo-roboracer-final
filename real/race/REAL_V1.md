# real-v1 — 선정본과 실차 첫날 작업

2026-11-10. 기말 전용 저장소 `wjchoi777/limo-roboracer-final`이다.
기존 저장소의 `real-v1=e8f65cc261d5023ddf293caac693901e604a4ef6` 트리를 복사했다.
원본 real-v1의 분기 기준은 `d4354fe4163be4ddab9b0c33d1804c05d6a43a20`이다.
새 저장소는 독립 이력이며 main과 real-v1 브랜치 및 real-v1 태그에 초기 기준을 보관한다.
선정 소스는 **preflight_heading_20261110_1601**이며, 전달 묶음의 `changes.patch`를
적용했다. 선정본의 주행 코드·설정·기존 문서는 수정하지 않았다.
이번에 추가한 것은 이 문서, 해시/검증 자료, 복사한 `driver_stop_kit`와 그 운영 README다.
기존 중간고사 저장소의 `main`, `real-v1` 브랜치 및 기존 태그는 변경하지 않는다.

**이 문서가 real-v1의 실차 운영 지침이다.** 선정본에 포함된 README, REPORT_0J/0K,
PREFLIGHT_STATUS 및 `real/diag/driver_patch/README.md`는 당시의 역사 기록이다.
특히 과거 문서의 드라이버 패치 적용 안내 대신 아래 **공용 드라이버 미적용** 방침을 따른다.

## 1. 소스와 해시 검증

- 패치 SHA256: `0c5c535fab6f6dec9f8bc696a7a4ed4d5598aac225183e367efa1aa984b21b01`.
- `release/real-v1/MANAGED_SHA256.json`: 선정본 관리 파일 **69개**. 전체 해시와 실행 권한 일치.
- `release/real-v1/RUNTIME_SHA256.json`: 전달본의 런타임 목록 **67개**. 전체 해시 일치.
- 두 목록의 공통 파일은 66개다. 관리 목록에는 시뮬 생성 인덱스 JSON 3개가 더 있고,
  런타임 목록에는 원래 Git에서 무시된 `sim_worlds/midterm_q2.world` 1개가 더 있다.
  이 월드는 고정본에서 변경 없이 복사해 추가했다. 67개 목록으로 69개를 검증했다고
  주장하지 않고, 각 목록 전체를 별도로 검증했다.
- 자세한 목록과 결과: `release/real-v1/VERIFICATION.json`.
- `driver_stop_kit`의 패치/검사 코드는 전달본과 동일하다. README만 이번 운영 방침으로
  작성했으며 체크섬은 `release/real-v1/DRIVER_STOP_KIT_SHA256.json`에 있다.

69개 원본과 67개 런타임 파일은 문서 추가 후에도 변경하지 않는다. 아래 확인 명령은
최초 clone 직후 실행한다. 향후 실차에서 설정을 바꾸면 원본 대신 별도 설정 사본을 쓰고
그 사본 및 변경 이유를 로그에 보관한다.

## 2. Codex 리뷰 1–16, K5 및 sim-v4 수정 대조

비교 기준은 `REPORT_0I.md`의 원리뷰 항목과 `sim-v4-candidate=8a94256`이다.
`포함`은 기능을 유지, `변경됨`은 같은 목적을 유지하면서 후속 구현으로 보완/변경,
`미포함`은 요구한 부분을 적용하지 않았음을 뜻한다. 포함 여부는 코드 대조 결과이며
실차 검증 완료라는 뜻이 아니다. 아래 파일·줄은 real-v1의 선정 코드 기준이다.

| 항목 | 원리뷰 요구 → real-v1 | sim-v4 수정 → real-v1 | 코드 근거와 차이 |
|---|---|---|---|
| 1. 정지 사유·최소속도·계획 cap | 변경됨 | 변경됨 | `race_node_real.py:282,288`의 `resolve_speed/decide_speed`. 정지 사유가 있으면 0, 비유한 입력 거부, 최종 상한 재적용. 도달 가능한 별도 복귀 경로는 전역 경로 cap 대신 복귀 상한을 사용한다. |
| 2. SIGINT/SIGTERM·종료 시 0 | 변경됨 | 변경됨 | `race_node_real.py:1207,1227,2447`. 단일 출력 게이트 유지. signal handler는 플래그만 바꾸고 정상 종료 경로에서 timer/executor/0 출력을 정리해 출력 락 재진입을 피한다. |
| 3. estop·해제 후 재출발 | 변경됨 | 변경됨 | `race_node_real.py:800`. 키보드/토픽이 같은 `set_estop` 사용. 출력 락 안에서 0과 started 해제를 처리하고 해제 후 새 go 필요. |
| 4. 계획/scan 신선도·무계획 정지 | 변경됨 | 변경됨 | `race_node_real.py:276,288,881,906`. 계획 입력 scan 시각 기준 age 유지. scan 수신 시각 대신 취득 시각·순서와 데이터 유효성을 검사하고 지연 TF를 제한적으로 재시도한다. |
| 5. 계획 스냅샷 원자 교체 | 변경됨 | 변경됨 | `race_node_real.py:105,1151,1564`. cap/offset/dynamic과 장애물 기하를 복사해 읽기 전용으로 보존. 제어/복귀/후진은 한 tick에 같은 스냅샷을 사용한다. |
| 6. 복귀 목표까지 실제 곡선 충돌 검사 | 변경됨 | 변경됨 | `race_node_real.py:192,236,252`. 실제 PP 목표·현재 곡률·조향 slew와 동적 도착 시각을 반영. 목표 도달 및 이후 진행, 최종 복귀 속도/가감속도 검사. 예외·미도달·시간초과는 거부. |
| 7. rollout 경로 인덱스 | 포함 | 변경됨 | `obstacles.py:1096,1147`. `start_idx`를 이용한 추적 위치 유지. 후속 scalar rollout에도 같은 인덱스 정책을 반영했다. |
| 8. scan 좌표·장착 TF | 변경됨 | 변경됨 | `race_node_real.py:847,881,906`. scan stamp의 map→base 변환과 라이다 장착 변환 사용. TF 미도착 scan의 제한적 재시도 및 실차 장착 TF 확인 추가. |
| 9. NaN/inf 출력 차단 | 포함 | 포함 | `race_node_real.py:336,1207`. 최종 v/omega가 비유한 값이면 0과 오류 상태. 외부 공용 드라이버 내부 변환 수정과는 별개다. |
| 10. 후진 허용·발동·주기별 재검사 | 변경됨 | 변경됨 | `race_node_real.py:160,1915`와 `default_PRO.yaml` modes/stuck. 기본 전 모드 off, race에서 옵션 거부, 전진 소진/탈출 불가/정지시간 조건, 후방 곡선+정지 꼬리, 취득 시각 age를 매 tick 재검사. 중단 tick에는 전진 발행하지 않는다. |
| 11. 맵 셀 중심·원점·threshold | 변경됨 | 포함 | `racelib.py:63,185`. 셀 중심과 회전 원점 거부 유지. trinary의 YAML threshold 적용은 아래 11-c처럼 의도적으로 미포함이며 sim-v4도 같은 선택이다. |
| 11-c. trinary를 YAML threshold로 교체 | 미포함 | 포함 | sim-v4의 **미적용/되돌림 결정**을 그대로 유지. 값205 unknown이 free로 바뀌어 유령 장애물·잘못된 주행 영역이 생긴 측정 때문이다. trinary는 free≥250/occupied≤10 유지, scale/raw만 YAML threshold 사용. |
| 12. 맵 이미지·YAML 해시 대조 | 변경됨 | 변경됨 | `race_node_real.py:2326`의 `load_bundle`. 불일치뿐 아니라 해시/geometry version 누락·차체 계획 크기 부족도 시작 거부. 구 경로는 재생성. |
| 13. 모델/hostname/설정 선택·필수 키 | 변경됨 | 변경됨 | `diaglib.py:21,81,148`. CLI→환경→device-tree 순서 유지. 실차에서 SIM 선택 거부, 유한한 설정/형상·watchdog 검사 보완. 비주행 precompute는 모델 거부로 막지 않는다. |
| 14. 진단 실패·누락·예외 판정 | 변경됨 | 변경됨 | `quick_calib.py:16`, `ackermann_test.py` publish/종료. FAIL/INCOMPLETE 유지, odom 단절/비유한 데이터·signal 종료 시 0, optional filtered odom 구분. |
| 15. Docker 기존 컨테이너 재사용 검사 | 변경됨 | 변경됨 | `docker/run_robot.sh:79`. image/model/domain/mount뿐 아니라 실제 image ID, RMW/localhost 설정 확인. 불일치 시 재사용 거부. |
| 16. 후진 부호/설명 | 포함 | 포함 | `race_node_real.py:147`의 `reverse_steer`. 곡률·차체 yaw 부호 설명을 유지하며 명령 부호를 임의 반전하지 않았다. 실차 첫날 후진은 사용하지 않는다. |
| K5. 경로 verdict 시작 게이트 | 변경됨 | 변경됨 | `race_node_real.py:2345`. PASS만 시작, verdict 누락도 거부. geometry version·맵 해시·차체 메타데이터 검사까지 보완. |

원항목 전체가 빠진 것은 없으며 11-c는 위 이유로 적용하지 않았다.
원리뷰에서 범위 밖이었던 K2/K4는 이번에 새로 구현하지 않았다.
실차 명령에서는 `--force`, `--force-mode`, `--allow-reverse`, `--sim`으로 점검을 우회하지 않는다.

다음 **16:01 이후 실험**은 미포함이다. 원시 scan 제동 guard, 계획 세대 무효화,
모든 최종 출력 속도의 정적/동적 전수 재검사, sim 곡률1.8 제한 및 다중 저속 profile 복귀.
선정 시점의 소스를 바꾸지 않기 위해 뒤의 변경을 가져오지 않았으며, 이들의 부재를
모든 안전 검사가 끝났다는 뜻으로 해석하지 않는다. 기록이 나빠진 후속 실험을 섞지 않았다.

## 3. 확인한 성적과 한계

| Gazebo 시험 | 독립 랩 | 총 시간 s | 최대 실제 정지 s | 물리 장애물 접촉 | 판정 |
|---|---:|---:|---:|---|---|
| Q1 | 3 | 130.98 | .279 | 없음 | 통과 |
| 정적006 | 3 | 172.27 | .300 | 없음 | 통과 |
| 정적007 | 3 | 192.45 | 2.801 | 없음 | 통과 |
| follow | 3 | 307.97 | 1.460 | 없음 | 통과 |
| 정적008 | 0 | 56.55 | 7.823 | 없음 | 실패 |
| 정적012 | 0 | 31.62 | 7.803 | 없음 | 실패 |
| cross | 0 | 41.81 | 7.763 | 있음 | 실패 |
| shuttle | 0 | 40.80 | 5.762 | 있음 | 실패 |

이 소스의 정적20종 전체는 미실행이다. 다른 소스의9/20·10/20을 가져오지 않았다.
네 성공 실행은 독립 랩/접촉 관측 조건을 충족하지만 반복 신뢰도나 실차 성적은 아니다.
기존 다섯 순수 검사 묶음은 real-v1 패치 적용 후 재실행해 모두 통과했다.
선정본의 과거 ROS 고장 주입25/25는 `release/real-v1/ROS_FAULTS_25.json`에 보존했다.
이번 릴리스 정리에서 추가 Gazebo·실차 시험은 하지 않았다.
코드 대조표의 포함 판정이 cross/shuttle 문제 해결이나 장애물 경주 합격을 뜻하지 않는다.

## 4. 첫날 2시간: 1–4단계 필수, 5단계 선택

| 단계 | 시간 예산 | 필수 여부 | 확인할 것과 남길 자료 |
|---|---|---|---|
| 1. 설치본 식별·정지 확인 | 0–25분 | **필수** | clone/버전/해시, 기존 bringup 확인. 바퀴 띄우고 (0,0) 명령 시 실제 정지 여부. 공용 드라이버 수정하지 않음. |
| 2. 센서·TF·모드 | 25–45분 | **필수** | scan/odom/status, Ackermann, 배터리, scan frame와 장착 TF, odom TF 중복, ROS domain/RMW 및 실시간 시계 확인. |
| 3. 최소 실측 | 45–75분 | **필수** | 차체/조향 바퀴 외곽·라이다 장착, .2m/s에서 속도·좌우 곡률·제동거리. 숫자와 원본 로그 보관. |
| 4. 실차 맵 | 75–115분 | **필수** | 수동 저속 한 바퀴, 시작 위치/방향 표시, map/pbstream/시작 자세 보존. 여유가 있으면 경로 PASS 및 AMCL 정합까지. |
| 5. 저속 자율 확인 | 남은 시간 또는 다음 날 | **선택** | 1–4단계가 모두 정상이고 경로/AMCL까지 준비됐을 때만 .2m/s·20초부터. 당일 증속·동적 장애물 시험 없음. |

설치·통신·정지 문제가 생기면 그 단계를 해결하고 5단계는 생략한다. 2시간을 맞추기
위해 점검을 우회하지 않는다. 실측 형상이 기본 설정과 다르면 기록하고, 설정 사본/TF를
정리한 뒤 경로를 다시 만든다. 기본 차체 .322×.220m는 최대 조향 외곽 실측값이 아니다.

### 공용 드라이버 방침

**수업용 공용 드라이버이므로 적용하지 않음. 실차에서 바퀴 띄우고 (0,0) 명령 시 정지 여부만 확인**

`driver_stop_kit`의 patch/build/install을 실차에 실행하지 않는다. 담당자의 기존 조작으로
바퀴가 회전 중인 상태에서 0 명령 후 멎는지 확인하고, 처음부터 멎어 있었다면 감속 정지
확인으로 기록하지 않는다. 멎지 않으면 바닥 주행을 진행하지 않고 담당자에게 확인한다.
이 확인만으로 명령 단절·통신 장애의 자동 정지를 검증했다고 하지 않는다.

### 랩 수와 기록

**노드의 랩 수·랩타임과 별도로, 외부 관찰자의 랩 수 계수와 스톱워치/영상 타이머를
항상 병행한다.** 출발선·방향을 표시하고 세 값(외부 랩 수, 외부 시간, 노드 기록)을
함께 남긴다. 서로 다르면 자동 카운터만으로 완주/기록을 인정하지 않는다.
장애물 접촉은 랩 무효, 실제5초 이상 정지는 Fully Autonomous 실패로 기록한다.

## 5. 로봇에서 실행할 명령 — 한 줄씩

아래는 **사람이 실차 인수 후 실행할 안내**다. 릴리스 준비 과정에서는 실행하지 않았다.
PRO/Humble, 기존 드라이버가 `~/Documents/limo_basic_ws`에 설치된 예시다.
지급된 overlay 경로가 다르면 source 경로만 실제 위치로 바꾼다. 드라이버를 새로
clone/build/install하지 않는다. private GitHub 인증은 로봇에서 사전에 준비한다.

### A. 로봇 호스트: clone·버전·해시

새 디렉터리에 받는다. 브랜치와 태그가 모두 real-v1이므로 clone에서 브랜치를 지정하고,
checkout 후 symbolic-ref로 브랜치 상태, 두 ref의 commit 일치를 확인한다.

```bash
mkdir -p "$HOME/Documents"
cd "$HOME/Documents"
git clone --branch real-v1 --single-branch https://github.com/wjchoi777/limo-roboracer-final.git limo-roboracer-final
cd "$HOME/Documents/limo-roboracer-final"
git checkout real-v1
git symbolic-ref --short HEAD
git rev-parse HEAD
git rev-parse 'refs/tags/real-v1^{commit}'
git status --short
python3 -c 'import hashlib,json,pathlib; m=json.load(open("real/race/release/real-v1/MANAGED_SHA256.json")); assert len(m)==69; bad=[p for p,h in m.items() if not pathlib.Path(p).is_file() or hashlib.sha256(pathlib.Path(p).read_bytes()).hexdigest()!=h]; assert not bad,bad; print("managed69: PASS")'
python3 -c 'import hashlib,json,pathlib; m=json.load(open("real/race/release/real-v1/RUNTIME_SHA256.json")); assert len(m)==67; bad=[p for p,h in m.items() if not pathlib.Path(p).is_file() or hashlib.sha256(pathlib.Path(p).read_bytes()).hexdigest()!=h]; assert not bad,bad; print("runtime67: PASS")'
```

### B. 로봇 호스트: 기존 bringup·컨테이너

기존 bringup의 ROS_DOMAIN_ID/RMW를 그대로 사용한다. 아래 domain출력이 비었다면
ROS 기본값0이라는 뜻이며, 수업에서 다른 값을 쓰면 그 실제 값으로 맞춘다.
이미 bringup이 실행 중이면 두 번째 드라이버를 띄우지 않는다. 미실행이면 담당자가
지급한 기존 bringup을 먼저 실행한다. PRO의 구동 장치는 호스트 bringup이 소유하고
race 컨테이너에는 별도 직렬 장치를 매핑하지 않는다.

```bash
source /opt/ros/humble/setup.bash
source "$HOME/Documents/limo_basic_ws/install/setup.bash"
printenv ROS_DOMAIN_ID
printenv RMW_IMPLEMENTATION
ros2 topic list
ros2 topic info /limo_status --verbose
docker pull wj7777/limo_race:latest
docker image inspect --format '{{.Os}}/{{.Architecture}} {{.Id}}' wj7777/limo_race:latest
WORKDIR_HOST="$HOME/Documents" ./docker/run_robot.sh --model PRO
```

Jetson용 이미지 architecture는 arm64인지 확인한다. 다른 architecture이거나 이미지/
컨테이너 환경이 맞지 않으면 확인 후 진행한다. 불일치한 기존 컨테이너를 이 절차에서
자동 삭제하지 않는다. 스크립트가 재사용을 거부하면 먼저 그 이유를 확인한다.
첫 컨테이너 shell의 시작 위치는 host Documents와 같은 mount 경로다.

### C. 컨테이너 shell: 필수1단계의 정지 확인

바퀴를 띄우고 물리 비상정지와 수업 담당자의 기존 bringup이 준비된 후에만 실행한다.
다른 teleop/진단/race가 동시에 구동 명령을 보내지 않도록 한다.

```bash
cd limo-roboracer-final
source /opt/ros/humble/setup.bash
source ../limo_basic_ws/install/setup.bash
ros2 topic info /cmd_vel --verbose
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.0}, angular: {z: 0.0}}'
```

정지 결과를 사람이 관찰해 기록한다. 드라이버 소스/설치는 바꾸지 않는다.

### D. 같은 컨테이너: 필수2단계 센서

```bash
python3 real/diag/topic_probe.py --model PRO --config real/config/first_drive_PRO.yaml
ros2 topic info /scan --verbose
ros2 topic info /odom --verbose
ros2 topic info /limo_status --verbose
```

probe.json/probe.md에서 실제 scan frame, 센서 갱신률, `odom→base_link` 발행자 중복과
`base_link→scan frame`의 장착 TF를 확인한다. 실차는 use_sim_time=false이며 /clock을
필요로 하지 않는다. `/odom/filtered`가 없으면 /odom을 사용하는 정상 절차를 따른다.
status 메시지 import가 안 되면 기존 메시지 overlay를 source하고, 요구 입력 누락을
`--force`로 우회하지 않는다. 실차에는 `ackermann_twist_adapter`를 실행하지 않는다.

### E. 같은 컨테이너: 필수3단계 실측

정지 확인이 끝난 뒤 빈 바닥에서 .2m/s 진단을 한다. 차체 외곽/라이다 장착 위치는
줄자로 별도 기록한다. 아래 quick_calib는 움직이므로 주변 공간과 물리 정지 담당자를
확보한다. 결과를 자동으로 설정에 써 넣지 않는다.

```bash
python3 real/diag/quick_calib.py --model PRO --config real/config/first_drive_PRO.yaml --max-speed 0.2
```

### F. 같은 컨테이너: 필수4단계 맵

race/진단을 종료하고 담당자의 teleop 하나로 천천히 한 바퀴 돈다. 시작 자세를 바닥에
표시한다. mapping shell에서 Ctrl+C로 저장하며, `--no-precompute`로 우선 맵을 확보한다.
아래 명령을 동시에 복사 실행하지 않고 첫 mapping이 저장·종료된 뒤 다음 줄로 진행한다.

```bash
python3 real/race/mapping_real.py --model PRO --config real/config/first_drive_PRO.yaml --map-name track_real --no-precompute --timeout 1800
python3 real/race/precompute_real.py --model PRO --config real/config/first_drive_PRO.yaml --map-name track_real
python3 real/race/localization/launch_amcl.py --model PRO --config real/config/first_drive_PRO.yaml --map-name track_real --hold --timeout 1800
```

시간이 부족하면 맵 저장까지로 첫날을 마치고 precompute/AMCL은 다음 날 진행한다.
경로는 PASS인지 확인한다. AMCL은 이 shell에 유지하며 scan과 실제 벽의 정합을 확인한다.
자동 초기 위치는 저장된 시작 자세이므로 차를 그 위치·방향에 놓거나 실제 자세로
초기화한다. 시뮬 map/path/절대 경로 메타데이터를 실차에서 재사용하지 않는다.

### G. 호스트의 새 터미널 → 컨테이너: 선택5단계

앞 단계 정상, 경로 PASS, AMCL 정합, 빈 트랙, 물리 정지 담당자까지 준비됐을 때만 한다.
아래 docker exec의 경로는 같은 호스트 Documents가 mount된 위치를 사용한다.

```bash
docker exec -it -w "$HOME/Documents/limo-roboracer-final" limo_race bash
source /opt/ros/humble/setup.bash
source ../limo_basic_ws/install/setup.bash
python3 real/race/race_node_real.py --model PRO --config real/config/first_drive_PRO.yaml --map-name track_real --mode q1 --duration 20 --timeout 90
```

실행 창의 selfcheck를 읽고 준비가 됐을 때 `go`를 입력한다. `.2m/s` 제한·후진 off를
유지한다. `e`는 소프트 estop 토글, 해제 후 다시 `go`가 필요하며 `q`는 종료다.
외부 타이머/관찰자의 랩 수를 병행한다. 첫20초가 정상이고 추가 시간이 있을 때만
한 바퀴 확인을 다음 실행으로 진행한다. 첫날에 기본1.0/.8m/s 설정으로 바로 올리지 않는다.
오류·정체 시 stop_reasons와 로그를 남기며 안전 조건을 꺼서 출발시키지 않는다.

```bash
python3 real/race/race_node_real.py --model PRO --config real/config/first_drive_PRO.yaml --map-name track_real --mode q1 --laps 1 --duration 360 --timeout 480
```

실차 기록은 `logs/PRO_<host>_<stamp>/`의 CSV/JSON, 사용 설정 사본, 실제 Git commit,
외부 랩 수·스톱워치/영상 기록을 함께 보관한다. 소스/로그 push나 드라이버 교체는
이 실차 명령 절차에 포함하지 않는다.
