# LIMO 실차 런북

## 연습 중 멈췄을 때 재출발 (5줄)

1. 주행 창에 `stop` -> 바퀴가 서는 것을 본다.
2. 차를 손으로 통로 가운데, 진행 방향으로 놓는다.
3. `rviz2 -d real/launch/real.rviz` 에서 **2D Pose Estimate** 로 그 자리·그 방향을 찍는다.
4. `/scan` 점이 맵 벽에 겹치고 주행 창의 지도 일치 값이 **0.14 m 이하**인지 본다 (아니면 3 반복).
   0.14~0.35 m 에 머물면 공분산이 수렴한 뒤 **10 s** 를 기다려 `등급을 낮춰 출발한다` 한 줄과 함께
   출발을 허용한다(자세는 다시 심지 않는다). 0.35 m 초과는 거부다 — 맵이 그 방보다 많이 어긋난
   것이므로 다시 매핑하거나, 꼭 달려야 하면 `LIMO_START_MATCH_MAX=0.6 rr exam` 으로 거부 한계만
   올린다(그 값은 화면과 보고서에 남는다).
5. `clear` -> `go`. `halted` 가 찍혔으면 Ctrl+C 로 주행만 끝내고 5절 명령을 다시 실행한다.

자세한 설명은 5-1 절. 시험에서 개입이 필요하면 심판 지시에 따른다.

공식 맵 지원과 `docker/Dockerfile.pro`가 반영된 체크아웃을 사용한다.
PRO에서는 로봇 호스트에서 bringup을, 로봇의 Docker에서 매핑·주행을 실행한다.
코드는 `~/Documents`에 두고, 의존성 설치는 컨테이너 안에서만 한다.

## 0. 시험 당일 순서 (네 단어)

규정(2026-12-16 조교 공지): **1:1 레이스** — 8×8 m, 최소 폭 1 m, 시계 방향, 양쪽 노란 출발선.
**10랩 선완주 또는 3회 추월**로 승부가 난다. 장애물 2개, 맵은 제공된다. **출발 위치는 상대가 정한다.**
출발은 키보드 `go` + Enter, 비상정지는 조이스틱(리모컨), 충돌 예상 시 비상정지 후 사람이 헤딩만
바꾼다. **와이파이를 쓰면 탈락**이고, 화면은 로봇 본체만 쓴다 — 노트북 SSH 는 없고 **로봇 화면과
무선 키보드로만** 조작한다. **후방 추돌·충돌은 페널티**, **사람이 경로를 선택하면 페널티**다.
우리 경로는 제공된 맵에서 코드가 스스로 그린다(사람은 출발 자리와 방향만 찍는다, 4-1 절).
상대 차량 대응과 추월은 0-5 절, 상대가 정한 출발 위치는 0-6 절에 있다.

기종(PRO · LIMO1)은 명령이 보드에서 스스로 판별한다. 네 단어가 전부다 — `i` → `rr` → `go` → `bye`.

### 0-0. 시험장에서 (와이파이 없이, 세 단계)

설치(`i`)는 미리 와이파이가 될 때 한 번 해 둔다. 시험장에서는 네트워크를 쓰지 않는다.

1. 조교 USB 를 꽂고 `xr` — USB(`/media/$USER`)·`~/Downloads` 에서 YAML+PGM 짝을 찾아
   `maps/exam` 에 설치하고 바로 `rr` 로 넘어간다. 맵이 바뀌었으면 이전 경로는 `maps/exam/old/` 로 치운다.
   후보가 여러 개면 멈추므로 `xr <맵폴더 또는 맵.yaml>` 로 준다.
2. RViz 가 뜨면 **2D Pose Estimate** 로 우리 출발선에서 진행 방향(시계 방향)으로 드래그 → `PASS`.
3. `출발 준비 완료` 뒤 신호에 맞춰 같은 창에 `go`.

트랙 밖에서 경로만 먼저 만들 때(차는 전원·라이다만 켜져 있으면 된다): `xm` → **`xp`** → RViz 에서 출발선 클릭·드래그 →
`PASS` 저장 후 끝난다. 그 뒤 차를 트랙에 올리고 `rr` → 다른 터미널 `rv` 의 2D Pose Estimate 로 차 자리를 찍고
(찍은 뒤 RViz 는 닫아도 된다) → `출발 준비 완료` → `go`. 경로는 파일로 남아 `rr` 을 다시 해도 유지되고, 찍은 자세는
그 `rr` 이 끝날 때까지 유지된다(`rr` 을 다시 띄우면 다시 찍는다).
맵 설치만 따로 할 때는 `xm`, 같은 맵으로 다시 달릴 때는 `rr` (경로를 다시 계산하지 않는다).
반대편 출발선에서 출발해도 경로는 그대로 쓴다. 차를 진행 방향으로 놓고 `rr` → 지도 일치가 안 맞으면
`pose` 또는 `rv` 의 2D Pose Estimate (0-6 절). 출발 전 `REFUSING TO START … 지도 일치` 가 나와도 같다.

### 0-1. 첫 줄 — 설치와 맵 (와이파이 켠 상태, 한 번)

맵이 든 USB 를 꽂고(또는 `~/Downloads` 에 받아 두고) 로봇 화면 터미널에 이 한 줄만 친다.

```bash
git clone --depth 1 https://github.com/wjchoi777/limo-roboracer-final ~/Documents/limo-roboracer-final && ~/Documents/limo-roboracer-final/i
```

`i` 가 `~/.bashrc` 에 `source ~/Documents/limo-roboracer-final/sc.sh` 한 줄을 (마커 주석과 함께,
중복 없이) 넣고 바로 `sp` 를 돌린다. `sp` 는 `git pull --ff-only` → 기종 이미지 `docker pull`
(실패하면 그 기종 Dockerfile 로 빌드) → **맵 설치** 순서다. 맵은 `/media/$USER` 와 `~/Downloads`
아래에서 **YAML + PGM 짝**을 찾아 하나면 `real/race/maps/exam/map.yaml` + `map.pgm` 으로 설치하고,
0개거나 여러 개면 후보를 찍고 멈춘다(추측하지 않는다). 그때는 경로를 직접 준다.

```bash
sp ~/Downloads/exam-map
```

| 기종 | 이미지 | 없을 때 빌드 |
| --- | --- | --- |
| PRO | `wj7777/limo_race:pro-humble` | `docker/Dockerfile.pro` |
| LIMO1 | `wj7777/limo_race:limo1-humble` | `docker/Dockerfile.limo1` |

마지막 줄이 `sp 완료` 면 된 것이다. **새 터미널은 바로 단어가 먹는다**; 이미 열려 있던 터미널에서는
한 번만 `source ~/.bashrc` 를 친다.

### 0-2. rr — 로봇 화면 터미널 하나

```bash
rr
```

인자 없는 `rr` 은 제공 맵(`exam`)이다. 직접 매핑한 맵으로 달릴 때만 `rr track` 처럼 이름을 준다.
`rr` 과 `sp` 는 docker 명령 전에 **`sudo` 비밀번호를 화면에서 먼저 받는다**(`== rr [sudo] ...`).
이미 인증돼 있으면 묻지 않고, 틀리면 `rr 실패: [sudo]` 한 줄로 끝난다 — 예전처럼 `timeout` 안의
보이지 않는 프롬프트에서 멈추지 않는다.

`rr` 은 한 창에서 끝까지 간다: 남은 컨테이너·bringup·드라이버·`/dev/shm` 찌꺼기 정리 → bringup →
`/scan`·`/odom` 대기 → 통신 점검 → (경로가 없으면) RViz·경로 계산 → 주행. 단계마다
`== rr [단계]` 한 줄이 찍히고, 막히면 `rr 실패: [단계] 이유` 한 줄만 찍고 멈춘다.

**`rr` 은 와이파이 상태를 보지 않는다.** 호스트 bringup·주행 컨테이너·RViz 모두 처음부터
`ROS_LOCALHOST_ONLY=1` + FastDDS 로 고정이라(셸에 남은 값은 무시한다) 경로가 로컬이고, 와이파이가
켜져 있어도 그대로 출발한다. 규정대로 끄고 달릴 때는 `rr` 전에 `wf` 를 치거나 화면 오른쪽 위
네트워크 메뉴에서 끈다. `rr` 둘째 줄에 그 실행의 전송 값이 찍히므로 그 줄로 확인한다.

| 단계 | PRO | LIMO1 |
| --- | --- | --- |
| 기종 판별 | device-tree `Orin` | device-tree `Nano` |
| 와이파이 | 보지 않는다 (켜져 있어도 출발) | 같다 |
| 전송 | `ROS_LOCALHOST_ONLY=1` + FastDDS 고정 | 같다 |
| 정리 | 컨테이너 · 드라이버 프로세스 · `/dev/shm/fastrtps_*` | 같다 |
| bringup | **호스트 백그라운드** (`wego_ws`) | **주행과 같은 컨테이너 안** (`limo_basic_ws`, 카메라 없음) |
| 컨테이너 간 통신 | 호스트 ↔ 컨테이너 (host network + host IPC) | 없음 — 한 컨테이너에서 전부 돈다 |
| 중계 | `/cmd_vel` → `/limo/ack_cmd` (`ack_bridge`) | 없음, 드라이버가 Twist 를 직접 받는다 |
| URDF | 수업 `limo_ackerman.xacro` | 저장소의 카메라 없는 `real/launch/urdf/limo_nocam.xacro` |
| 통신 점검 | `/scan` · `/tf` · `/odometry/filtered` + `map_server/get_state` | 같다 |
| RViz | 호스트 `rviz2` | 컨테이너 `rviz2` (`DISPLAY` 공유) |
| 주행 | 컨테이너 전경, 이 창에 `go` | 같은 컨테이너 전경, 이 창에 `go` |

경로가 없으면 `rr` 이 먼저 RViz 를 띄우고 `precompute_real.py --map-name exam --rviz-start` 를
돌린다. RViz 에서 **2D Pose Estimate** 로 실제 출발 표시를 찍고 주행 방향으로 드래그하면 경로가
계산되고, `PASS` 뒤 주행으로 넘어간다(거부되면 4-1 절). 이미 경로가 있으면 이 단계는 건너뛴다.

통신이 아예 안 되면 3-A 절의 폴백 전송으로 바꾼다 — `LIMO_RR_TRANSPORT=cyclone_lo rr`.

### 0-3. go — 출발과 주행 중 규칙

**출발 준비 완료** 와 심판의 출발 신호를 확인한 뒤 같은 창에 `go` 를 치고 Enter 한다.
그 전에는 어떤 키로도 출발하지 않는다.

- **리모컨을 켜면** 차는 즉시 멈추고 `리모컨 비상정지` 가 찍힌다. 리모컨을 끄면 같은 bringup 에서
  `control_mode` 가 1 로 돌아오고, 그 뒤 `clear` → `go` 로 재출발한다(bringup 재시작 불필요).
  두 기종의 `control_mode` 의미는 같다(드라이버가 보내는 상태 바이트 그대로, 1 = 명령 수신).
- **헤딩만 바꾼 뒤 재출발**: 차를 통로 가운데 진행 방향으로 놓고 `clear` → `go`. `go` 가 정지 자세를
  지도와 한 번 맞추고(지도 일치 0.14 m 이하, 보정량 상한 그대로) 통과하면 바로 출발한다. 실패하면
  `출발 거부` 한 줄이 찍히므로 차를 다시 놓고 `go` 를 다시 친다. RViz는 필요 없다.
- 정지는 `stop`, 해제는 `clear`, 위치 재설정은 `pose`, 종료는 Ctrl+C 한 번이고 그때 `rr` 이
  컨테이너와 bringup·RViz 를 스스로 정리한다.
- **`pose`** 는 정지·출발 대기 상태에서만 받는다(주행 중에는 한 줄 거부). 먼저 지금 자세를 지도와
  다시 맞추고(보정량 상한 그대로), 그래도 안 맞으면 **경로 전체를 레이저로 훑어** 차가 있는 곳을
  찾아 거기로 위치추정을 심는다. 통과하면 한 줄에 일치값이 찍히고 `go` 로 출발한다. 두 곳이
  비슷하게 맞아 고를 수 없으면 거부 이유가 찍히므로 **차를 코너로 옮겨 `pose` 를 다시** 치거나
  `rv` 로 RViz 를 띄워 2D Pose Estimate 로 찍는다(0-6 절).

### 0-4. bye — 끝내고 정리

로그를 노트북으로 가져갈 때만 `wn` 으로 와이파이를 켜고 6절대로 복사한 뒤, 정리는 한 단어다.

```bash
bye
```

`bye` 는 `limo_race` 컨테이너를 지우고, `~/.bashrc` 에 넣었던 그 한 줄을 지우고, 저장소 폴더를
삭제한다(로그도 함께 사라지므로 복사를 먼저 한다). **이미지는 지우지 않는다** — 같은 차량에서
다시 할 때 그대로 쓴다.

### 0-5. 상대 차량(1:1 레이스) 대응 — 지금 되는 것과 안 되는 것

**된다 — 후방 추돌 방지.** 앞차를 3.0 m 안에서 잡고, 그 차를 시간 맞춰 예측해 **안전한 가장 빠른
속도**로 내려간다(여유 하한 0.18 m). 명령을 내기 직전에 실제 명령 궤적으로 한 번 더 검사해서
위험하면 그 주기 명령을 0 으로 만든다. 시뮬에서 0.5 m/s · 0.7 m/s 앞차를 각각 3회 따라갔을 때
**전부 3랩 완주, 접촉 0, 상대와 최소 거리 0.41~0.48 m, 최대 정지 1.2 s 이하**다. 즉 앞차 뒤에
약 1 m 를 두고 상대 속도에 맞춰 따라간다.

**안 된다 — 추월.** 같은 방향으로 가는 차는 비켜 지나가지 않는다(규정상 추월 2회로 이기는 길은
현재 코드로 열려 있지 않다). 추월 동작 자체는 설정 스위치로 들어가 있지만(아래) 시뮬에서
**추월 완료는 아직 0회**다. 그래서 **기본값은 꺼져 있다.**

- 상대가 우리보다 느리면 우리는 그 뒤를 따라가고, 승부는 **5랩 선완주**에 걸린다. 상대가 우리보다
  빠르면 앞서 보내고 우리 랩을 지킨다.
- **상대가 트랙에 멈춰 있으면 정적 장애물로 보고 비켜 지나간다** — 시뮬 6회 전부 2랩 완주, 접촉 0,
  최소 거리 0.19~0.24 m, 랩타임 47.1~49.6 s(빈 트랙 43.4~44.6 s).
- 뒤에서 상대가 붙어도 우리 쪽에서 할 일은 없다. **절대 후진하지 않는다**(후진 기능 자체가 없다).
- 충돌이 예상되면 규정대로 **리모컨을 켜서** 세우고, 헤딩만 바꿔 `clear` → `go` 로 재출발한다.

추월을 시험 중에 켜 보려면(권장하지 않는다, 검증이 안 끝났다) 주행 전에 설정 한 줄을 바꾼다.

```bash
sed -i 's/^        enable: 0$/        enable: 1/' real/config/robot.yaml
```

`race.obs2.frenet.lead.enable` 이 그 줄이다. 켜면 앞차 옆으로 **0단계 마진(장애물 0.20 m,
벽 0.05 m)에서만** 통과선을 만든다. 그 마진이 안 나오면 게이트를 아예 만들지 않고 따라가기로
돌아가므로 **켜도 멈춰 서지는 않는다**. 되돌리려면 `0` 으로 다시 바꾸거나 저장소를 다시 받는다.

### 0-6. 상대가 정한 출발 위치에서 출발하기

**놓기(진행 방향) → `rr` → 거부되면 `pose` → 그래도 거부면 `rv` 에서 2D Pose Estimate → `go`.**

상대가 트랙의 아무 지점을 출발 위치로 정해도 **경로를 다시 만들 필요는 없다.** 랩 카운트는 출발
지점과 무관하다(차를 세운 자리에서 가장 가까운 경로 인덱스가 시작점이고, 한 랩은 경로 길이만큼의
진행이다). 필요한 것은 **위치추정을 그 자리에 맞추는 것** 하나다.

1. 차를 그 자리에 **진행 방향으로** 놓는다.
2. `rr` 을 돌린다. 위치추정 단계에서 레이저가 맵과 한 곳에서만 맞으면
   `laser match: the car is at (...), path index N, cost ..., margin ...` 가 찍히고 **추가 입력 없이**
   출발 준비까지 간다 → `go`.
3. 두 곳이 비슷하게 맞으면 `laser match did not place the car: two places on the track match almost
   equally` 가 찍히고 저장된 출발 표시로 심는다. 주행 창은 `지도 일치 ...` 를 띄우며 **180 초**
   기다리므로 그 안에 둘 중 하나를 한다.
   - **`pose`** 를 친다. 통과하면 한 줄에 일치값이 찍히고 `go` 로 출발한다. 코너에서 잘 된다.
   - 거부되면 다른 터미널에서 **`rv`** 로 RViz 를 띄우고 **2D Pose Estimate** 로 차가 있는 자리를
     찍고 보는 방향으로 드래그한다. 주행 창의 지도 일치가 **0.14 m 이하**로 떨어지면 `go`.
4. 어느 쪽도 안 되면 차를 **코너로 옮겨** 2를 다시 한다. 그래도 안 되면 원래 출발 표시 위에 놓는다.

측정(sim_track, 2026-12-12). 네 지점에 차를 놓고 돌린 결과 **네 곳 모두 출발해서 2랩을 돌았고
접촉 0**이다. 차이는 입력 횟수뿐이다.

| 출발 지점 | 경로 곡률 | 레이저 자동 정합 | 필요한 입력 | 랩타임 |
|---|---|---|---|---|
| 인덱스 200 (코너) | 1.14 | **통과** (일치 0.050 m, 여유 0.067 m) | 없음 | 44.08 / 44.55 s |
| 인덱스 100 (직선) | 0.15 | 거부 (여유 0.036 < 0.05) | 클릭 1회 | 43.71 / 43.42 s |
| 인덱스 400 (직선) | -0.10 | 거부 (여유 0.012) | 클릭 1회 | 43.68 / 43.37 s |
| 인덱스 579 (직선) | 0.06 | 거부 (여유 0.035) | 클릭 1회 | 43.72 / 43.41 s |

맵 위 50 지점을 오프라인으로 훑으면(합성 스캔, 시뮬 720빔·실차 249빔 두 모델) **수락 12~14 %,
오수락 0**이고, 수락된 지점의 평균 |곡률| 0.75 대 거부된 지점 0.25 다. 즉 **자동 정합은 코너에서만
된다**. 닫힌 트랙의 직선은 한 번의 정지 스캔으로 구분할 수 없고, 구분되게 한계를 낮추면 미터 단위로
틀린 자리를 받아들인다(NOTES 12절). 그래서 한계는 그대로 두고 **클릭 한 번**을 절차로 쓴다.

### 0-7. 손으로 단계를 밟을 때 (rr 이 막혔을 때)

`rr` 이 어느 단계에서 멈췄는지 보고 그 단계만 아래 단축어로 다시 한다. 통신이 아예 안 되면
3-A 절의 폴백 전송으로 바꾼다.

| 단축어 | 하는 일 |
| --- | --- |
| `sp [맵폴더]` | git pull + 기종 이미지 pull/빌드 + 맵 설치 (폴더를 안 주면 USB·Downloads 에서 찾는다) |
| `rr [맵이름]` | 정리 → bringup → 통신 점검 → 주행 (기본 `exam`) |
| `bye` | 컨테이너 제거 + `.bashrc` 한 줄 제거 + 저장소 폴더 삭제 |
| `bu` | bringup (PRO 호스트 / LIMO1 조교 이미지, 리모컨 끈 상태) |
| `ct` | `limo_race` 컨테이너 (3-A 폴백 전송, 안에서 ROS·단축어 자동 source) |
| `dc` | 통신 확인 10초 (`/scan`, `/tf`, `/odometry/filtered`, `map_server/get_state`) |
| `mc <받은맵폴더>` | 받은 YAML·PGM 을 `maps/exam/map.yaml` + `map.pgm` 으로 복사 |
| `mp` / `pt` / `rc` | 매핑 / 경로만 다시 계산 / 주행(`track`) |
| `ep` / `er` | 시험 맵 경로(`--rviz-start`) / 시험 맵 주행(`map_name:=exam`) |
| `rv` | RViz (`real.rviz` 로 2D Pose Estimate) |
| `wf` / `wn` | 와이파이 끄기 / 켜기 (호스트 전용) |
| `sc` | 단어 목록 다시 보기 |

단축어 `dc` 는 계산기 `dc` 를 가린다. 그 터미널에서 계산기가 필요하면 `/usr/bin/dc` 로 부른다.
Midnight Commander가 설치돼 있으면 `mc` 는 파일 관리자 `mc` 를 가린다. 파일 관리자는 `/usr/bin/mc` 로 부른다.

## 1. 새 차량 준비 · 처음 한 번

```bash
cd ~/Documents && git clone --depth 1 https://github.com/wjchoi777/limo-roboracer-final.git
```

당일 준비는 0-1 절의 `sp` 한 줄로 끝난다. 아래는 `sp` 가 안 될 때 손으로 하는 같은 일이다.
두 이미지는 Docker Hub 에 ARM64 로 올려 두었다.

```bash
sudo docker pull wj7777/limo_race:pro-humble
```

```bash
sudo docker pull wj7777/limo_race:limo1-humble
```

받을 수 없으면 그 기종의 Dockerfile 로 로봇에서 빌드한다. PRO 는 ROS Humble Core 기반 경량
이미지이고, LIMO1 은 조교 이미지에 EKF 가 필요한 `libgeographic19`·`ros-humble-geographic-msgs`,
nav2(같은 버전으로 맞춘 것), RViz, xacro 를 더한 것이다.

```bash
cd ~/Documents/limo-roboracer-final &&
sudo docker build -t wj7777/limo_race:pro-humble -f docker/Dockerfile.pro docker
```

```bash
cd ~/Documents/limo-roboracer-final &&
sudo docker build -t wj7777/limo_race:limo1-humble -f docker/Dockerfile.limo1 docker
```

PRO 에서 직접 매핑도 하려면 빌드 명령에 `--build-arg PRO_MAPPING=1` 을 더한다(올려 둔
`pro-humble` 에는 Cartographer 가 없다). 이미 받은 `wj7777/limo_race:real-v3.6` 와
`limo-race-pro:humble` 는 `rr` 의 폴백 이미지로 그대로 쓸 수 있다. 검증된 ARM64 이미지
tar 를 가져왔다면 로봇에서 `sudo docker load -i limo-race-pro-arm64.tar` 로 넣는다.

## 2. Bringup · 로봇 화면, 터미널 1

리모컨을 끈 상태에서 실행하고 이 터미널을 그대로 둔다. 우리 bringup은 카메라를 켜지 않는다.

bringup 은 라이다 각도·주기·sample_rate·거리를 **우리 설정**(`real/config/robot.yaml` 의 `lidar:`
블록, PRO ±110° / 10 Hz / 4 kHz / 0.01–64 m)으로 지정한다. 로봇의 `wego_ws` params 파일은 읽기만
하고 바꾸지 않는다: 그 파일의 포트·보드레이트·기종 값을 그대로 두고 위 네 항목만 덮어쓴 복사본을
`logs/run_*/ydlidar_params.yaml` 에 쓴 뒤 그 파일로 드라이버 노드를 띄운다. 배너에 한 줄이 찍힌다 —
`라이다 params 를 우리 설정으로 지정했다 (...): angle_min -110.0 (로봇 -180.0), ...`.
params 파일을 못 찾으면 `WARNING ...` 한 줄과 함께 로봇 launch 를 그대로 쓴다.
`LIMO_LIDAR_PARAMS=<파일>` 로 기준 파일을, `LIMO_LIDAR_LAUNCH=<launch>` 로 예전 동작을 지정할 수 있다.

**PRO · 호스트**

PRO 시험에서는 로봇에 연결된 화면에서 창 1을 연다.

```bash
source ~/wego_ws/install/setup.bash &&
ROS_LOCALHOST_ONLY=1 ros2 launch ~/Documents/limo-roboracer-final/real/launch/bringup.launch.py
```

**LIMO1 · 주행과 같은 컨테이너**

LIMO1 호스트는 Ubuntu 18.04 라 ROS 가 없다. 그래서 bringup 도 주행 컨테이너 안에서 돌리고
컨테이너 간 통신을 아예 만들지 않는다. `rr` 이 이 일을 하므로 보통은 직접 칠 필요가 없다.
손으로 할 때는 `limo1-humble` 컨테이너를 열고 그 안에서 bringup 을 백그라운드로 띄운다.

```bash
sudo docker run -it --rm --name limo_race --network host --ipc host --privileged \
  -v "$HOME:$HOME" -v /tmp/.X11-unix:/tmp/.X11-unix -w "$HOME/Documents/limo-roboracer-final" \
  -e "DISPLAY=$DISPLAY" -e ROS_LOCALHOST_ONLY=1 -e LIMO_MODEL=LIMO1 \
  wj7777/limo_race:limo1-humble bash
```

```bash
source /opt/ros/humble/setup.bash && source real/race/tools/overlay.sh &&
ros2 launch real/launch/bringup.launch.py
```

`overlay.sh` 는 기종을 보고 `limo_basic_ws` 를 먼저 찾고, 같은 셸에서 두 번 source 해도
한 번만 올린다. LIMO1 에서는 중계가 없고(드라이버가 `/cmd_vel` Twist 를 직접 받는다),
URDF 는 저장소의 카메라 없는 `real/launch/urdf/limo_nocam.xacro` 를 쓴다. 수업
`limo_ackerman.xacro` 는 `limo_depth_camera` 매크로가 수업 `limo_xacro.xacro` 에 없어서
그대로 쓰면 `unknown macro name` 으로 bringup 이 서지 않는다. xacro 가 실패하면 bringup 은
`base_link -> laser_link` static TF 로 대신하고 주행을 계속한다. 조교 이미지와 수업
워크스페이스는 고치지 않는다.

장치를 못 찾을 때만 수업 PPT에 나온 해당 로봇의 장치 옵션을 붙여 조교 컨테이너를 다시 연다.
PPT의 `/dev/ttyTHS1`, `/dev/ttyUSB0`, `/dev/bus/usb` 옵션을 실제 장치 이름과 맞춘다.
조교 이미지·드라이버 워크스페이스는 우리가 지우지 않는다.

## 3. 우리 컨테이너

PRO 시험에서는 로봇 화면에서 창 2를 열어 로봇에서 직접 실행한다. 이 상태에서는 노트북 Wi-Fi가
끊겨도 bringup과 주행 컨테이너가 계속 동작한다. 파일을 옮길 때 기기 간 연결이 막히면
노트북과 로봇을 같은 핫스팟에 연결한다.

```bash
cd ~/Documents/limo-roboracer-final &&
source ~/wego_ws/install/setup.bash &&
sudo docker run --rm -it --pull=never --network host --ipc host --privileged \
  --user "$(id -u):$(id -g)" -v "$HOME:$HOME" -w "$PWD" \
  -e "HOME=$HOME" -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}" \
  -e ROS_LOCALHOST_ONLY=1 \
  -e "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}" \
  limo-race-pro:humble bash --norc
```

PRO 컨테이너 안에서 실행한다.

```bash
source /opt/ros/humble/setup.bash && source "$HOME/wego_ws/install/setup.bash"
```

로봇 로그인 계정의 UID/GID와 ROS 도메인·RMW 설정을 넘기고 host 네트워크와 IPC를 공유한다.
Bringup, 주행 컨테이너, RViz 모두 localhost 통신을 사용한다.
Bringup에서 별도 RMW 값을 지정했다면 컨테이너에도 같은 값을 넣는다. Docker는 로컬 이미지를 사용한다.

**LIMO1**은 노트북에서 `ssh -t agilex@IP 'tmux new -A -s limo-race'`로 접속한다.

```bash
sudo docker run -it --rm --name limo_race --network host --privileged -v "$HOME:$HOME" -w "$HOME/Documents/limo-roboracer-final" wj7777/limo_race:real-v3.6 bash
```

```bash
source /opt/ros/humble/setup.bash &&
source /home/agilex/Documents/limo_basic_ws/install/setup.bash
```

두 번째 source는 `/limo_status` 메시지를 읽는 데 필요하다.

컨테이너 안에서 기종이 보이는지 한 줄로 확인한다. PRO는 `Orin`, LIMO1은 `Nano`가 나와야 한다.

```bash
cat /proc/device-tree/model || cat /sys/firmware/devicetree/base/model
```

아무것도 안 나오면 이 창에서 `export LIMO_MODEL=PRO`(LIMO1은 `export LIMO_MODEL=LIMO1`)를
실행한 뒤 매핑·주행 launch를 띄운다. `docker run` 명령에는 아무 옵션도 더하지 않는다.

LIMO1에서 다른 SSH 창으로 같은 컨테이너에 들어갈 때는 `sudo docker exec -it limo_race bash` 후
LIMO1의 두 setup을 source한다.

### 3-A. 와이파이와 무관한 폴백 전송 (12-08 절차가 안 될 때만)

위 3절 명령이 현장에서 검증된 기본이다. 그 명령이 `--ipc host`·UID/GID 조합에서 다시
깨질 때(컨테이너가 `no /scan`, 호스트 EKF `Failed to meet update rate`, 또는 CycloneDDS가
`lo is not multicast-capable`·`Failed to find a free participant index`로 시작조차 못 할 때)만
아래로 바꾼다. 오늘 로봇에 있는 `wj7777/limo_race:real-v3.6`을 그대로 쓴다.

```bash
sudo docker run -it --rm --name limo_race --network host --privileged \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e ROS_LOCALHOST_ONLY=0 \
  -e CYCLONEDDS_URI=file://$HOME/Documents/limo-roboracer-final/real/config/dds/cyclonedds_lo.xml \
  -e FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/Documents/limo-roboracer-final/real/config/dds/fastdds_lo.xml \
  -v "$HOME:$HOME" -w "$HOME/Documents/limo-roboracer-final" wj7777/limo_race:real-v3.6 bash
```

`rr` 로 이 폴백을 쓸 때는 값 하나만 준다. `rr` 이 호스트 bringup·RViz·컨테이너에 같은 전송을 넣는다.
이 값을 주지 않으면 `rr` 은 셸 환경과 무관하게 `ROS_LOCALHOST_ONLY=1` + FastDDS 로 고정이다
(셸에 남아 있는 `ROS_LOCALHOST_ONLY`·`RMW_IMPLEMENTATION` 은 무시한다).

```bash
LIMO_RR_TRANSPORT=cyclone_lo rr exam
```

`--ipc host`도 `ROS_LOCALHOST_ONLY=1`도 쓰지 않는다. 대신 `real/config/dds/cyclonedds_lo.xml`이
인터페이스를 `127.0.0.1`로 고정하고 멀티캐스트를 끄고 `Peer 127.0.0.1` 유니캐스트로
호스트 FastDDS(`.bashrc`의 `ROS_LOCALHOST_ONLY=1`)를 찾는다. 와이파이를 뽑아도 경로가 같다.
컨테이너를 FastDDS로 돌려야 하면 같은 명령에서 `-e RMW_IMPLEMENTATION=rmw_fastrtps_cpp`만 바꾼다
(`fastdds_lo.xml`이 공유 메모리 전송을 끄고 `127.0.0.1`만 쓴다). 호스트 `.bashrc`와 수업 ws는 건드리지 않는다.

통신 확인은 컨테이너 안에서 30초면 된다. 세 토픽이 전부 `OK`여야 한다.

```bash
python3 real/diag/dds_check.py --seconds 10
```

**SSH가 끊겨도 주행이 유지되는 순서**: bringup(터미널 1)·이 컨테이너(창 2)·RViz는 모두 로봇 화면에서
띄우고, 노트북 SSH는 `sudo docker exec -it limo_race bash` 후 `ros2 topic hz /scan` 같은 보기용으로만
쓴다. 주행 launch와 `go`는 로봇 화면 창에서 입력한다.

**끊겼을 때 복구**: SSH만 끊긴 경우 주행은 계속되므로 다시 접속해 `docker exec`로 들어간다
(`--rm`이라 컨테이너를 다시 만들면 주행이 사라진다). 실수로 SSH 창에서 주행을 띄웠다가 끊겼으면
로봇 화면에서 `sudo docker ps`로 컨테이너를 확인하고 `docker exec`로 들어가
`ros2 topic pub --once /race/estop std_msgs/Bool "{data: true}"`로 세운 뒤 3절부터 다시 시작한다.
세 토픽이 전부 `MISSING`이면 호스트 bringup이 죽은 것이므로 터미널 1에서 2절 명령을 다시 실행한다.
`CYCLONEDDS_URI`가 비어 있거나 파일 경로가 틀리면 Cyclone이 시작하지 못하므로
컨테이너에서 `echo $CYCLONEDDS_URI`와 그 파일 존재를 먼저 확인한다.

## 4. 직접 매핑할 때

PRO에서 직접 매핑할 경우 최초 빌드 명령에 `--build-arg PRO_MAPPING=1`을 추가하거나, 이미 받은
`wj7777/limo_race:real-v3.6`를 위 `docker run`의 이미지 이름에 넣는다.

```bash
ros2 launch real/launch/mapping.launch.py
```

리모컨으로 통로 가운데를 0.2~0.3 m/s로 한 바퀴 돌고 출발점에 정지한 뒤 **Ctrl+C 한 번**.
이번 매핑의 저장과 경로 생성이 끝나고 **PASS**가 뜨면 리모컨을 끈다.

기본 맵 폴더는 `real/race/maps/track/`이다. 이번 `map.yaml`·`map.pgm`과
`map_traj.npy`로 같은 폴더의 `global_path.npz`를 새로 생성한다.
새 매핑 시작 시 이전 산출물은 그 폴더의 `previous/`에 보관하고 출발 허가를 무효화한다.
맵 저장·궤적 저장·경로 생성에 실패하거나 WARN이면 이전 경로로 출발할 수 없다.
경로 생성이 중단된 경우에도 이번 매핑이 정상 저장됐을 때만 `ros2 launch real/launch/mapping.launch.py path_only:=true`로 다시 계산할 수 있다.
기본 후보가 모두 탈락하면 기록한 한 바퀴 가까이에서 후보를 한 번 더 만들고 같은 기준으로 검사한다.

로그는 매 실행마다 새 `logs/run_날짜_시각_고유값/` 폴더에 저장한다.
터미널에 출력되는 폴더의 `mapping_real.md`, `precompute_real.md`와 JSON 보고서를 확인한다.
PASS는 기존 길이·차체 여유 기준과 그 실행에서 **채택한 곡률 상한**을 만족해야 한다.
상한은 최적화 전에 한 번 정해진다. 보고서의 `curvature cap pre-check` 절에서
추정 최소 곡률과 채택한 상한을 확인한다. 기본은 1.40 m⁻¹이고, 트랙의 가장 급한 코너가
폭을 다 써도 1.40 을 넘을 때만 1.80 m⁻¹을 쓴다. 1.80 으로도 안 되면 FAIL이다.
조향 물리 한계(2.2329)·명령 상한(2.0)·85% 길이·차체 여유 기준은 바꾸지 않았다.

매핑이 끝나면 **트랙 측정 한 줄**이 나온다. 이 줄로 트랙이 안전 범위인지 바로 판단한다.

```
트랙 측정: 최소 통로 폭 0.92 m, 가장 급한 코너 추정 최소 곡률 1.057 1/m (-4.68, 1.50), 채택 곡률 상한 1.40 1/m (base)
  WARNING: 최소 통로 폭 0.92 m 가 검증된 안전 폭 1.38 m 보다 좁다 - 완주율이 떨어질 수 있다
```

경고가 나오면 **그 트랙에서는 완주를 보장할 수 없다**. 시뮬에서 통로 폭 1.00 / 0.85 / 0.75 / 0.65 m
를 각 3회 돌려 전부 완주 0 이었고, 원인은 좁은 통로에서 AMCL 공분산이 출발 게이트
`cov_xy_max` 0.25 를 넘어 차가 서는 것이다(NOTES 16절). 접촉은 0 이므로 위험한 실패는 아니지만
랩을 못 채운다. 경고가 나오면 출발 전에 조교에게 통로 폭을 확인하고, 가능하면 넓은 쪽으로 코스를
잡는다. 같은 줄은 `mapping_real.md` 에도 남는다.

### 4-1. 시험 제공 맵으로 경로 준비

조교가 제공한 ROS 맵 YAML과 YAML이 가리키는 PGM을 `real/race/maps/exam/`에 둔다.
YAML 파일 이름은 `map.yaml`로 하고 `image`에는 같은 폴더의 PGM 파일 이름을 쓴다.

시험 맵을 미리 받았다면 NumPy와 PyYAML이 설치된 노트북에서 저장소 루트로 이동해 한 줄로 확인한다.

```bash
python3 real/race/tools/check_official_map.py /path/to/exam-map
```

브라우저에서 맵의 실제 출발점부터 진행 방향으로 드래그한 뒤 **경로 검사**를 누른다.
브라우저가 자동으로 열리지 않으면 터미널에 표시된 주소를 연다.
로봇이나 ROS 없이 실차 PRO 설정으로 경로를 계산하고, 터미널에 `PASS` 또는 거부 사유와
`logs/tmp/official-map-*/path.png` 경로를 출력한다.
그림에서 녹색은 통과 경로, 붉은색은 검사에서 탈락한 후보, 파란 화살표는 출발 위치와 방향이다.
경로 생성 전에 거부되면 맵에 출발점만 표시한다.

노트북에 맵을 받았다면 해당 폴더에서 `IP`와 이미지 파일 이름을 실제 값으로 바꿔 실행한다.

```bash
ssh wego@IP 'mkdir -p ~/Documents/limo-roboracer-final/real/race/maps/exam' &&
scp map.yaml map.pgm wego@IP:Documents/limo-roboracer-final/real/race/maps/exam/
```

주행 launch를 띄우기 전에 창 2의 컨테이너에서 아래를 실행한다.

```bash
python3 real/race/precompute_real.py --map-name exam --rviz-start
```

RViz가 설치된 로봇 호스트의 창 3에서 실행한다.

```bash
source ~/wego_ws/install/setup.bash &&
ROS_LOCALHOST_ONLY=1 rviz2 -d ~/Documents/limo-roboracer-final/real/launch/real.rviz
```

맵이 보이면 **2D Pose Estimate**로 실제 출발 표시를 클릭하고 주행 방향으로 드래그한다.
창 2가 좌표와 방향을 받아 경로를 계산한다. 조교가 수치로 알려 줬다면 `--official-start X Y YAW`로 입력할 수 있다.
지도에서 닫힌 통로와 주 내벽을 찾고, 통로 안의 작은 섬은 중앙선을 그릴 때 건너뛴다.
경로와 차체 여유는 원본 맵으로 검사한다. 비슷한 크기의 내벽이 두 개 이상이거나 통로가 열린 맵은
출발을 거부한다. `PASS`가 뜨면 차를 표시 위치와 방향에
맞추고 같은 맵 이름으로 주행을 띄운 뒤, RViz에서 경로와 출발 방향을 확인한다.

```bash
ros2 launch real/launch/race.launch.py map_name:=exam
```

시험 전 위치 보정은 같은 RViz의 **2D Pose Estimate**로 정지한 차의 자리와 방향을 다시 찍는다.
맵이나 출발 위치를 바꿨으면 경로 준비 명령부터 다시 실행한다.

## 5. 주행

```bash
ros2 launch real/launch/race.launch.py
```

같은 기본 `track`의 이번 PASS 경로를 읽고 맵·궤적·경로 해시를 확인한다.
**PRO 기본 속도 상한은 1.0 m/s**다. 명령에 속도 옵션을 넣지 않는다.

주행 시작 10초 뒤 상태 줄에 `align cpp`가 나와야 한다. `align python`이면 시작 배너의 안내대로 컨테이너에서 `apt update && apt install -y g++` 후 `bash real/race/cpp/build.sh`를 실행한다.

`control_mode=3`이나 명령 모드 오류가 나오면 리모컨이 꺼져 있는지 확인하고,
**터미널 1의 bringup을 종료한 뒤 같은 bringup 명령으로 다시 켠다.**
그 다음 주행 launch를 다시 실행한다.

**출발 준비 완료**와 **심판의 출발 신호**를 확인한 뒤 주행 창에서 `go`를 입력한다. 준비 중 입력한
`go`는 예약될 수 있다. 일찍 입력했으면 Ctrl+C로 주행 launch를 종료하고 다시 켠다.
정지는 `stop`, 비상정지 후 재출발은 `clear` → `go`, 정지 상태에서 위치 재설정은 `pose`다.
종료는 Ctrl+C 한 번이다. 기종은 보드에서 판별하고 판별 실패 시 출발하지 않는다.

`pose` 는 **주행 노드 하나만** 처리한다: 지금 있는 자리를 레이저로 맵에 맞춰 보고(지도 일치
0.14 m 이하) 통과하면 AMCL 을 그 자리로 다시 심고, 실패하면 경로 전체를 훑어 맞는 자리를 찾고,
그래도 실패하면 거부한다. 차를 들어 옮겨 **저장된 출발점**으로 되돌려야 할 때만 주행을 멈추고
손으로 실행한다(상태 출력 창의 안내와 같다).

```bash
python3 real/race/tools/set_initialpose.py --config real/config/robot.yaml --map-name exam --search
```

### 5-1. 연습 중 중간에 멈춘 뒤 다시 출발하기

시험 주행 중 재배치·포즈 보정·재출발은 심판 지시에 따른다. 수업 OT 자료는 사람의 개입을 받은 랩의
기록을 무효로 하고, 트랙 이탈·재위치추정용 초기 자세·심판의 중지 선언을 예외 사유로 제시한다.

1. 같은 창에서 `stop`을 쳐 비상정지를 건다. 바퀴가 선 것을 보고 다음으로 넘어간다.
2. 차를 손으로 트랙 통로 가운데, **진행 방향**으로 놓는다.
3. 노트북에서 RViz를 띄운다. 이 설정은 Fixed Frame이 `map`이고 맵·`/scan`·TF·전역 경로·
   주행 경로·차 위치·장애물을 함께 보여주며, 2D Pose Estimate는 `/initialpose`로 나간다.

   ```bash
   rviz2 -d real/launch/real.rviz
   ```
4. **2D Pose Estimate**로 차가 있는 자리를 찍고 차가 보는 방향으로 끌어 놓는다.
5. `/scan` 점들이 맵의 벽 위에 겹치는지 본다. 겹치지 않으면 겹칠 때까지 4번을 다시 한다.
   주행 노드가 출력하는 지도 일치 값이 0.14 m 이하여야 출발을 허가한다.
6. `clear`로 비상정지를 풀고 `go`를 친다.

`pose`는 저장된 **출발 위치**로 AMCL을 다시 심는 명령이다. 차가 출발 표시 위에 있을 때만 쓴다.
트랙 중간에서 쓰면 틀린 위치를 심는다. 주행 중에는 거부되고 비상정지·출발 대기 상태에서만 받는다.

주행 노드가 `halted`로 들어갔으면 `go`가 무시된다(`go ... ignored ... halted=1`).
이때는 Ctrl+C로 주행 launch를 끝내고 5절의 주행 명령을 다시 실행한다. bringup은 그대로 둔다.

## 6. 로그 보관·정리

주행을 종료하고 정리 전에 **노트북의 로컬 터미널**에서 복사한다.

```bash
scp -r wego@로봇IP:~/Documents/limo-roboracer-final/logs ~/limo-logs
```

LIMO1은 다음을 쓴다.

```bash
scp -r agilex@로봇IP:~/Documents/limo-roboracer-final/logs ~/limo-logs
```

우리 컨테이너를 연 셸에서 `exit`를 실행하고, 로봇 호스트의 bringup은 Ctrl+C로 종료한다.
같은 차량에서 재실행할 때는 로컬 이미지와 로그를 재사용한다.

## 안 될 때

- `/scan`이 없으면 먼저 bringup이 켜져 있는지 본다. PRO에서는 창 2의 `--user`, host IPC, ROS 설정이 창 1과 맞는지 확인한다.
- 매핑이 WARN·FAIL이면 해당 실행 보고서를 확인한다. 맵·궤적은 저장됐고 경로만 실패했으면 `path_only:=true`로 다시 계산한다.
- 이전 경로·변경된 맵이라는 출발 거부가 나오면 새 매핑을 정상 종료하고 PASS를 확인한다.
- 위치추정이 오래 걸리면 차를 출발 표시와 방향에 맞추고 지도 일치가 0.14 m 이하인지 확인한다. 정지 상태에서 `pose`를 쓰거나 RViz의 **2D Pose Estimate**로 실제 자리와 방향을 찍는다.
- **위치추정 공분산은 경로 좌표계로 본다**: 횡방향 ≤ 0.25, **진행 방향 ≤ 0.60**, yaw ≤ 0.20.
  복도에서는 레이저가 진행 방향 위치를 못 짚어 그 성분만 커지는데, 충돌 여유와 횡오차는 횡·yaw 가
  결정하므로 진행 방향만 커진 경우는 세우지 않는다. 대기 화면은 `cov 진행 x 횡 y yaw z` 로 찍힌다.
- 계획 말고는 아무 사유도 없을 때(`blocked`/`no_plan` 만) 1 s 뒤부터 **0.1 m/s 로 전진**한다
  (`blocked_creep`). 조건은 맵과 무관한 **원시 스캔 전방 여유 0.30 m** 이상이고, 최종 궤적 가드는
  그대로 돈다(장애물 여유 0.10 m 유지, 벽 여유만 면제 — 맵이 틀린 경우가 이 분기다).
  10 s 동안 0.15 m 도 못 가면 포기하고 정지한 뒤 한 줄 남긴다. 상태는 `앞이 막혀 서서히 전진`.
  **앞 2 m 회랑에 최근 움직인 차 크기 트랙이 있으면 서서히 전진하지 않는다** — 추종은 동적 가드의
  간격에 맡긴다. 그 차가 5 s 넘게 멈춰 있으면 정물로 보고 그때부터 우회·전진을 허용한다
  (상대가 사고로 섰을 때 영구 대기하지 않도록).
- 계획이 한 번 막히면 **1 s 뒤**(`restart_after_s`) 완화 최종 단계(creep 0.1 m/s, 장애물 0.01 m,
  벽 0.0 m)를 쓴다. creep 으로 풀린 계획은 다음 틱에도 creep 를 쓸 수 있게 타이머를 유지한다 —
  예전에는 한 틱만 기어가고 다시 1 s 서는 왕복이 됐다.
- 계획만 막힌 상태가 **3 s** 이어지면 **런타임 정적 트랙을 한 번 비우고 다시 계획**한다(2 s 간격,
  최대 3회). 맵에서 온 장애물은 그대로 두고, 실제 상자는 다음 스캔 3히트(~0.3 s)에 되살아난다.
  `clear`(비상정지 해제)도 같은 초기화를 한다.
- `rejoin_blocked`는 더 이상 정지 사유가 아니다: 복귀 타깃을 0.5 s 안에 못 찾으면 그 자리의
  횡오프셋에서 시작하는 Frenet 계획으로 넘긴다(`race_raw.csv` 의 `rejoin` 열이
  `forward`/`no_target`/`creep`/`off` 로 찍힌다). `blocked`가 반복되면 `stop`으로 정지시키고
  Ctrl+C로 로그를 저장한다. `race_raw.csv`와 `race_node_real.json`에서 위치추정, 경로 검사 탈락, 계산 시간 초과를 구분한다.
- `control_mode=3`이면 리모컨을 끈다. 같은 bringup 에서 1 로 돌아오고, 그 뒤 `clear` → `go` 다.
- `limo_msgs`를 못 읽으면 우리 Docker 안에서 해당 기종의 드라이버 workspace source를 확인한다.
- LIMO1 장치가 안 잡히면 PPT의 장치 옵션으로 조교 컨테이너를 다시 연다.
- 와이파이 상태에 따라 토픽이 흔들리면 3-A 절로 바꾸고 `python3 real/diag/dds_check.py`로 판정한다.
- `rr 실패: [기종]` 이면 보드 문자열을 못 읽은 것이다. 그 창에서 `export LIMO_MODEL=PRO`(또는 `LIMO1`) 뒤 다시 `rr`.
- `rr 실패: [이미지]` 면 그 기종 이미지가 로컬에 없다. 와이파이를 켜고 `sp` 를 한 번 돌린다.
- `rr 실패: [토픽대기]` 면 bringup 로그의 마지막 줄, 리모컨, 라이다 USB 순서로 본다.
- `rr 실패: [통신점검]` 에서 `map_server/get_state` 가 MISSING 이면 3-A 절 폴백으로 바꾼다.

일반 매핑·path_only·주행 launch 구성과 검사 스위트로 배포 전 검증한다.
기존 맵·경로로 주행하거나 전체 주행 시뮬을 반복하는 검증은 하지 않는다.
