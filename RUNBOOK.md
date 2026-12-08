# LIMO 실차 런북

## 멈췄을 때 재출발 (5줄)

1. 주행 창에 `stop` -> 바퀴가 서는 것을 본다.
2. 차를 손으로 통로 가운데, 진행 방향으로 놓는다.
3. `rviz2 -d real/launch/real.rviz` 에서 **2D Pose Estimate** 로 그 자리·그 방향을 찍는다.
4. `/scan` 점이 맵 벽에 겹치고 주행 창의 지도 일치 값이 **0.14 m 이하**인지 본다 (아니면 3 반복).
5. `clear` -> `go`. `halted` 가 찍혔으면 Ctrl+C 로 주행만 끝내고 5절 명령을 다시 실행한다.

자세한 설명은 5-1 절. 아래는 처음부터 하는 절차다.

배포: GitHub `main`, 태그 `real-final-6`. 이미지: `wj7777/limo_race:real-v3.6`.
**실제 라이다 수신·매핑 품질·실차 주행 검증은 현장에서 남아 있다.**
로봇 화면에서는 이미지 받기와 bringup, 노트북 SSH에서는 우리 Docker와 매핑·주행을 실행한다.
코드는 `~/Documents`에 두고, 의존성 설치는 컨테이너 안에서만 한다.

## 1. 받기 · 로봇 화면, 터미널 1

```bash
sudo docker pull wj7777/limo_race:real-v3.6
```

```bash
cd ~/Documents && git clone --single-branch --branch main https://github.com/wjchoi777/limo-roboracer-final.git
```

LIMO1에서 조교 이미지가 없으면 다음도 실행한다.

```bash
sudo docker pull yspark98/limo1_humble:latest
```

## 2. Bringup · 로봇 화면, 터미널 1

리모컨을 끈 상태에서 실행하고 이 터미널을 그대로 둔다. 우리 bringup은 카메라를 켜지 않는다.

**PRO · 호스트**

```bash
source ~/wego_ws/install/setup.bash && ros2 launch ~/Documents/limo-roboracer-final/real/launch/bringup.launch.py
```

**LIMO1 · 조교 Docker**

```bash
sudo docker run -it --rm --network host --privileged -v "$HOME:$HOME" -w "$HOME/Documents/limo-roboracer-final" yspark98/limo1_humble:latest bash
```

조교 컨테이너 안에서:

```bash
source /home/agilex/Documents/limo_basic_ws/install/setup.bash && ros2 launch real/launch/bringup.launch.py
```

장치를 못 찾을 때만 수업 PPT에 나온 해당 로봇의 장치 옵션을 붙여 조교 컨테이너를 다시 연다.
PPT의 `/dev/ttyTHS1`, `/dev/ttyUSB0`, `/dev/bus/usb` 옵션을 실제 장치 이름과 맞춘다.
조교 이미지·드라이버 워크스페이스는 우리가 지우지 않는다.

## 3. 우리 컨테이너 · 노트북 SSH

실습실 Wi-Fi는 기기 간 통신이 막히므로 **노트북과 로봇을 같은 폰 핫스팟**에 연결한다.
노트북에서 PRO는 `ssh wego@로봇IP`, LIMO1은 `ssh agilex@로봇IP`로 접속한다.

**tmux는 선택이다.** SSH 접속 후 `tmux new -s limo`로 연 뒤 작업할 수 있다.
이 세션을 썼다면 SSH 재접속 후 `tmux attach -t limo`로 돌아간다.

```bash
sudo docker run -it --rm --name limo_race --network host --privileged -v "$HOME:$HOME" -w "$HOME/Documents/limo-roboracer-final" wj7777/limo_race:real-v3.6 bash
```

Docker 안에 들어갈 때마다 source한다.

**PRO:**

```bash
source /opt/ros/humble/setup.bash
source /home/wego/wego_ws/install/setup.bash
```

**LIMO1:**

```bash
source /opt/ros/humble/setup.bash
source /home/agilex/Documents/limo_basic_ws/install/setup.bash
```

두 번째 source는 `/limo_status` 메시지를 읽는 데 필요하다.

컨테이너 안에서 기종이 보이는지 한 줄로 확인한다. PRO는 `Orin`, LIMO1은 `Nano`가 나와야 한다.

```bash
cat /proc/device-tree/model || cat /sys/firmware/devicetree/base/model
```

아무것도 안 나오면 이 창에서 `export LIMO_MODEL=PRO`(LIMO1은 `export LIMO_MODEL=LIMO1`)를
실행한 뒤 매핑·주행 launch를 띄운다. `docker run` 명령에는 아무 옵션도 더하지 않는다.

다른 SSH 창에서 같은 컨테이너에 들어가는 명령:

```bash
sudo docker exec -it limo_race bash
```

이 창에서도 해당 기종의 위 source 명령을 다시 실행한다.

## 4. 매핑

```bash
ros2 launch real/launch/mapping.launch.py
```

리모컨으로 통로 가운데를 0.2~0.3 m/s로 한 바퀴 돌고 출발점에 정지한 뒤 **Ctrl+C 한 번**.
이번 매핑의 저장과 경로 생성이 끝나고 **PASS**가 뜨면 리모컨을 끈다.

기본 맵 폴더는 `real/race/maps/track/`이다. 이번 `map.yaml`·`map.pgm`과
`map_traj.npy`로 같은 폴더의 `global_path.npz`를 새로 생성한다.
새 매핑 시작 시 이전 산출물은 그 폴더의 `previous/`에 보관하고 출발 허가를 무효화한다.
맵 저장·궤적 저장·경로 생성에 실패하거나 WARN이면 이전 경로로 출발할 수 없다.
경로 생성이 중단된 경우에도 이번 매핑이 정상 저장됐을 때만 경로 계산을 재개할 수 있다.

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
아래 `X Y YAW`는 출발 표시의 맵 좌표(m)와 주행 방향(rad)으로 바꾼다.

```bash
timeout 300s python3 real/race/precompute_real.py --map-name exam --official-start X Y YAW
```

내벽이 지도에 표시된 단일 폐루프에서 통로 중앙을 기준으로 경로를 만든다. 갈림길로 인해
폐루프가 여러 개이거나 통로가 열린 맵이면 출발을 거부한다. `PASS` 후 RViz에서 경로와
출발 방향을 확인한다. 실제 차를 표시 위치와 방향에 맞춘 뒤 같은 맵 이름으로 주행을 띄운다.

```bash
timeout --foreground -s INT 30m ros2 launch real/launch/race.launch.py map_name:=exam
```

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

**출발 준비 완료** 후 주행을 띄운 **SSH 창에서 `go`**를 입력한다.
정지는 `stop`, 비상정지 후 재출발은 `clear` → `go`, 정지 상태에서 위치 재설정은 `pose`다.
종료는 Ctrl+C 한 번이다. 기종은 보드에서 판별하고 판별 실패 시 출발하지 않는다.

### 5-1. 중간에 멈춘 뒤 다시 출발하기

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

우리 컨테이너에서 `exit`로 나온 뒤, **로봇 호스트**에서 정리한다.
다른 `docker exec` 창이 아닌 처음 `docker run`으로 연 셸을 종료해야 `--rm` 컨테이너가 끝난다.

```bash
sudo docker rmi wj7777/limo_race:real-v3.6 && sudo rm -rf ~/Documents/limo-roboracer-final
```

## 안 될 때

- 매핑이 WARN·FAIL이면 해당 실행 보고서를 확인하고 다시 매핑한다. `--force`로 우회하지 않는다.
- 이전 경로·변경된 맵이라는 출발 거부가 나오면 새 매핑을 정상 종료하고 PASS를 확인한다.
- 위치가 안 잡히면 정지 상태에서 RViz의 **2D Pose Estimate**로 실제 위치를 찍는다.
- `control_mode=3`이면 리모컨을 끄고 터미널 1의 bringup을 다시 띄운다.
- `limo_msgs`를 못 읽으면 우리 Docker 안에서 해당 기종의 드라이버 workspace source를 확인한다.
- LIMO1 장치가 안 잡히면 PPT의 장치 옵션으로 조교 컨테이너를 다시 연다.

일반 매핑·path_only·주행 launch 구성과 검사 스위트로 배포 전 검증한다.
기존 맵·경로로 주행하거나 전체 주행 시뮬을 반복하는 검증은 하지 않는다.
