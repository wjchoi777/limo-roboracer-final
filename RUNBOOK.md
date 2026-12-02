# 실차 런북 — LIMO PRO, LIMO1

기준: 현장 테스트 브랜치 `field/real-final-6-20261202`, 이미지 `wj7777/limo_race:real-v3.6`.
`real-final-6` 정식 태그는 현장 검증 뒤로 보류한다.
구조·측정값·한계·결정은 `NOTES.md`.

## 실습실 규칙

- 실습은 **로봇 화면에서 직접** 한다. 실습실 Wi-Fi 는 인터넷만 되고 노트북–로봇 통신이 막혀 ssh 가 안 된다.
- 코드는 **`~/Documents` 안에만** 둔다. 매번 GitHub clone + Docker Hub pull 로 받는다.
- 의존성 설치는 **도커 컨테이너 안에서만**. 호스트에 아무것도 설치하지 않는다.
- 끝나면 컨테이너·이미지·코드를 **지운다**.
- 카메라는 쓰지 않는다. bringup 이 빼고 켠다.

기종(`PRO`/`LIMO1`)은 보드에서 **스스로 판별한다**. 판별이 안 되면 추측하지 않고 이유와 다음 행동을
찍고 거부한다 — 그때만 `--model PRO`(또는 `LIMO1`) 또는 `-e LIMO_MODEL=PRO` 를 준다.
설정 파일도 기종에 따라 자동으로 갈린다: PRO `real/config/robot.yaml`, LIMO1 `real/config/default_LIMO1.yaml`.

터미널 탭 세 개를 쓴다 — **1 bringup**, **2 우리 컨테이너(조작도 여기)**, 3 은 필요할 때.

---

## LIMO PRO

### 1. 이미지 받기

```bash
sudo docker pull wj7777/limo_race:real-v3.6
```

### 2. 코드 받기

```bash
cd ~/Documents && git clone --single-branch --branch field/real-final-6-20261202 https://github.com/wjchoi777/limo-roboracer-final.git
```

사용자 이름은 `wjchoi777`, **비밀번호 칸에 토큰(PAT)** 을 붙여 넣는다.

### 3. bringup (탭 1, 호스트)

```bash
source /opt/ros/humble/setup.bash && source ~/wego_ws/install/setup.bash && ros2 launch ~/Documents/limo-roboracer-final/real/launch/bringup.launch.py
```

리모컨은 **끈다**. 켜져 있으면 드라이버가 `control_mode 3` 으로 명령을 전부 무시한다.
드라이버 + 라이다 + EKF + URDF/TF + 중계(`/cmd_vel` → `/limo/ack_cmd`)가 뜬다. 이 탭을 그대로 둔다.

### 4. 우리 컨테이너 (탭 2)

```bash
sudo docker run -it --rm --name limo_race --network host --privileged -v "$HOME:$HOME" -w "$HOME/Documents/limo-roboracer-final" wj7777/limo_race:real-v3.6 bash
```

### 5. source (컨테이너 안, 들어갈 때마다)

```bash
source /opt/ros/humble/setup.bash && source real/race/tools/overlay.sh
```

### 6. 새 맵으로 매핑·경로 생성 (컨테이너 안, 같은 터미널)

매번 새 이름을 만든다. 이 이름은 이후 경로 계산·주행까지 그대로 쓴다.

```bash
export LIMO_EXAM_MAP="field_$(date +%Y%m%d_%H%M%S)"
```

새 폴더인지 검사하고 매핑한다. 이미 존재하면 실행하지 않고 멈춘다.

```bash
test ! -e "real/race/maps/$LIMO_EXAM_MAP" && export LIMO_LOGDIR="$PWD/logs/mapping_$LIMO_EXAM_MAP" && ros2 launch real/launch/mapping.launch.py map_name:="$LIMO_EXAM_MAP" fast_path:=false
```

리모컨을 켜고 통로 가운데로 0.2~0.3 m/s로 한 바퀴, 출발점에 멈춰 **Ctrl+C 한 번**.
그 뒤 저장·경로 계산·판정 배너가 끝날 때까지 기다린다. 끝나면 리모컨을 **다시 끈다**.

일반 매핑은 다음을 순서대로 수행한다.

1. `real/race/maps/$LIMO_EXAM_MAP/map.yaml`, 그 YAML의 `map.pgm`, 이번 매핑의 `map_traj.npy`를 저장한다.
2. 같은 이름으로 `precompute_real.py`를 실행한다. 위 맵과 궤적을 입력으로 쓰며,
   같은 폴더의 **새 `global_path.npz`**를 출력한다.
3. `$LIMO_LOGDIR/precompute_real.json`의 판정으로 PASS/WARN/FAIL 배너를 표시한다.

**경로 계산만 중단됐을 때** 아래 명령을 한 번 실행한다. 매핑을 다시 하지 않고 같은 세 파일로
계산한다. 다른 세션의 맵이나 궤적을 섞지 않는다.

```bash
export LIMO_LOGDIR="$PWD/logs/path_${LIMO_EXAM_MAP:?먼저 새 맵 이름을 지정한다}" && ros2 launch real/launch/mapping.launch.py path_only:=true map_name:="$LIMO_EXAM_MAP" fast_path:=false
```

현재 판정 로그는 `$LIMO_LOGDIR/precompute_real.json`·`precompute_real.md`다.
매핑 보고서와 Cartographer 로그는 `logs/mapping_$LIMO_EXAM_MAP/`에 남는다.
WARN도 NPZ를 저장하고 종료 코드 0을 반환할 수 있으므로 다음 검사를 통과해야 한다.
기존 85% 길이 기준은 그대로이며, 생성기 PASS 외에 최대 곡률 1.40 m⁻¹도 확인한다.

```bash
python3 - <<'CHECK'
import hashlib, json, os
from pathlib import Path
import numpy as np
name = os.environ['LIMO_EXAM_MAP']
mdir = Path.cwd() / 'real/race/maps' / name
r = json.loads((Path(os.environ['LIMO_LOGDIR']) / 'precompute_real.json').read_text())
for f in ('map.yaml', 'map.pgm', 'map_traj.npy', 'global_path.npz'):
    assert (mdir / f).is_file(), 'MISSING: ' + f
assert Path(r['map_yaml']).resolve() == (mdir / 'map.yaml').resolve()
assert Path(r['out']).resolve() == (mdir / 'global_path.npz').resolve()
assert r['map_name'] == name and r['seed'] == 'traj', '새 매핑 궤적을 사용하지 않았다'
assert r['verdict'] == 'PASS', r['warnings']
z = np.load(mdir / 'global_path.npz', allow_pickle=False)
assert str(z['meta_verdict']) == 'PASS'
for f, key in (('map.yaml', 'meta_map_yaml_sha256'), ('map.pgm', 'meta_map_sha256')):
    assert hashlib.sha256((mdir / f).read_bytes()).hexdigest() == str(z[key]), '맵 해시 불일치'
s, lim = r['score'], r['limits']
assert r['max_kappa'] <= 1.40, '최대 곡률이 1.40을 넘는다'
assert s['minclr'] >= lim['body_clear_min'], '차체 여유 부족'
assert s['pathclr'] >= lim['path_clear_min'], '경로 중심 여유 부족'
print('PASS:', name, 'max |kappa|=', r['max_kappa'], 'body clearance=', s['minclr'])
print('map:', mdir / 'map.yaml', 'path:', mdir / 'global_path.npz')
CHECK
```

궤적이 20점 미만이면 새 NPY가 저장되지 않아 위 검사가 멈춘다.
예외로 끝나거나 PASS를 출력하지 않으면 주행을 시작하지 않는다. 맵·궤적을 확인하거나 다시 매핑하며,
`--force`로 우회하지 않는다.

### 7. 같은 새 맵으로 주행 준비

위 검사가 PASS인 뒤 **같은 터미널**에서 실행한다. 첫 실차 확인은 낮은 속도로 한다.

```bash
export LIMO_LOGDIR="$PWD/logs/race_${LIMO_EXAM_MAP:?먼저 새 맵 이름을 지정한다}" && ros2 launch real/launch/race.launch.py map_name:="$LIMO_EXAM_MAP" speed_cap:=0.5
```

위 명령은 `real/race/maps/$LIMO_EXAM_MAP/map.yaml`과 같은 폴더의 `global_path.npz`를 읽는다.
터미널을 바꿨다면 방금 저장한 폴더 이름으로 `LIMO_EXAM_MAP`을 다시 지정한다.
출력의 `global path ...`·생성 시각·`verdict PASS`가 이번 폴더인지 확인한다.

기동할 때 차 상태(라이다·`/odom`·TF·Ackermann 모드·명령 모드·`/cmd_vel` 수신자·배터리·지도 일치)를
스스로 보고, 이상하면 **출발을 거부하고 다음 행동을 찍는다**.
`출발 준비 완료`가 뜨면 먼저 대기 상태를 확인한다. 실제 출발할 때만 `go`를 친다.

### 8. 정리

```bash
exit && sudo docker rmi wj7777/limo_race:real-v3.6 && rm -rf ~/Documents/limo-roboracer-final
```

로그를 가져갈 것이 있으면 **지우기 전에** USB 로 복사한다
(`cp -r ~/Documents/limo-roboracer-final/logs /media/$USER/<USB>/`).

---

## LIMO1

PRO 와 다른 것은 **bringup 뿐**이다. LIMO1 은 중계가 없다 — `limo_base` 드라이버가 `/cmd_vel`
Twist 를 직접 받는다. bringup 이 기종을 보고 중계 노드를 띄우지 않는다.

### 1. 이미지 받기

```bash
sudo docker pull wj7777/limo_race:real-v3.6 && sudo docker pull yspark98/limo1_humble:latest
```

### 2. 코드 받기

```bash
cd ~/Documents && git clone --single-branch --branch field/real-final-6-20261202 https://github.com/wjchoi777/limo-roboracer-final.git
```

### 3. bringup (탭 1, 조교 이미지 안에서 한 줄)

```bash
sudo docker run -it --rm --network host --privileged --device=/dev/ttyTHS1:/dev/ttyTHS1 --device=/dev/ttyUSB0:/dev/ttyUSB0 -v /dev/bus/usb:/dev/bus/usb -v "$HOME/Documents:/work" yspark98/limo1_humble:latest bash -lc 'source /work/limo_basic_ws/install/setup.bash && ros2 launch /work/limo-roboracer-final/real/launch/bringup.launch.py'
```

리모컨은 **끈다**. 수업 워크스페이스 이름이 다르면 `ls /work` 로 보고 그 이름을 쓴다.
`install/setup.bash` 가 없으면 아직 빌드되지 않은 것이고, 빌드는 **이 컨테이너 안에서** 하는 수업 단계다.

### 4. 우리 컨테이너 (탭 2)

```bash
sudo docker run -it --rm --name limo_race --network host --privileged -v "$HOME:$HOME" -w "$HOME/Documents/limo-roboracer-final" wj7777/limo_race:real-v3.6 bash
```

### 5. source

```bash
source /opt/ros/humble/setup.bash && source real/race/tools/overlay.sh
```

### 6. 매핑·경로 판정

위 PRO의 **6번 전체 절차**를 같은 터미널에서 따른다. 새 `LIMO_EXAM_MAP`을 만들고,
일반 매핑 → 새 YAML/PGM/궤적 저장 → 새 경로 생성 → PASS 검사를 모두 수행한다.
기종별 설정은 launch가 LIMO1용으로 고른다.

### 7. 같은 새 맵으로 주행 준비

위 PRO의 **7번 명령**을 그대로 쓴다. LIMO1도 첫 실차 확인은 `speed_cap:=0.5`다.

LIMO1은 조향 한계가 곡률 2.164 1/m로 PRO(2.233)보다 작아 경로 거부 기준이 1.991로 더 엄격하다.
라이다도 188빔 ±90° 8 Hz로 PRO(249빔 ±110° 10 Hz)보다 시야가 좁다 — 설정이 알아서 쓴다.

### 8. 정리

```bash
exit && sudo docker rmi wj7777/limo_race:real-v3.6 && rm -rf ~/Documents/limo-roboracer-final
```

조교 이미지와 수업 워크스페이스는 조교 것이다 — 우리가 지우지 않는다.

---

## 조작 — 주행 터미널에 단어를 치고 Enter

| 하고 싶은 것 | 치는 단어 | 별칭 |
|---|---|---|
| 출발 | `go` | `g`, `start` |
| 비상정지 | `stop` | `e`, `estop` |
| 비상정지 해제 | `clear` | `release`, `c` |
| 위치 재설정 | `pose` | `repose`, `p` |

- 비상정지 뒤 재출발은 `clear` → `go`.
- 검사 때 킬 스위치는 콘솔 `stop` + 리모컨 켜기다. 리모컨이 켜지면 명령 모드가 풀려 차가 멈춘다.
- `출발 준비 완료` 전에 친 `go` 는 기억해 두고 준비되면 출발한다.
- 위치 재설정은 **차가 멈춰 있을 때만** 받는다. 주행 중에는 먼저 `stop`.
- 종료는 **Ctrl+C 한 번**(정지 명령을 보낸 뒤 끝난다).
- 모르는 입력은 무시하고 한 줄로 알려 준다. `/race/go`·`/race/estop`·`/race/repose` 토픽도 그대로 받는다.

## 본선 — PRO 두 대의 맵 준비

8강부터 본선은 **20랩**이다. 주행 launch 는 랩 수를 계속 표시하며 자동으로 랩 제한을 걸지 않는다.
20랩 종료 시 콘솔에서 `stop` 을 친다.

본선에서는 PRO 두 대를 번갈아 쓰므로, 매핑 세션에서 두 대 모두 맵을 준비한다.
Wi-Fi 에서 scp 가 막혀 있으므로 다음 두 방법 중 하나를 쓴다.

- **USB 로 공유:** 첫 PRO 에서 매핑과 전역 경로 계산이 끝난 뒤 `real/race/maps/$LIMO_EXAM_MAP` 을 폴더째 복사한다.
  두 번째 PRO 에서 코드 clone 을 마친 뒤 같은 위치에 붙여넣고 주행 launch 를 켠다.
  지도·경로·해시 파일을 함께 옮겨야 하며, 두 번째 차에서도 위치추정·지도 일치 게이트를 통과해야 출발한다.
- **두 대 모두 매핑:** 매핑 세션에서 첫 PRO 의 1~6단계를 마치고 맵 저장·경로 PASS 를 확인한다.
  이어 두 번째 PRO 에서도 1~6단계를 수행해 같은 트랙을 직접 매핑하고 경로 PASS 를 확인한다.
  각 차의 맵은 그 차에 그대로 두고, 본선에서는 각자 7단계를 실행한다.

USB 명령은 **호스트 터미널**에서 실행한다. 먼저 `export LIMO_EXAM_MAP=방금_저장한_폴더_이름`으로
이번 맵 이름을 지정한다. `<USB>`는 파일 관리자에 보이는 USB 이름으로 바꾼다.

첫 PRO → USB (복사, 한 줄):

```bash
timeout 60s cp -a -- "$HOME/Documents/limo-roboracer-final/real/race/maps/${LIMO_EXAM_MAP:?이번 맵 이름을 지정한다}" "/media/$USER/<USB>/"
```

USB → 두 번째 PRO (붙여넣기, 한 줄):

```bash
timeout 60s cp -a -- "/media/$USER/<USB>/${LIMO_EXAM_MAP:?이번 맵 이름을 지정한다}" ~/Documents/limo-roboracer-final/real/race/maps/
```

## 안 될 때

| 찍히는 것 | 뜻과 다음 행동 |
|---|---|
| `REFUSING TO START: 기종을 판별할 수 없다` | 보드를 못 읽었다. 같은 명령에 `--model PRO`(또는 `LIMO1`) |
| `bringup 을 시작하지 않는다 — 찾지 못한 구성` | 찍힌 `LIMO_DRIVER_LAUNCH`·`LIMO_LIDAR_LAUNCH`·`LIMO_EKF_PARAMS`·`LIMO_URDF` 로 경로를 직접 준다. EKF 는 `share/robot_localization/params/limo_ekf.yaml` |
| `control_mode=3` | 리모컨이 켜져 있다. 끄고 bringup 을 다시 띄운다 |
| `motion_mode=0` | Ackermann 모드가 아니다. 리모컨으로 바꾼다(소프트웨어로는 못 바꾼다) |
| `nothing subscribes to /cmd_vel` | bringup 이 안 떠 있다. PRO 는 중계 노드, LIMO1 은 `limo_base` 가 받아야 한다 |
| `WARNING the lidar does not match the ... profile` | 받은 차의 라이다가 기대값과 다르다. 기종을 확인하고 `NOTES.md` 에 적는다 |
| `the laser scan does not match the map` / `출발 준비 완료` 가 안 뜬다 | 차가 위치추정이 믿는 자리에 없다. RViz(`rviz2`, Fixed Frame `map`, `/map` 추가)에서 **2D Pose Estimate** 로 차가 있는 자리를 찍거나, 차를 출발 표시에 맞추고 `pose`. 최대 180 s 기다린다 |
| `맵이 없다 / 전역 경로가 없다` | 매핑을 먼저 한다 |
| `위치추정 실패: more than one map -> odom publisher` | 이전 AMCL 이 남아 있다. `ps -eo pid,args \| grep amcl` 로 PID 를 찾아 `kill -TERM`, 같은 명령을 다시 |
| `holding, stop reasons: blocked` | 플래너가 후보를 못 찾았다. 횡방향 여유가 없다는 뜻이다(`NOTES.md` 9절) |
| `plan_stale` 반복 | CPU 가 모자란다. `speed_cap:=0.5` 로 낮추고 `NOTES.md` 5절의 C++ 정렬을 켠다 |
| `맵을 다른 로봇으로` | `real/race/maps/$LIMO_EXAM_MAP/` **폴더째로** USB 로 옮긴다(경로에 지도 해시가 들어 있어 따로 옮기면 거부된다) |

## 이번 현장 브랜치의 검증 범위

일반 매핑과 path_only launch는 ROS 컨테이너에서 action 구성과 새 map_name 전달을 검사했다.
실제 라이다 수신·Cartographer 매핑·실차 주행은 현장에서 확인한다.
이번 현장 준비에서는 기존 맵·기존 경로를 불러오거나 전체 주행 시뮬을 재실행하지 않았다.
`real-final-6` 정식 태그는 현장 검증 뒤에 만든다.
단위·검사 스위트: `bash real/race/tools/run_checks.sh`.
