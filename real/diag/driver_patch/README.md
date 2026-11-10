# 실차 드라이버 정지 명령 보완 패치 — 미적용

이 패치는 외부 `minho0/limo_basic`용이다. 현재 로봇·호스트의 드라이버에는 적용하지 않았다.
시험 중인 Gazebo 고정 소스와 설치 디렉토리도 바꾸지 않았다.

기준: [minho0/limo_basic, e6b9adf의 드라이버](https://github.com/minho0/limo_basic/blob/e6b9adf87b868655089f5916e0fd7f83b77aa43e/limo_ros2/limo_base/src/limo_driver.cpp).
원본·수정 소스와 패치의 SHA256은 `SOURCE.json`에 있다.

원본의 Ackermann 변환은 `(linear.x, angular.z)=(0,0)`을 나누어 NaN을 만들고,
직렬화에서 이를 `int16_t`로 변환한다. 장치 없는 GCC sanitizer 실행에서 정의되지 않은
변환 오류가 재현됐다. Gazebo의 adapter는 이 경로를 쓰지 않아 기존 주행 시험으로 찾을 수 없다.
이 사실만으로 실제 차량이 가속한다고 단정하지는 않는다. 정지 프레임의 조향 값이 정의되지 않는 결함이다.

패치는 다음을 보완한다.

- 0에 가까운 속도는 모든 출력이 0인 정지 프레임으로 보낸다.
- 직진 yaw rate 0은 나눗셈 없이 처리한다.
- 비정상 Twist 값, NaN/inf 또는 int16 직렬화 범위 밖의 값은 전체 정지로 처리한다.
- 정상 선회 계산과 내륜 제한, `angular.z = v * curvature`의 전후진 부호는 유지한다.

`../check_driver_contract.py`는 제공한 소스에서 명령 콜백·조향 변환·직렬화 함수를
직접 추출하고 실제 헤더의 기하/보정 상수(조향 보정 2.47 포함)를 읽어,
가짜 직렬 출력으로 C++ 빌드한다. ROS 노드와 장치를 실행하지 않는다.
개발 검증에만 g++가 필요하며 주행 Python 의존성은 늘어나지 않는다.

```bash
python3 real/diag/check_driver_contract.py \
  --source <limo_driver.cpp> --header <matching-limo_driver.h> \
  --outdir <new-evidence-directory>
```

원본 10/21 통과, 수정본 21/21 통과. 정지/음의 0/극소 속도, 직진, 전후진 양방향
선회와 조향 제한, 비정상 입력, 직렬화 범위를 확인했다. 근거는 `VALIDATION.json`과
`logs/tmp/preflight_driver_contract/`이다. 임시 원본 복사본에 패치가 깨끗이 적용되고
검사한 수정 소스와 동일해지는 것도 확인했다.

적용 단계는 실차 호스트의 정확한 소스 버전 확인 후 진행해야 한다. 외부 저장소의
루트에서 `git apply --check <이 디렉토리의 limo_driver_safety.patch>`로 적용 가능 여부를
먼저 확인할 수 있다. 그 확인은 변경하지 않는다. 다른 버전에 강제로 적용하지 않는다.
실제 호스트 적용·bringup 교체는 수행하지 않았다. 별도 임시 checkout과 build/install 경로에서
ROS2 Humble의 전체 `limo_base` 패키지 빌드도 성공했다(x86_64, 13.6 s). 빌드한
드라이버 실행 파일은 실행하지 않았다. Jetson ARM 빌드와 장치 동작은 별도 확인 대상이다.

이 검증은 Jetson의 실제 설치본, 직렬 장치 통신 또는 펌웨어의 명령 단절 정지를
증명하지 않는다. 실차 전 실제 설치본의 정지 프레임, 바퀴를 띄운 전후진 조향, 명령
중단 시 펌웨어 정지는 따로 확인해야 한다. Python 노드의 SIGTERM 정상 종료 검사로
SIGKILL·호스트 정지·케이블 단절까지 보장하지 않는다.
