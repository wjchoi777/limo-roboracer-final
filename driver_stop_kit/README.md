# driver_stop_kit — 공용 드라이버에 적용하지 않음

**수업용 공용 드라이버이므로 적용하지 않음. 실차에서 바퀴 띄우고 (0,0) 명령 시 정지 여부만 확인**

이 디렉터리는 외부 minho0/limo_basic용으로 준비했던 패치와 장치 없는 검증 자료를
보존한다. 이 브랜치의 드라이버 설치·수정·교체 지침이 아니다. patch, 빌드, 설치를
실차 공용 드라이버에 실행하지 않는다. 원본 진단 코드와 기존 패치는 변경하지 않았다.

실차에서 허용한 확인은 수업 담당자의 기존 bringup을 사용하고, 바퀴를 띄운 상태에서
/cmd_vel의 linear.x=0, angular.z=0 명령을 보냈을 때 실제로 멎는지 확인하는 것이다.
정지하지 않으면 바닥 주행을 진행하지 말고 수업 담당자에게 설치본 확인을 요청한다.
바퀴가 이미 멎어 있었다면 감속 정지를 확인한 것으로 기록하지 않는다.
이 확인은 명령 단절·SIGKILL·통신 장애 때의 자동 정지를 증명하지 않는다.

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.0}, angular: {z: 0.0}}'
```

위 명령은 실차에서 사람이 준비 후 실행할 안내이며 릴리스 준비 과정에서는 실행하지
않았다. 수업 담당자의 기존 조작 절차 외에 이 키트의 코드를 실차에 실행하지 않는다.

`driver_patch/SOURCE.json`, `VALIDATION.json`, `limo_driver_safety.patch` 및
`check_driver_contract.py`는 과거 장치 없는 연구/검증 자료다. x86 검사 통과가
Jetson 설치본이나 실제 구동 정지를 보증하지 않는다. SOURCE.json은 과거 소스 식별
자료이며, 현재 키트 전체 체크섬은
`real/race/release/real-v1/DRIVER_STOP_KIT_SHA256.json`을 따른다.

실차 작업의 최신 지침은 `real/race/REAL_V1.md`다. 기존
`real/diag/driver_patch/README.md`는 선정본69개 파일의 해시 보존을 위해 남긴 역사 기록이며,
그 안의 적용 설명보다 이 문서의 **공용 드라이버 미적용** 방침이 우선한다.
