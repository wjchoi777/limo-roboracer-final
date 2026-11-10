# limo-roboracer-final

AgileX LIMO PRO / ROS2 Humble / Docker 기말 실차 시험용 저장소.
중간고사 저장소와 별도로 만들었으며, 선정한 **16:01 고정본**의 주행 코드를 보존한다.

**실차 절차와 실행 명령은 [REAL_V1.md](real/race/REAL_V1.md)를 따른다.**
기존 `complete/` 및 `docs/`의 중간고사 기록은 이력 참고용이다.
현재 실차 진입점은 `real/race/`, 진단은 `real/diag/`, 설정은 `real/config/`다.

## 받기

```bash
cd "$HOME/Documents"
git clone --branch real-v1 --single-branch https://github.com/wjchoi777/limo-roboracer-final.git
cd limo-roboracer-final
git checkout real-v1
```

비공개 저장소이므로 로봇의 GitHub 인증을 먼저 준비한다.
이후 컨테이너·센서·진단·맵·주행 명령은 REAL_V1.md에 한 줄씩 정리돼 있다.
실차에서 예전 시뮬 맵/경로를 사용하지 않고 새로 만든다.

## 소스 식별

- 원본 저장소: `wjchoi777/limo-roboracer-midterm`.
- 원본 커밋: `e8f65cc261d5023ddf293caac693901e604a4ef6` (`real-v1`).
- 선정 소스: `preflight_heading_20261110_1601`.
- 새 저장소는 원본 트리를 복사한 독립 이력이다. 최초 `main`과 `real-v1` 브랜치,
  `real-v1` 태그는 같은 기말 기준 커밋을 가리킨다.
- 원본 관리69개·런타임67개 파일의 해시를 각각 대조했다. 주행 코드와 설정은 변경하지
  않았으며, 이 저장소를 위한 최상위 안내와 clone 경로만 문서에서 정리했다.
- [출처](real/race/FINAL_SOURCE.json), [검증 자료](real/race/release/real-v1/VERIFICATION.json),
  [관리 파일 해시](real/race/release/real-v1/MANAGED_SHA256.json),
  [런타임 해시](real/race/release/real-v1/RUNTIME_SHA256.json).

## 첫날 2시간

| 단계 | 구분 | 작업 |
|---|---|---|
| 1 | 필수 | 버전 확인, 바퀴를 띄워 (0,0) 명령 시 실제 정지 확인 |
| 2 | 필수 | 센서·TF·Ackermann 모드·컨테이너 통신 확인 |
| 3 | 필수 | 차체/조향 외곽·라이다 위치·속도/곡률·제동거리 실측 |
| 4 | 필수 | 실차 맵과 시작 자세 저장, 여유가 있으면 경로/AMCL까지 |
| 5 | 선택 | 앞 단계 통과 후 .2m/s·20초 자율 확인, 이후 시간이 있으면 한 바퀴 |

첫 주행 설정은 `real/config/first_drive_PRO.yaml`이다. 모든 모드 .2m/s, 후진 off.
랩 수와 랩타임은 **외부 관찰자·스톱워치/영상 타이머를 병행**한다.

## 공용 드라이버

**수업용 공용 드라이버이므로 적용하지 않음. 실차에서 바퀴 띄우고 (0,0) 명령 시 정지 여부만 확인**

`driver_stop_kit`는 보존 자료다. 공용 드라이버에 patch/build/install하지 않는다.
[운영 방침](driver_stop_kit/README.md)을 따른다.

## 측정 범위

선정 소스의 Gazebo 결과: Q1 3바퀴130.98초, 정적006/007 및 follow는 독립3바퀴·
장애물 물리무접촉으로 통과했다. 정적008/012는 정체, cross/shuttle은 접촉으로 실패했다.
이 소스의 정적20종 전체는 미실행이다. 모든 장애물 조건의 합격본으로 표시하지 않는다.
성공/실패와 원리뷰1–16/K5 대조표는 REAL_V1.md 및 검증 자료에 함께 보존했다.
