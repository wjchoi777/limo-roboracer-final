# 세션 3 진행 — 2026-11-16 (아침)

기준 `real-v3.2`(브랜치 `simple-ops-v1`)·`complete/`·`local-backup-1105`·기존 태그는 **건드리지 않는다.**
이 문서와 세션 작업물은 브랜치 `session3-v1`(= `stuck-v1` 위) 에 쌓는다. force push 없음.

## 작업 계획과 상태

| 작업 | 내용 | 상태 |
|---|---|---|
| 1 | `real-v3.2` 대 `stuck-v1` 정적 20종 **직렬** A/B 각 1회 | 진행 중 |
| 2 | 지연 대응(`lookahead_gain`)을 `robot.yaml` 옵션으로, 지연 측정 도구 확인 | 대기 |
| 3 | `real/FIRST_DRIVE_CHECKS.md` (실차 1회차 점검) | 대기 |
| 4 | `ScanAligner.align` C++ 보험 (시간 남으면) | 대기 |

## 1. 정적 20종 직렬 A/B

밤사이 보고(`real/MORNING_REPORT_1116.md` 4절)가 남긴 질문은 하나다:
정적 20종을 **양쪽 다 직렬로** 돌리면 `stuck-v1` 이 `real-v3.2` 를 이기는가.
병렬 3슬롯은 정적 world 에서 `plan_age_max` 를 0.42~0.97 s 로 올려 결과를 오염시키므로 쓸 수 없다.

명령(`real/MORNING_REPORT_1116.md` 5절 그대로, `batch_run.py` 는 두 브랜치에서 동일 파일이다):

```
python3 real/race/sim_worlds/batch_run.py --index real/race/sim_worlds/generated_q2/index.json \
  --mode unified --laps 3 --stall-timeout 8 --duration 420 --tag-prefix <s1_st|v32_st> \
  --path-npz logs/tmp/preflight_heading_20261110_1601/artifacts/path.npz
```

결과는 측정이 끝나는 대로 이 절에 채운다.
