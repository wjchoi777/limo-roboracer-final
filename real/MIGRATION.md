# 저장소 이전 — midterm → final (2026-11-15)

기말용 저장소를 `wjchoi777/limo-roboracer-final` 로 확정하고, 그동안
`wjchoi777/limo-roboracer-midterm` 에서 작업한 real-v3 계보를 그대로 옮겼다.
final 에 원래 있던 내용(real-v1 스냅샷)은 사용자가 폐기하기로 결정했고, 지우지 않고 태그로 보존했다.

## 1. 백업 태그

| 항목 | 값 |
|---|---|
| 태그 | `backup-before-migration` (annotated) |
| 가리키는 커밋 | `ccc994d` — `final: initialize exam repository from verified real-v1 snapshot` |
| 의미 | 교체 직전 final 의 `main` HEAD. 이 태그만 있으면 이전 내용을 전부 복원할 수 있다 |
| 복원 | `git fetch origin refs/tags/backup-before-migration && git checkout backup-before-migration` |

final 의 기존 `real-v1` 브랜치·태그(둘 다 `ccc994d`)는 건드리지 않았다.

## 2. 옮긴 브랜치

| 브랜치 | 커밋 | 비고 |
|---|---|---|
| `main` | `7667b24` | **force push 로 교체.** `real: light-stage verification on real-v3, no code changes` — real-v3 태그(`8d12b98`)의 자식이며 경량화 단계 검증 결과까지 포함된 real-v3 계보 최신 커밋 |
| `real-v2-work` | `cb5b75c` | real-v2.4 작업 브랜치 |
| `planner-v1` | `3c8b49d` | Frenet 플래너 작업 브랜치 |
| `dyn-v1` | `7667b24` | 동적 장애물 작업 브랜치, main 과 같은 커밋 |

force push 는 이 한 번(final 의 `main` 교체)만 했다. 이후 어떤 브랜치에도 force push 하지 않는다.

## 3. 옮긴 태그

`real-v1` 이후의 실차 태그 전부를 push 했다.

| 태그 | 커밋 |
|---|---|
| `real-v2` | `a852416` |
| `real-v2.1` | `65dd40f` |
| `real-v2.2` | `2b574bb` |
| `real-v2.3` | `31e2254` |
| `real-v2.4` | `cb5b75c` |
| `real-v3` | `8d12b98` |
| `planner-v1-candidate` | `18c8df0` |
| `planner-v1.1-candidate` | `dea3363` |
| `dyn-v1` | `705636a` |
| `real-v3-final` | 이전 커밋(문서 주소 수정 포함) |
| `real-v3.1` | 주행 모드 통합 + 경량화 기본값(`real/FINAL_REPORT.md` 8절) |

옮기지 않은 태그: `real-v1`, `midterm-final`, `sim-v1`, `sim-v2`, `sim-v3-candidate`, `sim-v4-candidate`.
`real-v1` 은 final 에 같은 이름의 태그가 이미 있어서(다른 커밋) 덮지 않았고, 나머지는 시뮬·중간시험 기록이라 midterm 에 남겼다.

## 4. 바뀐 주소

| 항목 | 이전 | 지금 |
|---|---|---|
| 작업 저장소 원격 `origin` | midterm | `https://github.com/wjchoi777/limo-roboracer-final.git` |
| 원격 `midterm` | (없음) | `https://github.com/wjchoi777/limo-roboracer-midterm.git` — 읽기 전용으로만 둔다, 이후 push 금지 |
| 로봇 clone 주소 | `.../limo-roboracer-midterm.git` | `.../limo-roboracer-final.git` |
| 로봇 clone 태그 | `real-v3` | `real-v3.1`(이전 직후는 `real-v3-final`) |
| 로봇 clone 디렉터리 | `~/Documents/limo-roboracer-midterm` | `~/Documents/limo-roboracer-final` |
| 로그 브랜치 | midterm `robot-logs` | final `robot-logs` (`push_robot_logs.sh` 기본 원격 `origin`) |

수정한 문서·스크립트: `README.md`, `real/REAL_RUNBOOK.md`, `real/STATE_REVIEW.md`,
`real/race/README.md`, `real/diag/README.md`, `real/race/tools/push_robot_logs.sh`.

`real/race/REAL_V1.md` 의 clone 주소는 일부러 midterm 으로 남겼다. 그 문서는 `real-v1` 태그 시점의
기록이고, 그 내용의 태그는 midterm 에만 있다(final 의 `real-v1` 태그는 다른 커밋을 가리킨다).

## 5. 로봇에서 쓰는 명령

```bash
GIT_TERMINAL_PROMPT=0 git clone --branch real-v3.1 --single-branch \
  "https://wjchoi777:${GITHUB_PAT}@github.com/wjchoi777/limo-roboracer-final.git" limo-roboracer-final
cd "$HOME/Documents/limo-roboracer-final"
git remote set-url origin https://github.com/wjchoi777/limo-roboracer-final.git
```
