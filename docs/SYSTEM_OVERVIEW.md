# 시스템 구조

## 전체 흐름

```
[Q1 준비]
  teleop 주행  ──┬─> Cartographer ──> maps/track_newmap.{pgm,yaml}
                 └─> /odom 기록   ──> complete/lap_odom.npy
                                          │
                        precompute_path.py │  (후보 3개 병렬, 실패 시 2차 4개)
                                          ▼
                              complete/global_path.npz
[Q1 주행]  race_node.py ──> Pure Pursuit ──> /cmd_vel
[Q2 주행]  같은 global_path.npz + /scan 장애물 검출 ──> 로컬 오프셋 회피
```

Q2 에서는 **매핑도 경로 생성도 하지 않습니다.** Q1 에서 만든 글로벌 패스를 그대로 쓰고,
장애물은 라이다로만 찾아 로컬 패스를 좌우로 밀어 피합니다.

## 1. 매핑 — `complete/mapping.py`

한 줄로 세 가지를 합니다.

| 역할 | 내용 |
|---|---|
| Cartographer 2개 기동 | `cartographer_node` + `cartographer_occupancy_grid_node`, 설정은 `mapping_config/limo_2d.lua` |
| 주행 궤적 기록 | `/odom` 을 5 cm 간격으로 받아 `complete/lap_odom.npy` 에 저장 |
| Ctrl+C 시 마무리 | 궤적 저장 → `map_saver_cli` 로 맵 저장 → `precompute_path.py` 자동 실행 |

Cartographer 는 맵 원점을 **매핑 시작 시점의 base_link 위치**에 둡니다. 기본 스폰이
`y=1.0` 이라 맵은 world 좌표와 약 1 m 어긋나는데, 경로 생성 쪽에서 자동 보정합니다.

## 2. 경로 생성 — `complete/precompute_path.py` + `race_node.build_global_path()`

```
맵 로드 → world 벽과 상호상관으로 정렬 → 벽 박스를 맵에 합성
   → 주행 궤적을 시드로 사용 → 후보 3개 병렬 생성 → 점수로 자동 선택 → PASS/RETRY
```

**시드**: 매핑 때 기록한 주행 궤적입니다. 과거에 쓰던 방사형 중심선 스캔은 이 트랙
(길쭉한 M자 루프)에서 맵이 조금만 달라지면 엉켜서 버렸습니다.
궤적이 없거나 트랙 밖이면 ridge following → 방사형 스캔 순으로 자동 폴백합니다.

**맵 정렬**: 맵 점유 격자와 world 벽 박스를 상호상관해 오프셋을 찾아 맵 원점을 보정합니다.
보정하지 않으면 벽이 맵 자유공간을 깎아내 통로가 거의 사라집니다
(실측: 보정 전 통로폭 0.05~0.82 m, 보정 후 1.43~1.55 m, 실제 트랙 1.9 m).
기대값(스폰 기준 (0, +1.0) m)에서 0.3 m 이상 벗어나면 경고를 띄웁니다.

**후보 선택**: 시드 평활화 창과 재중심화 횟수를 바꾼 3가지를 `multiprocessing` 으로
동시에 만들고, 판정 기준을 통과한 것 중 차체 여유 → 곡률 → 랩타임 순으로 고릅니다.
같은 트랙·같은 코드인데도 매핑 회차마다 최적화가 다른 국소해로 수렴하기 때문에 둡니다.
전부 실패하면 2차 묶음을 자동으로 더 돌립니다.

**레이스라인 최적화**: 중심선에서 시작해 3000회 반복으로 매끄럽게 펴되,
world 벽에서 `race_margin` 만큼 떨어지도록 유지합니다. 마지막에 곡률 상한을 적용해
조향 한계를 넘는 꺾임을 국소적으로 폅니다.

**속도 프로파일**: 곡률·횡가속·요레이트 한계로 점별 속도를 정하고 전후로 전파합니다.

## 3. 주행 — `complete/race_node.py`

Pure Pursuit 입니다. 전방주시거리 `lookahead_base + lookahead_gain × 속도` 로 목표점을
잡고 곡률을 구한 뒤, 조향각으로 바꿔 변화율 제한을 걸고 `/cmd_vel` 로 보냅니다.

`/cmd_vel` 은 교수님이 주신 `ackermann_twist_adapter` 가 받아 조향각으로 변환해
`/ackermann_controller/cmd_vel` 로 넘깁니다. 어댑터는 수정하지 않았습니다.

## 4. 장애물 회피 (Q2) — 라이다만 사용

```
/scan → 벽에서 떨어진 점만 장애물로 분류 → 경로 옆 가로 위치(lat) 계산
      → 막힌 구간 찾기 → 좌/우 통과 여유 비교 → 오프셋 결정 → 로컬 패스 발행
```

- **장애물 판정**: 맵 벽에서 `wall_ignore` 이상 떨어진 라이다 점만 장애물로 봅니다.
  경로에서 `need + obs_detect_pad` 안에 들어오면 회피 대상입니다.
- **적응형 여유**: 통로가 넓으면 `obs_margin` 을 최대 `obs_margin_max` 까지 키우고,
  양쪽 여유가 `obs_margin_reserve` 미만이면 틈의 기하학적 중앙을 지나갑니다.
- **좌우 선택**: 양쪽 가능하면 여유가 큰 쪽, 직전 방향이 있으면 그쪽을 유지합니다
  (히스테리시스가 없으면 방향이 뒤집혀 불안정해집니다).
- **램프**: 장애물 앞뒤로 코사인 형태로 오프셋을 올렸다 내립니다.

로컬 오프셋은 글로벌 패스를 **대체하지 않고 덧씌웁니다.** 회피가 끝나면 원래 경로로
돌아옵니다. Gap Follower 단독 주행이 아닙니다.

## world 파일 사용 범위

| 파일 | world 읽기 | 경로 |
|---|---|---|
| `mapping.py` | 읽지 않음 | — |
| `precompute_path.py` | 1개 | `src/limo_ros2/limo_car/worlds/roboracer/ifac_roboracer.world` |
| `race_node.py` | 1개 (경로 재계산 시에만) | 위와 동일 |

**Q1 원본 world 의 벽 박스 266개만** 파싱합니다. 트랙 벽은 시험 전부터 공개된
고정 지형이고, 조교 답변상 사용이 허용된 범위입니다.

**Q2 world 는 어떤 코드도 읽지 않습니다.** `worlds_q2/` 경로나 장애물 좌표가
코드·파라미터 어디에도 없습니다. Q2 world 는 `ros2 launch` 인자로 Gazebo 에만 전달되고,
장애물 정보는 전적으로 `/scan` 라이다로만 들어옵니다.

정상 주행에서는 `race_node.py` 가 world 파일을 아예 열지 않습니다
(`global_path.npz` 를 읽고 끝납니다). npz 가 없거나 깨졌을 때만 재계산하며 읽습니다.

## 최종 파라미터

전부 코드 기본값입니다. 시험장에서 옵션을 붙일 필요가 없습니다.

### 경로 생성

| 파라미터 | 값 | 역할 |
|---|---|---|
| `seed_mode` | `odom` | 매핑 주행 궤적을 시드로 사용 |
| `candidates` | `15:2,0:2,25:3` | 1차 후보 (평활화창:재중심화횟수) |
| `candidates2` | `10:2,20:2,30:3,5:1` | 1차 전멸 시 자동 2차 후보 |
| `map_align` | 1 | 맵을 world 좌표로 보정 |
| `race_margin` | 0.36 | 레이스라인이 벽에서 유지하려는 거리 |
| `kappa_cap` | 자동 (1.40) | `min(tan(0.42)/0.24, a_lat/v²)` |
| `kappa_rounds` / `floor` / `allow` | 300 / 0.24 / 0.12 | 곡률 상한 반복과 여유 거래 폭 |
| `path_points` / `race_iters` | 800 / 3000 | 경로 점 수, 레이스라인 반복 |
| `parallel` | 1 | 후보 동시 계산 |

### 주행

| 파라미터 | 값 | 역할 |
|---|---|---|
| `max_speed` | 1.0 | 규정 상한, 변경 없음 |
| `a_lat_max` / `a_long_max` | 1.4 / 0.6 | 횡·종 가속 한계 |
| `lookahead_base` / `gain` | 0.20 / 0.3 | 전방주시거리 |
| `steer_rate_limit` | 1.0 | 조향 변화율 상한 |
| `max_steer` | 0.42 | 조향각 한계 (차량 사양) |

### 장애물 회피

| 파라미터 | 값 | 역할 |
|---|---|---|
| `obs_range` | 4.0 | 장애물 탐색 거리 |
| `obs_margin` / `_max` / `_reserve` | 0.20 / 0.28 / 0.05 | 적응형 측면 여유 |
| `obs_detect_pad` | 0.25 | 회피 대상 판정 여유 |
| `wall_margin` | 0.05 | 회피 시 벽에서 남길 거리 |
| `ramp_in` / `ramp_out` | 2.5 / 1.5 | 오프셋 진입·복귀 거리 |
| `obs_memory` / `obs_min_hits` | 3.0 / 2 | 장애물 점 유지 시간, 최소 검출 수 |

### 무동작 파라미터 (실험 후 기각, 기본값 0)

`narrow_gap_pad`, `narrow_speed`, `ramp_in_narrow`, `obs_hold`, `tight_slack`,
`avoid_slack`, `clear_floor`, `center_weight` — 각각 시도했으나 다른 월드를
나빠지게 해서 껐습니다. 근거는 RESULTS_AND_RISKS.md 참고.
