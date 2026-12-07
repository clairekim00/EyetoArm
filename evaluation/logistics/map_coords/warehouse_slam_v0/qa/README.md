# 9 × 9 m 물류창고 SLAM 후보 검사 (읽기 전용)

`check_warehouse_map.py`는 후보 지도(.yaml/.pgm)를 읽기만 하고 고치지 않습니다. 기존 PGM을 억지로 맞추거나 SLAM 결과를 덮어쓰지 않습니다.
`--json`을 주면 그 경로 하나만 씁니다.

- 대상 월드: `simulation/rack_preview/worlds/sort_warehouse_racks.sdf`. 지도용 사본 `run01/sort_warehouse_racks_mapping.sdf`는 Sensors 시스템만 더한 판으로 보고 형상은 같다고 가정합니다. tester가 diff로 확인해야 합니다.
- 다시 쓰는 코드: `scripts/d_map_warehouse.py`의 `read_map`, `face_estimate`, `map_lidar_z`, `MIN_LINES/MIN_RATIO`(설계 §5.4 「지도 = 월드」 방법)와 `scripts/b_layout_clearance.py`의 `Slicer`

## 명령 (저장소 루트에서)

```bash
# 1) 월드 면 값 표가 지금 월드 단면(라이다 0.04·0.06 m, visual)과 같은지 확인. 지도는 필요 없음
.venv/bin/python evaluation/logistics/map_coords/warehouse_slam_v0/qa/check_warehouse_map.py faces        # RESULT OK, rc 0
# 2) 검사기 자체 시험(합성 지도, 임시 폴더만 씀)
.venv/bin/python -m pytest -q -p no:cacheprovider evaluation/logistics/map_coords/warehouse_slam_v0/qa/test_check_warehouse_map.py   # 5 passed
# 3) 후보 판정. 예: run01 결과
.venv/bin/python evaluation/logistics/map_coords/warehouse_slam_v0/qa/check_warehouse_map.py check \
    --map evaluation/logistics/map_coords/warehouse_slam_v0/run01/map/sort_warehouse_racks_slam_v0.yaml \
    --json /tmp/<작업폴더>/wh_check.json
```

종료 코드: 0 = PASS, 1 = FAIL, 2 = NOT_JUDGED(지도 머리의 `lidar_z`가 0.04·0.06이 아님).

## 기준

| | 항목 | 기준 | 근거 |
|---|---|---|---|
| A | 해상도 | 0.025 m (`--res`로 바꿀 수 있음) | D 지도 v1과 같음 |
| A | 범위 | 지도가 방 안쪽 world x −6.975~2.025, y −4.5~4.5 바깥으로 0.10 m까지 덮음 | |
| A | 크기·원점 | 기록만. 원점은 B 모서리 판정으로 간접 확인 | §5.3 map 숫자 = world 숫자 |
| A | 라이다 높이 | 머리 주석 `lidar_z`. 없으면 저장소 로봇 값으로 판정하고 WARN | A 확정 전(0.04 모델 / 0.06 가안) |
| B | 지도 = 월드 | 아래 모서리 6곳 각각 거리 ≤ 0.03 m | 설계 §5.4 |
| C | 자유/미관측 | 기록만. 바닥 unknown > 10 %이거나 occupied > 2 %이면 WARN | 설계에 기준 없음 |
| D | 랙 기둥 | 기둥 18개(0.07 m 각) 모두 점유로 보여야 PASS | |
| D | 랙 하부 | 랙 바닥 안 free 비율을 기록하고 keepout 필요 WARN을 항상 출력 | 빔 z ≥ 0.10은 2D 라이다에 안 보임 |

B 모서리와 월드 면 값은 visual 단면입니다. gpu_lidar는 visual을 봅니다. `faces`로 다시 잰 값과 0.004 m 안에서 같습니다.

| 면 | 값 (world) | 메모 |
|---|---|---|
| 뒤벽 | x −6.967 | 충돌 면 −6.975에서 노란 걸레받이 0.008만큼 안쪽 |
| 앞벽 | x 2.017 | 벨트(y ±3.0) 너머 두 토막만 읽음 |
| 왼쪽 벽 | y 4.492 | 충전 하우징 앞 구간은 뺌 |
| 오른쪽 벽 | y −4.492 | 셔터 구간 x −6.83~−4.47은 뺌 |
| 벨트 받침 로봇 쪽 | x 0.42 | 셀 파레트 구간 ±0.26~0.74는 뺌 |
| 벨트 상류 끝 | y −2.9925 (0.04 m) / −3.0025 (0.06 m) | 끝 가로대 높이별 |
| 충전 하우징 앞면 | y 3.926 (0.04 m) / 3.925 (0.06 m) | y만 판정 |

모서리 6곳: 벽 4곳(뒤·왼, 뒤·오, 앞·왼, 앞·오), 벨트 받침 상류 끝 로봇 쪽(x 0.42, y −3.0), 충전 하우징 앞면(y만).

## 읽는 법·주의

- PASS는 「지도 = 월드」만 뜻합니다. 다음 세 가지는 이 검사가 보지 않습니다.
  - 다시 불러오기: `d_map_warehouse.py reload`로 따로 확인합니다.
  - AMCL 위치 정확도
  - 랙 하부 통과 금지
- 랙 바닥 안이 free로 나오는 것은 2D 라이다 지도로는 정상입니다. 지나갈 수 있다는 뜻이 아닙니다. 운용 전에 랙 keepout 마스크가 필요합니다.
- 판정 대상 높이가 바뀌면(A 확정) `faces`로 그 높이를 재서 `FACES_BY_Z`에 넣어야 합니다. 넣기 전에는 NOT_JUDGED가 나옵니다.
- 합성 시험에서 벽 모서리 거리가 0.029 m로 기준에 가깝습니다. 칸 가운데로 읽는 방법(셀 0.025 m) 때문이며, 원래 D 검사도 같습니다. 실제 지도에서도 칸 양자화로 최대 약 0.018 m가 더해질 수 있습니다.
