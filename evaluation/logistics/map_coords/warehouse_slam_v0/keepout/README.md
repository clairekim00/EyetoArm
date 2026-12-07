# 창고 랙 진입금지 마스크 후보 v0 (운영 Nav2 미연결, SLAM 지도 아님)

라이다 높이 0.04 m에서는 랙 기둥(0.07 m)만 보입니다. 그래서 SLAM이나 격자 지도에서 랙 바닥 안이 free로 나옵니다. 이 마스크는 랙 3개의 외곽 0.70 × 4.00 m 전체를 keepout으로 막습니다.

## 파일

- `rack_keepout_v0.pgm` / `.yaml`
  - 값 0 = keepout, 254 = free
  - trinary, negate 0
  - 243(책상 데모 escape override)은 쓰지 않음
- `rack_keepout.py`: 재현 스크립트
  - `build`: 파일을 만들고 바로 검사
  - `check`: 다시 만든 것과 같은지 보고 시험 목록을 돌린 뒤 `check_result.json`에 씀
- `check_result.json`: 검사 결과(시험 66개와 집계)
- `overlay_odomgrid_preview.png`: run02 odom 격자 지도 위에 마스크를 겹친 그림(빨강 = keepout, 진한 빨강 = 그 안의 기둥)

## 입력과 규칙

- 외곽은 월드 `simulation/rack_preview/worlds/sort_warehouse_racks.sdf`의 `rack_left / rack_center / rack_right` 각 `c_underside_block` 충돌 상자(0.70 × 4.00)에서 읽습니다.
  - 모델, 링크, 충돌의 자세를 합쳐 계산합니다.
  - 자세 합성, 칸 규칙, PGM 읽기는 `scripts/d_classroom_desk_keepout.py` 것을 그대로 씁니다.
- 격자는 `run02/attempts/a01/odomgrid/warehouse_run02_odomgrid.yaml`과 같습니다: 0.025 m, origin (−7.475, −5.0, 0), 400 × 400. 기준이 바뀌면 멈춥니다.
- 랙 world 외곽은 셋 다 x −5.475 ~ −1.475이고, y는 다음과 같습니다:

  | 랙 | y 범위 |
  |---|---|
  | rack_left | 1.65 ~ 2.35 |
  | rack_center | −0.35 ~ 0.35 |
  | rack_right | −2.35 ~ −1.65 |

- 네 변이 모두 칸 경계 위에 놓입니다. 그래서 「칸 가운데가 안쪽」 규칙과 「경계에 걸친 한 칸까지 포함」 규칙이 같은 칸을 줍니다(검사로 확인).
  - 월드 yaw −1.570796(−π/2를 반올림한 값) 때문에 생기는 8e-7 m 어긋남은 허용치 1e-4 m 안입니다.
- 여유(padding)는 더하지 않았습니다. 로봇 크기 여유는 Nav2 inflation이 맡습니다.

## 검사 결과 (`python3 rack_keepout.py check` → RESULT OK)

- keepout 칸은 13 440개입니다. 랙 하나가 28 × 160칸이므로 3 × 28 × 160과 같습니다. 값은 {0, 254}뿐입니다.
- 시험 66/66 OK:
  - 랙 3개 각각: 가운데와 네 모서리 안쪽 칸이 keepout이고, 네 변의 한 칸 밖은 free
  - 안쪽 2통로(y ±1.0, x 5곳), 바깥 통로(y ±3.30, x 3곳), 뒤 통로 x −6.15와 랙 앞 띠 x −0.8(y 5곳)이 free
  - run02 경로 node와 Goal 후보 13개(START, F_L, F_WL, B_WL, B_L, B_R, B_WR, F_WR, E_R, BB_R, BB_M, BB_L, X_L)가 free
- run02 경로 두 변형을 0.05 m 간격으로 따라가면, keepout까지 가장 가까운 거리는 0.645 m입니다(안쪽 통로 y 1.0). 로봇 외접 반지름 0.265 m보다 큽니다.
- run02 odom 격자 지도와 비교:
  - 랙 외곽 안의 점유 칸(기둥) 272개가 모두 마스크 안에 있습니다(밖 0).
  - 마스크가 덮는 odom 칸 13 168개는 모두 free였던 칸입니다. 2D 지도가 랙 바닥을 free로 본 바로 그 칸입니다. unknown 칸은 0개입니다.
- SLAM 원본 지도(`run02/attempts/a01/map/`)와 odom 격자 지도는 읽기만 했고 바꾸지 않았습니다.
