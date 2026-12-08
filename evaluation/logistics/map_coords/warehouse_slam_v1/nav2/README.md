# 창고 v1 후보 배치·그래프와 격리 Nav2·AMCL 시험 (D, builder2, 2026-12-08)

**CANDIDATE. 운영 `config/logistics/*`, `config/nav2/*`는 바꾸지 않음. map_id `sort_warehouse_racks_v1`(운영 전환 금지).**

월드: `simulation/rack_preview/worlds/sort_warehouse_racks.sdf` (01daea0, 랙 하부 차단 포함, md5 `44de924e…`)

| 파일 | 내용 |
|---|---|
| `candidate_layout.yaml` | 자리·접근점·회전 지점과 근거. 형식은 `config/logistics/layout.yaml` v0와 같음 |
| `candidate_graph.yaml` | 방향 그래프(node 21, edge 40). `graph_tools check` 통과 |
| `candidate_docks.yaml` | B `docks.yaml` 형식 사본(격리 시험의 `docks:=`) |
| `wh_nav2_v1.py` | `check` 정적 검사 · `align` 지도·마스크 정렬 · `world` 시험 월드 사본 · `params` B params 사본+전역 KeepoutFilter · `gate` 시험 전 관문 · `goals` · `plan` 계획만 |
| `wh_geom.py` | 격자를 거치지 않는 정확한 2D 형상 검사(월드 충돌 다각형, 외곽 사각형, 선분 보간, 마스크 칸 가운데) |
| `wh_nav2_trial.py` | `trial` 주행과 원자료 기록 · `analyse` 원자료로 다시 계산 |
| `run_nav2_v1.sh` | 격리 시험 runner. 기본 dry-run, `--go`는 main 승인 뒤 |

## 1. 자리 (근거 구분)

| 자리 | pose (x, y, θ) | 근거 |
|---|---|---|
| CELL_1 / CELL_2 | (0.16, ∓0.50, ±π/2) | [월드 충돌] pallet_p1·p2 위치 = 지금 결정. θ는 [기존 계약] 벨트와 나란히 진입 |
| CELL_NUT | (0.55, 3.07), 운반 안 함 | [월드 충돌] bin_nut |
| CHARGER_1 = PARK | (−6.225, 3.60, +π/2) | [월드 충돌] charger_1 원점 = 바닥판 = 로봇이 서는 곳. 함체(모델 −x)가 world +y라 앞으로 진입하면 θ +π/2. 함체 가운데(y 4.015)는 시각 중심일 뿐 도킹 자세가 아님. 함체 앞면과 0.125 m |
| SHIP_1 / SHIP_2 | (−6.175 / −5.175, −3.65, −π/2) | [월드 표시] 매트 칸 U자 가운데(충돌 없는 바닥 표시). 매트 가운데(−5.65, −3.65)가 아님. 열린 쪽 +y에서 앞으로 진입 = [기존 계약] 출하 θ 0°(창고 좌표) |
| STORE_1/2 | 없음 | 미합의. 랙 하부는 차단돼 있어 랙 안은 도킹 자리가 될 수 없음 |

- **접근점 PRE_\***: 자리에서 진입 반대쪽으로 0.65 m, θ는 자리와 같음. [기존 계약] B `staging_x_offset −0.65`.
- **SHIP 접근**: 지금 판과 달리 두 칸이 x로 나란해서 접근점이 따로 있음. 그래서 `passes_slots`가 없고 「SHIP_2 먼저」 규칙도 필요 없음. **E 확인 필요.**

## 2. 회전 지점·통로 (`wh_nav2_v1.py check`, RESULT OK)

- **통로 고리**: TP_CELL_1 (0.16, −3.75) ─ AISLE_R_E (−0.60, −3.75) ─ AISLE_R_F (−0.60, −2.80) ─ TP_SHIP_2 (−5.175, −2.80) ─ TP_SHIP_1 (−6.175, −2.80) ─ AISLE_B_L (−6.225, 2.80) ─ AISLE_L_F (−0.60, 2.80) ─ AISLE_L_E (−0.60, 3.80) ─ TP_CELL_2 (0.16, 3.80)
- **TP_CELL_1·2 위치**: 벨트 받침 끝(±3.02)과 너트 상자 너머에서 여유가 가장 큰 점(0.725 / 0.675 m).
- **필요 여유** (중심에서 장애물까지, B `b_layout_clearance` 규칙): 직진 빈 0.165 / 든 0.255 m, 회전 빈 0.265 / 든 0.354 m, ±0.03 m는 경계.
- **회전 node**: 9개 모두 든 상태로 회전 OK. 가장 좁은 곳은 TP_SHIP_2 0.425 m(랙 오른쪽 면에서).
- **edge**: 모두 OK. 아래 KNOWN 4개는 지금 판과 같은 사정임.
  - CELL_k→PRE_CELL_k: 최소 지점이 자리 파레트 자체. 로봇이 파레트 아래로 들어가므로 정상.
  - PRE_CELL_k→TP_CELL_k: 든 상태 여유 0.225 m로 경계(벨트 받침 옆). `docking.yaml` `cell_lateral_limits COSTMAP_RAIL`과 같은 문제.
- **랙**: 하부 안에 있는 node나 이를 지나는 edge는 0개. 뒤 통로 폭은 1.50 m.
- **자리-월드 대조**: 7/7 일치. `docks` 사본도 layout과 같음.
- **TP_SHIP_1 ─ AISLE_B_L 기울기**: 0.05 m 비스듬함. 월드에서 충전소 원점 x(−6.225)와 SHIP_1 칸 x(−6.175)가 달라서 생김. 양 끝이 모두 회전 node라 규칙 위반 아님.
- **격자**: 충돌과 겉모양을 z 0.02·0.04·0.10·0.20·0.30으로 잘라 합침. 팔 받침은 월드 밖(launch가 원점에 생성)이라 반지름 0.0755 원판(main·builder3 값, ur_description base.stl, 시뮬 모델 기준)으로 둠.
- **검증 전용 경유점** (main 요청, 운영 그래프 밖, 목적지로 발표하지 않음):
  - 점: VX_IN_L_B/F (−6.15 ↔ −0.85, +1.00), VX_IN_R_B/F (같은 x, −1.00). 안쪽 통로 2개의 가운데.
  - 여유: 0.625 m 이상, 회전 0.775 m 이상.
  - 주행: 통로마다 들어갔다가 같은 길로 나옴. 벨트 앞 띠(팔 반경)는 지금 결정대로 좌우로 건너지 않음.

## 3. 격리 시험 (`run_nav2_v1.sh`)

```
N=evaluation/logistics/map_coords/warehouse_slam_v1/nav2
bash $N/run_nav2_v1.sh --map <…/map/sort_warehouse_racks_v1.yaml> --mask <keepout.yaml>         # dry-run
bash $N/run_nav2_v1.sh --map … --mask … --go [--domain 92] [--laps 1] [--settle 3]              # main 승인 뒤
```

**격리**:
- `ROS_DOMAIN_ID` 92와 LOCALHOST 디스커버리, `GZ_PARTITION wh_v1_nav2_<시각>`. 도메인이나 파티션이 이미 쓰이고 있으면 아무것도 죽이지 않고 멈춤.
- 이 스크립트가 `setsid`로 띄운 프로세스 그룹만 내림.
- 쓰는 곳은 `outputs/warehouse_slam_v1/nav2/runs/<시각>/`(gitignore)뿐.

**순서**:
1. `check`
2. 월드 사본: Sensors(ogre2) 추가, 월드 안 amr1 제거, 셀 파레트는 둠
3. B params 사본의 **전역 costmap에만** `KeepoutFilter`를 추가함. 지역 costmap은 B 원본 그대로이고 마스크를 복제하지 않음(B-17·A 확정 2026-12-07, B 협업 요청 542행, A 상세설계 130행). 필터 서버 3개는 `/amr1`로.
4. `sim_sort_cell.launch.py gui:=false` (팔 포함). 팔 제어기가 active가 된 뒤 로봇을 생성함.
5. 로봇 = **지도 기록과 같은 라이다 0.06 m 사본** (`record/robot/amr_lowdeck_lidar06`).
   - `d_map_odom_grid.spawn_wrapper_text`로 만든 amr_spawn 감싼 launch를 씀. record와 같은 방식이고 A 파일은 고치지 않음.
   - A 기본 0.04 로봇은 쓰지 않음.
6. `amr_nav2.launch.py spawn:=false start_world:=false map:= params_file:= docks:=candidate_docks.yaml`
   - 시작 자세 = AISLE_B_L(−6.225, 2.80, +π/2). 로봇 생성 자세와 AMCL 초기 자세가 같음(B launch 방식, 시작할 때 한 번뿐).
   - 목표나 지도에 정답을 넣지 않음.
   - B 인식기와 외곽 전환은 끔(주행·AMCL만 시험).
7. 실제 로드 기록: `loaded.txt`.
8. **gate**: 하나라도 FAIL이면 시험하지 않음.
   - 지도 lidar_z(pgm 주석)·map_id
   - Gazebo 스캔 world_pose z = 0.06 ± 0.005
   - TF base_link→lidar_link z
   - Nav2·필터 lifecycle active
   - 전역 `filters=[keepout_filter]`, 지역 filters 없음
   - `costmap_filter_info` 구독자는 전역뿐
   - `filter_mask_server`·`map_server`의 `yaml_filename`이 넘긴 파일과 같음
   - 전역 costmap에 실제 반영: 마스크 keepout 안쪽 칸(지도 free, 장애물에서 0.5 m 밖)이 모두 lethal이고 대조 free 칸은 lethal 0. 셀 파레트 자리가 마스크에 있으면 lethal.
   - 지역 costmap 창 안의 같은 종류 칸은 lethal 0.
9. `plan`: 그래프 edge(도킹·뒤로 제외)와 검증 쌍마다 `compute_path_to_pose`. 로봇은 움직이지 않음.
   - 기록: 경로 길이, 직선 대비 비율, 직선에서 벗어난 거리, 지난 통로, 바깥 우회 여부, keepout 칸 수, 경로 점 전부 → `plan.json`
   - 경로 외곽 검사: 중심만이 아니라 빈 외곽 0.40 × 0.30을 0.01 m·1°로 보간해 월드 충돌 다각형과 마스크 칸 가운데에 직접 대 봄.
10. `trial`: 목표 35개(후보 그래프 27 + 검증 전용 8) 순서로 `navigate_to_pose`. PRE_\*는 B 정밀 BT. 도착마다 정지 구간 `--settle` 초.
11. `analyse` (모든 지표를 계산한 뒤 `analyse.json`을 씀)

**원자료** (`trial/`, 가공 없음. tester가 다시 계산할 수 있게 그대로 둠):
- `raw_truth.csv`: Gazebo 정답 `dynamic_pose/info` amr1, 메시지 sim 시각
- `raw_tf.csv`: map→base_link, map→odom, 변환 stamp, 20 Hz
- `raw_amcl.csv`: 공분산 포함
- `raw_odom.csv`
- `plans.jsonl`: `/amr1/plan` 전부
- `events.jsonl`: 목표마다 node·kind·목표 자세·보낸/끝난 sim 시각·결과·error_code·정지 구간 시작/끝
- `manifest.json`: map_id, 지도·마스크·월드·params md5, git HEAD, 도메인, 파티션, 로봇, 시작 자세

**판정** (`analyse.json`):
- 접근점은 상태 SUCCEEDED이고, 정지 구간의 오차가 기준 안이어야 함.
  - TF − 정답: 같은 sim 시각으로 보간, 표본 시각 차 ≤ 0.06 s.
  - 마지막 AMCL − 정답: AMCL stamp 시각.
  - 둘 다 **≤ 0.03 m · 2°**.
- 모든 목표: 주행 구간이 지난 통로 순서, 직선과 비교한 바깥 우회 여부.
- 전체: 정답 외곽(0.40 × 0.30)이 월드 충돌 다각형과 겹치거나 외곽 안에 keepout 칸 가운데가 든 표본 0개(`wh_geom`, 두 번 양자화 없음). 기록된 `/plan`도 같은 검사. 그래프 edge에서 벗어난 거리(검증 전용 구간 제외).
- **안쪽 통로 L·R을 둘 다 실제로 달려야 통과.**
- AMCL: 처음 수렴한 시각(σxy ≤ 0.03 m, σyaw ≤ 2°)과 그 뒤 유지 여부, 도착 뒤 새 amcl_pose가 없는 PRE(stale) 목록. stale이어도 기준은 그대로 적용함(마지막 AMCL을 그 stamp 시각의 정답과 비교).
- 보정이 필요하면 그 run의 params 사본만 고쳐 새 run으로 돌림. 원본 결과는 보존하고 평가 기준은 완화하지 않음.
- 도착 정확도(정답 − 목표)는 참고로 적음. B 정밀 판정은 0.05 m · 0.05 rad.

**확인한 것** (Gazebo 없이):
- `check` OK, `graph_tools check` OK.
- dry-run OK: 임시 지도 + builder3 `wh_keepout_v1.py build` 마스크로 격자 일치 확인, 생성 월드 `gz sdf -k` Valid, params `filters` 확인.
- `analyse` 합성 원자료 시험 OK: 넣은 오차 0.0112 m · 0.573°, AMCL 0.012 m를 그대로 다시 계산함.
- gz 진실 텍스트 파서 OK, ROS 메시지 import OK.
- **실제 ROS·Gazebo 실행은 아직 안 함.**

## 4. 예상 막힘·결정 필요

1. **지도 v1이 아직 없음** (`warehouse_slam_v1/map/` 비어 있음). 그 전에는 정적 검사까지만.
2. **라이다 높이**: 0.06 사본으로 시험함(리뷰 P1). B 상세설계 242·246~252행에는 0.04 m 강의실 기준의 AMCL 셀 접근 +79 mm, 평평한 likelihood, collision monitor 회복 문제가 적혀 있음. 첫 baseline에서 오차가 나오면 그 원인들과 시간 정합·TF부터 비교할 것.
3. **keepout 마스크 미정 항목**: builder3 마스크의 `arm_base`·`pallet_p1/p2`가 아직 PENDING(B 좌표 협의). 마스크가 없으면 `--no-keepout`으로만 돌 수 있음.
4. **셀 파레트**:
   - 시험 월드에는 원본 그대로 pallet_p1·p2가 있음(도킹 대상이 실제로 있는 상태).
   - 지도 기록 월드에서는 D §5.2 「지도에서 빼는 것: 파레트」에 따라 뺐음. 그래서 지도에 없는 파레트가 AMCL과 지역 costmap에 보임 → PRE_CELL 오차를 읽을 때 고려.
   - 로봇은 파레트를 들지 않음(빈 외곽).
   - 파레트 자리 keepout은 전역에만 둠(B-17).
5. **셀 직선의 든 상태 여유**: 0.225 m < 0.255 m (KNOWN COSTMAP_RAIL). 파레트를 든 Nav2 외곽으로는 x 0.16 직선을 계획할 수 없음. 이번 시험은 빈 로봇이고, 셀 진입은 기존 A D-17 직선 또는 도킹 방식임.
6. **SHIP 자리 근거**: 충돌이 없는 바닥 표시에서 읽은 값이라 측정 전. E 확인 사항: SHIP 순서 규칙 해제.
7. **팔 받침 원판**: r 0.0755(main·builder3, 시뮬 모델 기준). 실제 받침 규격은 미정. 시험 월드에는 실제 팔이 생성됨.
8. **정밀도 기준과 도착 정확도**: 0.03 m · 2°는 위치 추정(TF/AMCL) 기준임. 도착 정확도는 B 정밀 판정(0.05 m · 0.05 rad) 몫이라 따로 적음.


## 시험 결과

격리 Nav2 실행 결과와 run 별 근거는 [RESULT.md](RESULT.md).
