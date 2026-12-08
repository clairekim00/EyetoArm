# 창고 지도 v1 검증 결과 (D, 2026-12-08)

**상태: 시뮬레이션 목표 통과(SIM 검증).** 지도(S·M)와 Nav2(N1–N6)를 1배속 Gazebo 에서 확인함(§4.4 최종 분리 시험). 운영 배포·실물 로봇·운영자 승인은 이 평가 밖이며 하지 않음. 각 접근점은 최종 실행에서 **한 번씩** 잰 값이라 반복 강건성을 보장하지 않음.

범위: 시뮬레이션 9×9 창고 월드(`sort_cell`)의 지도·keepout 후보 검증만. 도킹 시험·실물 로봇·현재 강의실 운영 지도(`sort_classroom_v1`)·운영 map_server 와는 별개이며 아무것도 바꾸지 않음.
기준 정의: [창고_지도_완료_조건_및_통과_기준.md](../warehouse_slam_v0/창고_지도_완료_조건_및_통과_기준.md). 큰 원본은 `outputs/warehouse_slam_v1/`(Git 제외, 이 PC 에만 있음).

## 1. 넘기는 파일

| 파일 | md5 | sha256(앞 16) | 비고 |
|---|---|---|---|
| [map/sort_warehouse_racks_v1.pgm](map/sort_warehouse_racks_v1.pgm) | 4a92043d | c3049c3a6a8e772f | 400 × 400, 0.025 m, trinary. 머리 `lidar_z=0.06 map_id=sort_warehouse_racks_v1 rc=(−4.6e-06, 0.012504) rec=rec1+rec2` |
| [map/sort_warehouse_racks_v1.yaml](map/sort_warehouse_racks_v1.yaml) | 9bbe0cbe | 12a1b3a8013c2249 | origin [−7.475, −5.0, 0], map = world |
| [keepout/sort_warehouse_racks_v1_keepout.pgm](keepout/sort_warehouse_racks_v1_keepout.pgm) | 56743e2f | 2b8183d39e6db39e | 같은 격자. 후보(운영 연결 안 함, [KEEPOUT_NOTES.md](keepout/KEEPOUT_NOTES.md)) |
| [keepout/sort_warehouse_racks_v1_keepout.yaml](keepout/sort_warehouse_racks_v1_keepout.yaml) | 73588b7b | 6cbc6240f99a0dee | |

기록 원자료: `outputs/warehouse_slam_v1/record/rec1/rec/rec.npz` (md5 fa68e6d4), `…/rec2/rec/rec.npz` (md5 f31349fd). 실행 설정·증거: [record/README.md](record/README.md).

## 2. 월드·기록 (S1–S5)

| | 내용 | 결과 | 증거 |
|---|---|---|---|
| S1 | 저장소 최신 `sort_warehouse_racks.sdf`(md5 44de924e, 랙 하부 차단 3개)에서 만든 매핑 월드 | ✅ md5 4160156c, `make_world.py --verify` OK, `gz sdf -k` Valid | [record/make_world.py](record/make_world.py) |
| S2 | 파레트 빼고 매핑 | ✅ `pallet_p1`·`pallet_p2` include 만 제거(사전 `amr1` 도 제거, 나머지 model·include 동일) | 같음 |
| S3 | UR5e·고정 설비 | ✅ `sim_sort_cell.launch.py gui:=false`, 제어기 active 13~15 s. 지도에 팔 받침 고리(원점 둘레 반경 0.037~0.075, 중심 (−0.003, −0.001)) | [T2_ur5e_base.json](../../../../outputs/warehouse_slam_v1/tester/T2_ur5e_base.json) |
| S4 | 1배속, RViz | ✅ Gazebo stats 주행 전체 sim/real: rec1 453.905/457.132 = **0.9929**, rec2 450.248/453.492 = **0.9928**(월드 real_time_factor 1.0). rec2 drive 로그의 `rtf=1.064` 는 driver 시작 시각 오류(원본 유지, [record/README.md](record/README.md) 배속 절) | [T1_rtf_stats.txt](../../../../outputs/warehouse_slam_v1/tester/T1_rtf_stats.txt), [evidence/rec1](record/evidence/rec1/), [evidence/rec2](record/evidence/rec2/) |
| S5 | 라이다 0.06 m | ✅ 로봇 사본(라이다 z 0.04→0.06 한 줄, 저장소 A 모델 그대로). Gazebo 스캔 world_pose z = 0.06 (preflight·rec1·rec2) | [robot/…/model.sdf](record/robot/amr_lowdeck_lidar06/model.sdf), [evidence/*/scan_pose.txt](record/evidence/rec1/scan_pose.txt) |

기록 두 회(도메인 89, `GZ_PARTITION=wh_slam_v1_rec`, 회차마다 새 서버): 각 **30/30 단계 ok**, 스캔 4505 / 4468(10 Hz, 최대 간격 0.100 s), 정답 기준 차체–랙 최소 0.380 m·침범 0, 벽 0.430, 팔 원점 0.721 m. 경로 49.5 m(양쪽 안쪽·바깥 통로, 뒤 통로, 벨트 뒤 양 끝, 충전소 옆): [record/route.py](record/route.py).

## 3. 지도 (M1–M5)

| | 내용 | 결과 | 증거 |
|---|---|---|---|
| M1 | 독립 기록 2회 → rc 보정 → 0.025 m | ✅ rc 는 **rec1 에서만** 맞춤 (−4.6e-06, 0.012504); rec2 는 hold-out(참고 rc2 와 차 6e-07 m). odom−정답 최대: rec2 원래 0.0253 → rc1 적용 0.0036 m | [cross.json](../../../../outputs/warehouse_slam_v1/tester/cross/cross.json) |
| M2 | 되돌아옴 일치 | ✅ 같은 이름 경유점 14곳(회차별 19행), rc 적용 차 최대 0.0 m(원래 ≤ 0.0249). 두 판 공통 칸 같은 분류 99.90%, 점유 1칸 안 일치 99.98% | 같음(`M2`) |
| M3 | PGM+YAML, map = world | ✅ origin [−7.475, −5.0], 400 × 400, trinary | 위 §1 |
| M4 | 기준점 6곳 ≤ 0.03 m | ✅ **6/6, 최대 0.017**(벨트 받침 상류 끝). 벽 모서리 4곳 0.006, 충전 하우징 앞면 0.013. 랙 기둥 18/18 | [qa/final/map_qa.txt](../../../../outputs/warehouse_slam_v1/qa/final/map_qa.txt), 재현 [T2_map_check.txt](../../../../outputs/warehouse_slam_v1/tester/T2_map_check.txt) |
| M5 | 다시 불러오기 3회 | ✅ 지도·keepout 각각 **3/3**(map_server, 도메인 97, 크기·해상도·origin·칸 값 = 파일, 남은 프로세스 없음) | [reload 지도](../../../../outputs/warehouse_slam_v1/qa/final/reload_sort_warehouse_racks_v1.json), [reload keepout](../../../../outputs/warehouse_slam_v1/qa/final/reload_sort_warehouse_racks_v1_keepout.json), [T2_repo_reload.log](../../../../outputs/warehouse_slam_v1/tester/T2_repo_reload.log) |

keepout 마스크(후보): 지도와 같은 격자·origin. 랙 3개·벨트 레일·팔 받침·파레트 2자리 모두 keepout, 바깥 한 칸 free, 형상 독립 대조 ≤ 0.0175 m, 다시 만든 것과 같음(불일치 0칸) → `RESULT OK` ([keepout_check.txt](../../../../outputs/warehouse_slam_v1/qa/final/keepout_check.txt), [T3_keepout_check_args.txt](../../../../outputs/warehouse_slam_v1/tester/T3_keepout_check_args.txt), [T3_keepout_numpy.json](../../../../outputs/warehouse_slam_v1/tester/T3_keepout_numpy.json)). 지도 검사기 WARN 대로 랙 바닥은 지도에서 free 이므로 Nav2 는 이 마스크가 필요.

RViz 캡처: [rec1 주행 중](view/rec1_live_rviz_moving.png), [rec1](view/rec1_live_rviz.png), [rec2](view/rec2_live_rviz.png), [rec2 끝](view/rec2_end_rviz.png), [지도만](view/v1_eval_map_only.png), [지도+keepout](view/v1_eval_map_keepout.png).

## 4. Nav2 (N1–N6)

같은 지도·keepout 후보·후보 그래프(`map_id sort_warehouse_racks_v1`)로 Nav2 를 1배속 시뮬레이션에서 돌림. 라이다 0.06 m 사본, 시작 PRE 옆 (−6.225, 2.8, +90°).

### 4.1 실행 이력
| 실행 | 결과 | 원인·조치 |
|---|---|---|
| [032139](../../../../outputs/warehouse_slam_v1/nav2/runs/20261208_032139/gate.txt) | gate **FAIL 4** — 주행 안 함 | keepout `filter_info_topic` 이 상대 이름 `costmap_filter_info` 라 이름공간 아래에서 구독자 0 → 전역 costmap 에 keepout 0/300 lethal, CELL_1·CELL_2 파레트 자리 값 74 |
| [032405](../../../../outputs/warehouse_slam_v1/nav2/runs/20261208_032405/gate.txt) | gate **OK**, 주행 35/35 SUCCEEDED, 판정 **FAIL 4** | 격리된 이름공간에서 절대 토픽 `/amr1/costmap_filter_info` 로 고침 → 아래 baseline |

### 4.2 032405 baseline (기본 프로필)
- **gate**: 지도·스캔·TF 라이다 0.06, lifecycle 7개 active, 전역 costmap 만 마스크·filter_info 구독, 전역 keepout 300/300 lethal(대조 free 0/300), CELL_1·CELL_2 값 100. 지역 costmap 필터 없음(창 안 시험 칸 0 → 파라미터·구독자 근거만).
- **plan**: 경로 검사 32줄 모두 OK, `/plan` 320개 중 문제 0 ([plan.txt](../../../../outputs/warehouse_slam_v1/nav2/runs/20261208_032405/plan.txt)).
- **trial**: 35 목표 모두 SUCCEEDED, 안쪽 통로 L·R 검증 주행함, 바깥 우회 0 ([trial.txt](../../../../outputs/warehouse_slam_v1/nav2/runs/20261208_032405/trial.txt), [analyse.txt](../../../../outputs/warehouse_slam_v1/nav2/runs/20261208_032405/analyse.txt), 원자료 [trial/](../../../../outputs/warehouse_slam_v1/nav2/runs/20261208_032405/trial/)).
- **truth_coverage**: 정답 24 341개, 58.77 Hz, 최대 빈틈 0.019 s, >0.1 s 0개, 비단조 0. 창(58.112~467.381 s) 앞쪽은 덮지만 **끝 0.025 s 는 정답 없음**(covers_window False). 그 직전 0.5 s 정답 이동 0 mm·yaw 0°, 직전 1 s odom 속도 0 으로 **정지가 관찰됨**. 다만 끝 0.025 s 안은 정답·odom·TF 표본이 없어(odom·TF 0행) 그 구간의 움직임은 측정되지 않음 — 0 mm 로 실측·보장한 것이 아님(원자료 tester baseline `coverage.tail_evidence`).

**N1 접근점 위치(기준 ≤ 0.03 m, ≤ 2°, 정지 표본 TF)** — tester 독립 확인 [baseline json](../../../../outputs/warehouse_slam_v1/tester/nav2_final/baseline_20261208_032405.json):
| 접근점 | 결과 | 최악 |
|---|---|---|
| PRE_SHIP_1 | FAIL | 37.6 mm, 1.20° |
| PRE_SHIP_2 | FAIL | 36.3 mm, 0.79° |
| PRE_CELL_1 | FAIL | 121.0 mm, 4.76° |
| PRE_CELL_2 | FAIL | 123.8 mm, 5.01° |
| PRE_CHARGER_1 | **판정 보류** — 유효 정지 표본 없음(시작 직후, AMCL 첫 갱신 전) | – |
| PRE_PARK | **판정 보류** — 이 실행에 목표 없음 | – |

→ 실측 FAIL 4, 통과 0/6. 다른 후보 프로필로 재실험 진행 중(결과 나오면 추가).

**N2 수렴(기록만, 기준 없음)**: AMCL 첫 자세 21.8 s 는 **초기 주입값**(정답과 0.0 m)이라 「시험 시작 −36.31 s 에 수렴」은 수렴 증거가 아님. 스폰 뒤 첫 실제 갱신 66.9 s, 그 뒤 AMCL 표준편차 xy 108.5~377.9 mm·yaw 6.4~17.9°, 정지 중 TF 오차 p50 43.4 / p95 101.6 / 최대 123.8 mm(≤ 30 mm 17.9%). map→odom 갱신 501회, 간격 중앙 0.68 s·최대 5.71 s.

### 4.3 보정·분리 실행 (중간 기록)
| 실행 | 결과 | 근거 |
|---|---|---|
| **033956** 보정 프로필, 전체 경로 | gate OK, 37/37 SUCCEEDED, 판정 FAIL 4. N1 정지 TF 최악(tester 독립): CHARGER_1 23.3 mm/0.34° · PARK 23.3 mm/0.25° · CELL_1 11.2 mm/0.30° 는 수치상 ≤ 기준, SHIP_1 34.9 · SHIP_2 37.9 · CELL_2 52.1 mm FAIL → **수치 3/6**. 단 PARK 는 CHARGER_1 과 같은 자세에서 바로 이어 간 것(AMCL 9.2 s 묵음)이라 **독립 표본 아님**. 랙·랙 하부 0, 계획 0. 벨트 레일 keepout: 칸 가운데가 외곽 안에 든 정답 표본 **2**(면적 겹침 43), PRE_CELL_2→TP_CELL_2 제자리 회전 중(t 296.1~297.7). 외곽 최대 x 0.4149 → 벨트 충돌 형상(belt_top 0.45)까지 최소 물리 틈 **0.035 m**(겹침 0) | [trial.txt](../../../../outputs/warehouse_slam_v1/nav2/runs/20261208_033956/trial.txt), [analyse.txt](../../../../outputs/warehouse_slam_v1/nav2/runs/20261208_033956/analyse.txt), [tester 요약](../../../../outputs/warehouse_slam_v1/tester/nav2_final/tuned_20261208_033956_SUMMARY.txt), [tuned json](../../../../outputs/warehouse_slam_v1/tester/nav2_final/tuned_20261208_033956.json), [keepout 접촉](../../../../outputs/warehouse_slam_v1/tester/nav2_final/keepout_contacts_20261208_033956.json) |
| **035159** | **FAIL**(중단). #11 PRE_CELL_1→TP_CELL_1 긴 후진(reverse_backup)이 yaw 96.35° 자세로 벨트 쪽으로 감 → 정답 외곽이 벨트 충돌 형상과 겹친 표본 10 841·keepout 11 028, TP_CELL_1·AISLE_R_E ABORTED, 실행을 끊음(trial KeyboardInterrupt). 안쪽 통로 미주행 | [analyse.txt](../../../../outputs/warehouse_slam_v1/nav2/runs/20261208_035159/analyse.txt), [trial/analyse.json](../../../../outputs/warehouse_slam_v1/nav2/runs/20261208_035159/trial/analyse.json), [events.jsonl](../../../../outputs/warehouse_slam_v1/nav2/runs/20261208_035159/trial/events.jsonl) |
| **040110** CELL_1 분리 경로(7목표) | gate OK, 7/7 SUCCEEDED, analyse OK. **PRE_CELL_1 정지 TF 16.6 mm / 0.0621°**(AMCL 13.6 mm), 겹침 0·keepout 0, 외곽 최소 0.0713 m(belt_top), /plan 59개 문제 0. runner 원자료만 — 부분 경로라 N1 전체 판정 아님, tester 독립 확인 전 | [trial.txt](../../../../outputs/warehouse_slam_v1/nav2/runs/20261208_040110/trial.txt), [analyse.txt](../../../../outputs/warehouse_slam_v1/nav2/runs/20261208_040110/analyse.txt), [trial/](../../../../outputs/warehouse_slam_v1/nav2/runs/20261208_040110/trial/) |

「반 칸(0.5 셀) 규약」 보정은 이 시점에는 실험 가설이었음 → §4.4 에서 AMCL 전용으로만 적용해 시험.

### 4.4 최종 분리 시험 (반 칸 보정, 041726 · 042011 · 042643)
**구성(세 실행 같음, tester [final_SUMMARY.txt](../../../../outputs/warehouse_slam_v1/tester/nav2_final/final_SUMMARY.txt) CONFIG)**: git df950f5, 격리 도메인 92·partition 실행별, params md5 fb5235b4, 프로필 `amcl_profile_v1.yaml`(md5 0474a2de). 반 칸 보정은 **AMCL 전용** 지도 origin 만 (+0.0125, +0.0125) 옮김 → (−7.4625, −4.9875). 같은 PGM(md5 4a92043d, 실행 전후 같음)·같은 격자이고, `/amr1/map`(전역 costmap)과 keepout(md5 73588b7b)은 원본 origin (−7.475, −5.0) 그대로. 실행 중 실측: `/amr1/map`·`/amr1/amcl_map` 둘 다 400×400, sha256 20bfb9b8…(칸 값 동일, 차이 0칸, 최종 지도 reload 해시와 같음), origin 차 (+0.0125, +0.0125) — [p2_SUMMARY_20261208_042011.txt](../../../../outputs/warehouse_slam_v1/tester/nav2_final/p2_SUMMARY_20261208_042011.txt), [p2_map_topics json](../../../../outputs/warehouse_slam_v1/tester/nav2_final/p2_map_topics_20261208_042011.json).

| 실행 | 경로 | 목표 | /plan 문제 | 정답 외곽 최소 여유 | 겹침·keepout | 정답 덮음 |
|---|---|---|---|---|---|---|
| [041726](../../../../outputs/warehouse_slam_v1/nav2/runs/20261208_041726/analyse.txt) | CELL_2 | 5/5 | 0/40 | 0.0852 m (belt_top) | 0 · 0 | True, 최대 빈틈 18 ms |
| [042011](../../../../outputs/warehouse_slam_v1/nav2/runs/20261208_042011/analyse.txt) | N4·SHIP·CHARGER·PARK, 안쪽 통로 L·R | 22/22 | 0/171 | **0.1562 m** (rack_right 하부 차단) | 0 · 0 | True, 18 ms |
| [042643](../../../../outputs/warehouse_slam_v1/nav2/runs/20261208_042643/analyse.txt) | CELL_1 | 7/7 | 0/59 | 0.087 m (belt_top) | 0 · 0 | True, 18 ms |
| 합계 | | **34/34** | **0/270** | | 0 · 0 | |

gate 세 실행 모두 OK([041726](../../../../outputs/warehouse_slam_v1/nav2/runs/20261208_041726/gate.txt), [042011](../../../../outputs/warehouse_slam_v1/nav2/runs/20261208_042011/gate.txt), [042643](../../../../outputs/warehouse_slam_v1/nav2/runs/20261208_042643/gate.txt)). 안쪽 통로 L·R 은 042011 에서 x −5.60~−1.30 끝까지(0.1 m 칸 40/40씩) 주행. 원자료: [041726/trial](../../../../outputs/warehouse_slam_v1/nav2/runs/20261208_041726/trial/), [042011/trial](../../../../outputs/warehouse_slam_v1/nav2/runs/20261208_042011/trial/), [042643/trial](../../../../outputs/warehouse_slam_v1/nav2/runs/20261208_042643/trial/).

**N1 (정지 표본 TF map→base_link − 정답 최악, 기준 0.03 m / 2°)** — runner analyse 원값과 tester 독립값:
| 접근점 | 실행 | runner 원값 | tester | 갓 나온 AMCL 1개 오차 | 도착−목표 거리 / 방향 |
|---|---|---|---|---|---|
| PRE_SHIP_1 | 042011 #2 | 23.0 mm / 0.1207° | 23.0 / 0.121 | 20.7 mm | 60.0 mm / −0.21° |
| PRE_SHIP_2 | 042011 #5 | **15.8 mm / 0.463°** | **15.7 / 0.48** | 6.5 mm | 49.3 mm / **−6.72°** |
| PRE_CHARGER_1 | 042011 #17 | 19.7 mm / 0.4151° | 19.7 / 0.415 | 18.9 mm | 60.3 mm / −2.64° |
| PRE_PARK | 042011 #20 | 20.8 mm / 0.3415° | 20.8 / 0.342 | 18.1 mm | 63.8 mm / −0.69° |
| PRE_CELL_1 | 042643 #6 | 26.7 mm / 0.31° | 26.7 / 0.31 | 26.1 mm | 58.9 mm / **6.23°** |
| PRE_CELL_2 | 041726 #4 | 23.1 mm / 0.1925° | 23.1 / 0.192 | 16.0 mm | 68.8 mm / **−5.64°** |

→ **6/6 ≤ 0.03 m·2°**(정지 표본 59~60개 모두). PRE_SHIP_2 는 runner(정지 창 표본)와 tester(정지 표본 선택)가 15.8/0.463 vs 15.7/0.48 로 조금 다름 — 둘 다 기준 안. PARK 는 이번에는 CHARGER_1 과 다른 목표(#17 → #20)로 따로 잼.
- **도착−목표 편차는 N1 이 아님**: 위치 오차(추정 vs 정답)와 별개로, 실제 정지 자세가 목표 좌표에서 49~69 mm·최대 6.72° 떨어짐. 별도 제안 기준 5 cm/5° 로 보면 6곳 중 5곳 거리 초과(SHIP_2 49.3 mm 만 안), 방향은 SHIP_2·CELL_1·CELL_2 초과. 이 기준은 정식 기준이 아니며 판정에 넣지 않음.
- **N2(기록만, 기준 없음)**: 첫 갱신 AMCL 은 목표 첫 전송 뒤 0.46~0.59 s(tester: 041726 70.429−69.836, 042011 79.244−78.766, 042643 77.416−76.955 s; runner analyse 의 「AMCL 수렴」 값은 0.56 / 0.43 / 0.45 s 로 정의가 달라 따로 적음). 「수렴 뒤 계속 유지」(stays_converged)는 세 실행 모두 False — 정지 때 갓 나온 AMCL 은 접근점마다 1개뿐이라 수렴 유지를 보이지 못함([final_fresh_amcl.json](../../../../outputs/warehouse_slam_v1/tester/nav2_final/final_fresh_amcl.json)).
- **N4 계획 방향 한계**: `/plan` 자세의 방향 값이 대부분 0 이라 tester 는 경로 접선 방향 외곽(겹침 0)에 더해 「어떤 방향이든」 외접 반경 0.25 m 원으로 보수 검사함. 랙: 계획 최소 0.1171 m(042643 rack_right)·0.1473 m(042011), 아래로 내려간 자세 0 → 랙은 방향과 무관하게 여유 있음. 정답 실측 랙 최소 0.1562 m. **벨트 레일은 이 보수 원 검사로는 CELL 경로에서 0 m 인 계획 자세가 041726 11개·042643 10개** — 셀 접근점이 벨트에 붙어 있어 생기는 것으로, 실제 정답 외곽 겹침·keepout 은 0. 방향을 기록하지 않은 로깅 한계로 남김(`N4_plans.any_yaw_bound`, [final_20261208_042011.json](../../../../outputs/warehouse_slam_v1/tester/nav2_final/final_20261208_042011.json) 등).
- **검토**: tester 최종 [final_SUMMARY.txt](../../../../outputs/warehouse_slam_v1/tester/nav2_final/final_SUMMARY.txt)(N1 6/6, fresh AMCL 6/6). 리뷰어 최종 PASS — 범위는 시뮬레이션 분리 실행 세 개(메시지로 전달, 파일 없음). Nav2 쪽 상세: [nav2/RESULT.md](nav2/RESULT.md).
- **별도 조건(이 판정에 안 넣음)**: 전체 경로 한 번에 도는 운영형 동작·출고/적재 동작, 그리고 035159 의 긴 후진 실패(§4.3, 벨트 겹침 10 841 표본)는 분리 시험으로 피한 것이지 해결한 것이 아님.
- **기록 환경**: WSL 크래시 덤프는 전체 10건 13 029 384 192 B(≈13.0 GB)이고, 그중 약 9.7 GB 는 이번 시험 초기에 생긴 것(main 집계). 종료 개선 뒤 최종 세 실행 전후는 모두 10건·같은 크기로 **추가 0**([crash_dumps.txt](../../../../outputs/warehouse_slam_v1/nav2/runs/20261208_042643/crash_dumps.txt)). 이전 덤프는 지우지 않음.
- **화면 확인**: 두 기록 주행과 완성 지도·마스크를 사용자 RViz 창으로 보여 줬고 캡처([§3](#3-지도-m1m5) 링크)와 다시 띄우는 스크립트(`view/mapping_sensor_record_up.sh`, `view/v1_map_view_up.sh`)가 남아 있음. 창이 지금 열려 있는지는 이 문서의 판정 근거가 아님(필요하면 스크립트로 다시 띄움).
- tester 독립 산출: [final_20261208_041726.json](../../../../outputs/warehouse_slam_v1/tester/nav2_final/final_20261208_041726.json), [final_20261208_042011.json](../../../../outputs/warehouse_slam_v1/tester/nav2_final/final_20261208_042011.json), [final_20261208_042643.json](../../../../outputs/warehouse_slam_v1/tester/nav2_final/final_20261208_042643.json), keepout [041726](../../../../outputs/warehouse_slam_v1/tester/nav2_final/final_keepout_20261208_041726.json)·[042011](../../../../outputs/warehouse_slam_v1/tester/nav2_final/final_keepout_20261208_042011.json)·[042643](../../../../outputs/warehouse_slam_v1/tester/nav2_final/final_keepout_20261208_042643.json).

| | 상태 |
|---|---|
| N1 위치 정확도 | ✅ SIM: 최종 분리 시험 6/6 ≤ 0.03 m·2°, 최악 26.7 mm(CELL_1)·0.48°(SHIP_2, tester)(§4.4). 접근점당 1회 측정. 앞선 baseline FAIL 4·033956 3/6·035159 FAIL 은 §4.2–4.3 |
| N2 수렴 시간 | 기록만(기준 없음): 첫 AMCL 갱신 목표 전송 뒤 0.46~0.59 s, 수렴 유지 확인 못함(§4.4) |
| N3 keepout | ✅ 실행 중 적용 증거: 032405 gate(전역만 구독, keepout 300/300 lethal, 파레트 자리 100) + [keepout_mask.log](../../../../outputs/warehouse_slam_v1/nav2/runs/20261208_032405/keepout_mask.log)·[keepout_info.log](../../../../outputs/warehouse_slam_v1/nav2/runs/20261208_032405/keepout_info.log). 032139 실패는 위 4.1. 최종 세 실행도 gate OK·정답 keepout 0(§4.4) |
| N4 경로 검증 | ✅ SIM: 최종 세 실행 34/34, 계획 0/270 문제, 정답 외곽 겹침·keepout 0, 안쪽 통로 L·R 끝까지, N4 실행 최소 물리 여유 0.1562 m(§4.4). 앞선 033956 벨트 keepout 2표본·035159 벨트 겹침 FAIL 은 §4.3. 참고 032405 범위: 정답 24 050 자세·계획 43 758 자세에서 keepout 0·랙/파레트/벨트/벽 겹침 0, 랙 겹친 계획 0/320. 최소 여유 정답 0.1165 m(벨트 레일)·랙 0.1892 m, 계획 0.0375 m(벨트 레일, 경로 접선 근사)·랙 0.1158 m. 네 통로 모두 사용([baseline json](../../../../outputs/warehouse_slam_v1/tester/nav2_final/baseline_20261208_032405.json) `N4_truth`·`N4_plans`). 정적 그래프 여유 [align.txt](../../../../outputs/warehouse_slam_v1/qa/final/align.txt) |
| N5 물리 차단 시험과 구별 | 별도 증거(이 Nav2 실행과 다른 시험): [v0 물리 시험 RESULT](../warehouse_slam_v0/keepout/physics_test/RESULT.md) — tester2, 2026-12-07, Gazebo 물리만(Nav2·마스크 없음). 하부 차단 상자 3개 월드(md5 44de924e)에서 랙 3곳 모두 외곽에서 멈춤(침범 0.000~0.0001 m), 차단 전 월드(52c4da7f)는 0.73~0.75 m 밑으로 들어감, 통로 회귀 free → PASS. 현재 저장소 월드 md5 44de924e(커밋 01daea0)로 같은 파일이고, v1 기록 월드는 `record/make_world.py --verify` OK(차단 상자 3개·model 동일). 시험에 쓴 월드 사본(`physics_test/worlds/`)은 지금 비어 있어 md5 는 RESULT 기재값으로만 대조. N4(계획·정답 경로)와는 구별해 둠 |
| N6 map_id 일치 | ✅ SIM 후보 구성 범위: 후보 graph·layout·docks·지도·keepout 모두 `sort_warehouse_racks_v1`([T4_mapid.txt](../../../../outputs/warehouse_slam_v1/tester/T4_mapid.txt)), 실행 지도·keepout md5 고정(§4.4). 운영 layout·graph 는 `sort_classroom_v1` 그대로(배포 안 함) |
