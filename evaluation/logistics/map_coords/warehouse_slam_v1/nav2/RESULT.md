# 창고 v1 후보 — 격리 Nav2·AMCL 시험 결과 (2026-12-08)

이 시험은 운영 전환이 아니다. 후보 지도 `sort_warehouse_racks_v1`, keepout `sort_warehouse_racks_v1_keepout`, 라이다 0.06 m 사본 로봇을 썼다. ROS_DOMAIN_ID 92·LOCALHOST, GZ_PARTITION 은 run 마다 따로 두었다. B 운영 params·B 코드·지도·마스크·월드 파일은 바꾸지 않았다. 바뀐 것은 모두 run 폴더의 params 사본에만 있다(사본 머리 주석에 바뀐 값을 적음).

- 기준(그대로): PRE 정지 뒤 map→base TF 최대·마지막 amcl_pose 가 Gazebo 정답과 0.03 m·2° 이내, 랙·keepout 침범 0, 안쪽 통로 L·R 실제 주행.
- 정답 주입 없음: 초기 자세는 생성 자세 한 번(B launch 방식). 분석에서 정답이나 자세에 값을 더하지 않음.
- 원자료: 각 run 의 `trial/` (raw_truth·raw_tf·raw_amcl·raw_amcl_recv·raw_odom·plans.jsonl·events.jsonl), `gate.json`, `plan.json`, `manifest.json`, `analyse.json`. 경로는 `outputs/warehouse_slam_v1/nav2/runs/<run>/`.

## 결과 요약

| 항목 | 결과 | 근거 run |
|---|---|---|
| gate(라이다 0.06·전역 전용 keepout·실제 반영·지역 없음) | OK | 032405 이후 모든 run |
| N4 양쪽 안쪽 통로 실제 주행 | PASS | 032405, 033956, 041030, 042011 |
| 계획·주행 외곽 랙/keepout 침범 | 0 (분리 시험) | 041030, 042011, 셀 run |
| N1 PRE 정확도, 보정 없음(profile v1) | 3/6 ID PASS | 041030, 040110, 040705 |
| N1 PRE 정확도, AMCL 입력만 반 칸 보정 | 6/6 ID PASS | 041726, 042011, 042643 |
| 긴 셀 퇴장(2.65 m 뒤로) | FAIL — 별도 과제 | 035159 |
| 도착−목표(D 5 cm·5°) | 범위 밖(보고만) | 전부 |

## N1 PRE 표 (계측 = odom 정지 + nomotion 재갱신 증명 뒤 고정 3 s 창 전체)

world dx/dy 는 마지막 amcl_pose − 정답(mm).

| PRE | 보정 없음 run | amcl | world dx/dy | 판정 | 반 칸 보정 run | amcl | tf 최대 | world dx/dy | 판정 |
|---|---|---|---|---|---|---|---|---|---|
| SHIP_1 | 041030 | 0.0334 | −30.4/−13.8 | FAIL | 042011 | 0.0207 | 0.0230/0.12° | −16.3/−12.7 | PASS |
| SHIP_2 | 041030 | 0.0351 | −27.2/−22.2 | FAIL | 042011 | 0.0065 | 0.0158/0.46° | +3.7/−5.3 | PASS |
| CHARGER_1 | 041030 | 0.0267 | −25.9/+6.3 | PASS | 042011 | 0.0189 | 0.0197/0.42° | −11.9/+14.7 | PASS |
| PARK | 041030 | 0.0289 | −28.1/+6.5 | PASS | 042011 | 0.0181 | 0.0208/0.34° | −13.0/+12.6 | PASS |
| CELL_1 | 040110 | 0.0136 | — | PASS | 042643 | 0.0261 | 0.0267/0.31° | +6.5/+25.4 | PASS |
| CELL_2 | 040705 | 0.045 | −7.4/−44.4 | FAIL | 041726 | 0.016 | 0.0231/0.19° | +1.0/−16.0 | PASS |

- PARK 는 CHARGER 와 같은 자리지만 따로 도착함: CHARGER 뒤 BackUp → VX_STAGE_B 로 빠졌다가(정답 최소 y 2.72, PRE 에서 0.21 m) 다시 들어옴.
- 표본은 ID·조건마다 1개. 효과 크기는 주장하지 않음. CELL_2 는 반 칸 12.5 mm 보다 더 좋아졌고 CELL_1 은 보정 뒤 오히려 0.0136 → 0.0261(벨트 방향 dy +25 mm) → 벨트 평행 접근의 run 간 변동이 여유(0.03)에 견줘 큼. 가장 빠듯한 것: CELL_1 tf 0.0267, SHIP_1 tf 0.0230.

## 진행 순서와 원인

1. **032139** gate FAIL: 상대 `filter_info_topic` 이 costmap 노드 이름공간으로 풀려 마스크 미수신. 격리 params 에서 info·mask 토픽을 `/amr1/...` 절대 이름으로 고침.
2. **032405** baseline(B AMCL 원본): 35/35 SUCCEEDED, N4·외곽·plan OK. PRE: SHIP 0.036~0.038 m, CELL 0.12 m·5°. odom 은 460 s 내내 정답과 ≤ 0.025 m·0° → 오차는 AMCL 보정 쪽. 충전 접근점은 시작 직후(센서 갱신 전)라 근거 아님.
3. **033956** `amcl_profile_v1.yaml`(alpha 0.05, update 0.05/0.05, sigma_hit 0.05, beams 181. 근거는 파일 안): yaw 오차 4~5° → ≤ 0.5°. 위치 SHIP 0.035~0.039, CELL_2 0.052. PRE_PARK 는 0.15 m 이동이 일반 허용 0.25 안이라 재진입이 없었음(무효). PRE_CELL_2 에서 제자리 회전(그래프상 PRE 회전 금지)으로 벨트 keepout 칸 2개(기하 겹침 0, 간격 0.035 m).
4. **035159** + nomotion + 그래프 reverse edge 는 BackUp: 2.65 m 셀 퇴장이 시작 yaw 96.35°(SUCCEEDED 뒤 6.35° 관성 회전)로 열린 고리 후진 → 벨트로 0.11 m/m 치우침 → collision_monitor 가 늦췄지만 벨트에 닿음(정답 외곽 겹침 10 841 표본) → ABORTED. trial 만 SIGINT 로 멈추고 로그 보존.
5. **분리 시험**(main 035905): 같은 지도·마스크·프로필, run 마다 생성 자세에서 한 번 시작해 실제로 이동. 셀 접근점은 각 run 의 마지막 목표. 040110(cell1), 040705(cell2), 041030(n4·SHIP·충전·주차).
6. **반 칸 보정**(builder3 코드 확인, main 040800 승인): nav2_amcl 1.3.14 `map.hpp` MAP_WXGX 는 칸 i 를 origin + i·res(아래 모서리)로 둔다. 표준(map_server·costmap·지도 제작)은 칸 가운데라 AMCL 안에서만 (−12.5, −12.5) mm 어긋남. run 폴더에 AMCL 전용 지도 yaml 을 만들고(같은 PGM, md5 4a92043d, 해상도 같음, 원점만 +0.0125 m 양 축) AMCL `map_topic` 을 `/amr1/amcl_map` 로. costmap·keepout 은 원본 `/amr1/map`. gate 가 구독자 분리를 확인함.

## 계측 규칙

- 정지: odom vx < 0.005·wz < 0.01 이 0.5 s 이어진 뒤.
- nomotion 재갱신 증명: 요청 전 callback 수·stamp 기록 → 서비스 응답 뒤 새 callback, stamp 가 요청 전보다 새것이고 정지 시작 이후. 증명 못 하면 confirmed=false/null 로 남김(035159 는 받은 시각 기록이 없어 null).
- 그 뒤 고정 3 s 창 전체(골라내지 않음). 정답 기록 58.8 Hz, 빈틈 최대 0.018 s, 창 덮음 확인.
- 도착−목표는 D 5 cm·5° 와 따로 보고. SUCCEEDED 뒤 감속 관성 회전 5~7° 는 고치지 않음(StoppedGoalChecker 는 구현만, 이 비교에 넣지 않음).

## 남은 것

- 반 칸 보정은 라이브러리 규약 보정이라 운영 반영은 A/B 결정(또는 upstream). 이 시험은 격리 사본에서만.
- 긴 셀 퇴장: 열린 고리 BackUp 은 yaw ≤ 약 1.4° 가 필요. 닫힌 고리 후진(RPP allow_reversing 별도 컨트롤러)이나 관성 회전 제거가 다음 단계.
- 도착 관성 회전(5~7°)과 도착−목표 0.05~0.07 m: StoppedGoalChecker(격리, 승인됨) 시험 남음.
- 표본 수가 ID·조건마다 1개. 반복이 필요하면 같은 분리 run 을 더 돌림.
- WSL crash dump: gz 종료 segfault 마다 1.4~2.4 GB 가 `C:\...\wsl-crashes` 에 쌓였음(내 run 5개 ≈ 9.7 GB, 지우지 않음). runner 가 `/server_control` stop → 이 파티션 gz 만 KILL 하도록 바꾼 뒤로 새 덤프 0.
