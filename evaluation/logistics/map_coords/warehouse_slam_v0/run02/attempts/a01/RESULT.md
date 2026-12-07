# run02 a01 결과 (2026-12-07 17:22~17:31)

## 실행

- 격리: ROS_DOMAIN_ID 86, GZ_PARTITION wh_slam_run02. 강의실 미리보기(도메인 74)와 run01/RViz(도메인 83)에는 신호를 보내지 않았습니다.
- 월드: `run02/world/sort_warehouse_racks_run02.sdf`. 저장소 최종 창고 형상과 같습니다(verify OK).
- 기동: `sim_sort_cell.launch.py gui:=false`. UR5e 제어기(joint_state_broadcaster, joint_trajectory_controller, gripper_controller)는 13 s 만에 active가 됐습니다. 이어 `amr_spawn start_world:=false`로 amr1(amr_lowdeck)을 (−2.975, 1.0, 0)에 놓았습니다.
- RTF: 주행 전 1.035, 주행 후 1.000. 주행 sim 384.4 s / wall 388.1 s(0.990)로, 어림 6.5분과 맞습니다.
- 라이다 높이: 모델 0.04, Gazebo 스캔 world_pose z 0.04
- 원본 기록 `rec/rec.npz`:
  - 스캔 4001개, 10.0 Hz, 최대 간격 0.1 s, 181줄, 유효 100 %
  - odom 29.4 Hz
  - truth 58.8 Hz
  - 끊김 없음(`debug/rec_stats.json`)
- 종료:
  - run.sh exit 0
  - 정리할 때 run02 파티션과 도메인 86이 둘 다 맞는 프로세스 1개(pid 213640)만 SIGKILL로 끝냈습니다.
  - 그 뒤 도메인 86 비관찰 프로세스와 run02 파티션 프로세스는 0개입니다.
  - 강의실 시뮬레이션(119175)은 계속 돌고 있습니다.
  - 사용자 RViz(181717, 도메인 83)는 이 회차가 끝났을 때 없었습니다. 도메인 86의 새 RViz(220391)는 run02 도중 누군가 띄운 것으로 보이며 그대로 둡니다. 정리 규칙상 도메인 83 프로세스는 대상이 될 수 없습니다.

## 순수 SLAM (`map/sort_warehouse_racks_slam_run02.yaml`, 보존, 고치지 않음): QA FAIL

- slam−truth 최대 오차(`drift.json`): 고리 1 4.063 m, 전체 5.481 m, 끝 0.148 m
- qa(`qa_check.txt`):
  - 뒤벽과 벨트 면을 못 읽음
  - 앞·오른쪽 모서리 0.034 m
  - 충전 하우징 −0.111 m
  - 기둥 2/18
  - 바닥 유령 점유 2.9 %
- 첫 직진(F_L)부터 SLAM 자세가 시작점 근처에 멈췄습니다. map→odom이 odom 이동을 그대로 상쇄했습니다(F_WL에서 −2.17, −2.35). `debug/live_snapshot1.png`에는 같은 벽이 여러 줄로 번진 모습이 남았습니다.
- **센서와 TF는 정상이었습니다.**
  - 스캔과 odom이 끊기지 않았습니다.
  - odom과 truth 차이는 최대 0.025 m입니다. rc 보정 후에는 0.0005 m입니다.
  - 스캔 stamp는 sim clock과 함께 갔습니다.
  - /amr1/tf의 odom→base_link는 odom 토픽과 같았습니다.
- run01(운영 값 + 덮어쓰기 3개)은 같은 구간에서 자세를 따라갔습니다. 그래서 원인 후보는 `SLAM_RUN02` 덮어쓰기 묶음입니다:
  - 벌점 0.01 / 0.02 / 각도 벌점 바닥 0.5
  - 상관 탐색 해상도 0.005, smear 0.05
  - coarse 각도 해상도 0.5°
  - 지도 해상도 0.025
  - Huber
  주행 중에는 값을 바꾸지 않았습니다. 어느 키가 원인인지는 아직 나누지 않았습니다.

## 같은 주행 원본으로 만든 odom 격자 지도 (SLAM 아님, 비교용, 운영 지도 아님)

`odomgrid/warehouse_run02_odomgrid.yaml`은 d_map_odom_grid 방식(accumulate/classify, rc 맞춤)으로 만들었습니다. `truthgrid`는 진단용입니다.

| | 결과 |
|---|---|
| 벽 4면 | 차이 ≤ 0.005 m |
| 벽 모서리 4곳 | 0.006 m PASS |
| 충전 하우징 | −0.014 PASS |
| 기둥 | 18/18 PASS |
| 바닥 미관측 | 0.0 % |
| 벨트 모서리 | 못 읽음 → FAIL. 그래서 전체 RESULT FAIL |

벨트 FAIL은 truth 자세 지도에서도 똑같이 나옵니다. 지도가 아니라 **qa 검사기의 벨트 기준이 틀린 것**입니다.
- 실제 0.04 m 스캔에는 벨트 긴 면(x 0.42)이 전혀 찍히지 않습니다. y 1.2~2.4와 −1.5~−2.5에서 x −0.2~1.0 사이 점유 칸이 0개입니다.
- 상류 끝은 y −2.94 근처에서만 보입니다(표 값은 −2.99).
- qa 표는 visual 단면으로 만들었는데, gpu_lidar가 실제로 맞히는 형상과 다릅니다.
- qa/ 수정은 이번 범위 밖이라 하지 않았습니다. 벨트 기준을 실제 스캔에 보이는 형상으로 바꾸거나 기준에서 뺄지는 main이 결정해야 합니다.

## 추가 물리 재주행 안 함

- 원인을 나누는 데 필요한 같은 주행의 센서 원본이 `rec.npz`에 있습니다.
- odom 격자 지도로, 센서와 월드는 벨트 외 모든 기준을 0.03 m 안에서 만족한다는 것을 이미 보였습니다.
- 남은 질문은 slam_toolbox 파라미터뿐입니다. 이것은 원본 기록을 다시 재생하는 오프라인 시험으로 나눌 수 있어, 물리 재주행이 필요하지 않습니다.
