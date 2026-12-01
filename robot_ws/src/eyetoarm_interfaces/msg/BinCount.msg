# C 실행 관리자가 부품이 상자 안에 들어간 것을 확인할 때마다 내는 상자별 부품 개수.
# 근거: 로봇 실행 설계(docs/design/A담당_로봇실행_상세설계.md) §5.3·§9.3, D5·D13; E 요청 EA-03.
# 토픽 이름은 아직 정하지 않음(예: /c_sort_goal_receiver/bin_count). 권장 QoS: RELIABLE,
# TRANSIENT_LOCAL(깊이는 미정). 시각 기준은 SortPart.action과 같은 SIM_TIME ns.
# 볼트: 상자 도착 때 냄(SortPart 결과 SUCCEEDED 바로 전).
# 너트: 공급기가 주황 상자 안에서 너트를 찾았을 때 냄(시뮬에서만).

string bin_id                    # 현재 놓을 상자 표의 상자 id. 표가 없으면 상자 모델 이름
string part_class                # BOLT_A | BOLT_B | NUT (SortPart.part_class와 같은 값)
uint32 count                     # 이 상자가 표에서 이 종류의 상자가 된 뒤 들어간 부품 수(상자가 바뀌면 0부터 다시)
                                 # C를 다시 켜도 이어짐: C 실행 관리자가 상자별 count와 seq를 저장했다가 되살림
int64 seq                        # C 실행 관리자 안에서 메시지마다 1씩 늘어남(C를 다시 켜도 이어짐). 받는 쪽은 더 새 값만 적용
int64 place_table_generation     # 이 part_class의 놓을 상자 표 세대(종류별 세대, int64로 다른 세대·epoch와 같음. E PlaceTableEntry는 12/2에 맞춤). 표가 없으면 0
int64 stamp_ns                   # 도착한 SIM_TIME 시각(볼트: SortPart 결과의 arrived_stamp_ns)
string sort_job_id               # C 실행 작업 id
int64 run_epoch                  # C 실행 번호(epoch)
