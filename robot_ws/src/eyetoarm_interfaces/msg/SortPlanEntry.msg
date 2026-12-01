# SetSortPlan 요청 안의 부품 종류 하나. 근거: 로봇 실행 설계 §5.7·§9.2 (D4); E 요청 EA-02.
# 볼트에는 PASS_THROUGH를 쓰지 않음: 벨트 끝이 너트 경사판으로 이어져, 흘려보낸 볼트가 너트 상자로 들어감.

string ACTION_PLACE = "PLACE"    # 놓을 상자 표의 상자에 놓음
string ACTION_HOLD = "HOLD"      # 이 종류의 새 목표를 받지 않음

string part_class                # BOLT_A | BOLT_B | NUT (SortPart.part_class와 같은 값)
string action                    # ACTION_PLACE | ACTION_HOLD
int64 place_table_generation     # 이 계획이 기준으로 삼은 이 part_class의 놓을 상자 표 세대(int64로 다른 세대·epoch와 같음. E PlaceTableEntry는 12/2에 맞춤. 표가 없으면 0)
