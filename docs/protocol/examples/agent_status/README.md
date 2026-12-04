# `eyetoarm/agent/status` 스냅샷 예시 (EC-03)

담당자 C의 EC-03 회신(2026-12-01) 요청으로 E가 만든 예시입니다. 대시보드 구현과 시험에 그대로 쓸 수 있습니다.

- **형식:** 필드 이름과 구조는 [`AgentStatus.msg`](../../../../robot_ws/src/eyetoarm_interfaces/msg/AgentStatus.msg)(안의 `AgentTask`·`PalletInfo`·`BinInfo`·`ZoneLockState`·`PlaceTableEntry` 포함)와 같습니다. JSON 키는 msg 필드 이름 그대로입니다.
- **발행:** 바뀔 때 + 1 s마다 **전체 스냅샷**, QoS 1, retained. 변경 이벤트는 따로 없습니다.
- **순서:** `status_seq`가 지금까지 받은 값보다 작거나 같으면 버립니다.
- **`run_id`:** `START`할 때 정해지는 실행 번호로, 형식은 `RUN-<날짜>-<시각>`(예 `RUN-20261202-140000`, E 컴퓨터 시계)입니다. 같은 초에 다시 시작하면 `-2`가 붙습니다. 화면은 같은지만 비교하고 안의 숫자는 해석하지 않아도 됩니다(2026-12-02에 `RUN-<날짜>-01` 형식에서 바뀜: E를 다시 켜면 번호가 겹치던 것, 이슈 #269).
- **시간:** `*_stamp_ns`는 시뮬레이션 시간(ns), `wall_ns`만 벽시계 시간(Unix ns)입니다. 값 `0`은 「아직 없음」입니다.
- **이름:** 자리·구역 이름은 담당자 D의 [`layout.yaml`](../../../../config/logistics/layout.yaml)(`CELL_1`·`CELL_2`·`CELL_NUT`·`SHIP_1`·`SHIP_2`·`CHARGER_1`·`PARK`, 구역 `HZ_CELL_1`·`HZ_CELL_2`)을 E가 그대로 씁니다. `STORE_1`·`STORE_2`는 D가 빈 파레트 자리를 정하기 전까지 쓰는 E 임시 자리입니다([`slots.yaml`](../../../../robot_ws/src/central_agent/config/slots.yaml)).

## 2026-12-04 바뀐 점 (12/2 팀 회의 결정 반영)

12/2 팀 회의에서 파레트 구성이 바뀌어(A 로봇실행 상세설계 §12.3) 예시 셋을 다시 만들었습니다. **`pallets[]` 모양이 바뀌었습니다.**

| | 전 | 지금 |
|---|---|---|
| 파레트 구성 | 파레트 하나에 상자 하나(볼트 A·볼트 B·너트 각자) | 파레트 하나에 **볼트 A·B 상자 둘**. 너트 상자는 운반하지 않고 너트 셀에 그대로(상자 하나짜리 파레트 `PN`으로 보임) |
| `pallets[]` 필드 | `part_class`, `bin`(하나) | `part_class` 없음, **`bins`(목록)**, 파레트 채움 `fill`(가장 찬 상자) 추가 |
| 셀 | 종류마다 셀 하나(`CELL_BOLT_A` 등) | 셀 앞자리 둘 `CELL_1`·`CELL_2`: 하나는 쓰는 파레트(`ACTIVE`), 하나는 대기 파레트(`STAGED`) |
| 교체 | 찬 종류만 바꾸고 그동안 그 종류 `HOLD` | A·B 중 하나라도 차면 **두 종류 모두 대기 파레트로 바로 넘어감**(두 세대 함께 오름, 덜 찬 상자도 같이 나감). 대기 파레트가 없을 때만 `HOLD` |
| 너트 교체 확인 | `BLOCKED` 작업(`NUT_SWAP_NEEDS_USER`) | 작업 없음. 너트 상자가 차면 `PN`이 `FULL_WAITING` → 사람이 비운 뒤 **`EMPTY_BIN` 명령**(아래) |
| 교대 구역 | `HZ_CELL` 하나 | 셀 자리마다 `HZ_CELL_1`·`HZ_CELL_2` |

## 파일

| 파일 | 장면 |
|---|---|
| [status_running.json](status_running.json) | 정상 운전. P1의 볼트 B 상자가 꽉 차서 분류는 셀 2의 대기 파레트 P2로 넘어갔고(HOLD 없음), 로봇이 P1을 출하장 `SHIP_2`로 옮기는 중(T1). 빈 셀 1을 채우는 작업(T2, `STORE_1`의 P3)이 대기 중. 너트 상자는 꽉 참에 가까움 |
| [status_paused.json](status_paused.json) | 위 장면에서 일시정지. 진행 중 작업(T1)은 끝까지 가고, 대기 작업(T2)은 내보내지 않음 |
| [status_needs_user.json](status_needs_user.json) | 사용자 확인 대기 3가지가 한꺼번에: 너트 상자 꽉 참(`PN` `FULL_WAITING`, `EMPTY_BIN` 대기), 파레트를 든 채 주행 실패(T1 `NODE_UNREACHABLE`), 분류 팔 잠금(그리퍼 걸림) |
| [status_stale_estop.json](status_stale_estop.json) | 오래된 로봇 상태. 이동·위치는 현재값으로 표시하지 않고 마지막 보고 기준 비상정지·오류로 표시 |
| [status_unlocalized.json](status_unlocalized.json) | 온라인 주행 중이지만 위치 미확정. 마지막 좌표를 현재 위치로 표시하지 않음 |
| [status_estop_error.json](status_estop_error.json) | 최신 보고에서 비상정지와 CRITICAL 로봇 오류를 표시 |

위 세 예외 장면은 GUI 모의 표시 확인용입니다. 실제 로봇 상태를 나타내지 않습니다.

## 질문별로 볼 필드

### `PAUSED`는 어디에 나타나나요?

`mode`입니다. 값은 `OFF`(꺼짐·정지됨) · `RUNNING` · `PAUSED` · `STOPPING`(정지 요청 중) 넷입니다.

- `PAUSED`: 새 작업은 로봇에 내보내지 않고, 이미 `DISPATCHED`·`RUNNING`인 작업은 끝까지 진행합니다. 그래서 `PAUSED`여도 `tasks`에 `RUNNING` 작업이 있을 수 있습니다.
- `STOPPING`: 대기·실패 작업을 취소하고, 로봇 위 작업이 끝나면 `OFF`가 됩니다.

### 복구 승인 대기는 어디에 나타나나요?

**두 갈래**이고, 화면이 보낼 곳도 다릅니다.

| 무엇을 기다림 | 필드 | 사용자 조작 보낼 곳 |
|---|---|---|
| 이동 로봇 작업 결정 | `blocked_task_ids`에 `task_id`가 있음. 그 작업의 `state` = `BLOCKED`, 이유는 `fail_reason` | E: `eyetoarm/agent/command`에 `RETRY` 또는 `CANCEL` + `task_id` |
| 너트 상자 비우기 | 너트 셀(`slot_id` = `CELL_NUT`)의 파레트 `state` = `FULL_WAITING`(`fill` = `FULL`). `place_table`의 `NUT`은 `active` = `false` | 사람이 너트 상자를 비운 뒤 E: `eyetoarm/agent/command`에 **`EMPTY_BIN` + `part_class` = `NUT`** → 개수 0, 너트 표 다시 켜짐 |
| 분류 팔 잠금 복구 | `arm_lock_waiting_user` = `true`, 원인은 `arm_lock_cause` | 지금처럼 TCP 서버 → C 실행 관리자 `RECOVER` (E는 보여 주기만) |

`EMPTY_BIN`은 E 제안 이름입니다(12/2 안건 #21, 「임시안으로 진행」). 다른 이름·형식이 좋으면 알려 주세요. 응답 거절 이유: `UNKNOWN_PART_CLASS`, `NOT_FIXED_BIN`(볼트처럼 파레트째 바꾸는 상자), `BAD_STATE`. 너트 상자는 꽉 차기 전에도 비울 수 있습니다.

`fail_reason` 값:

| 값 | 뜻 | 화면 안내 예 |
|---|---|---|
| `NODE_UNREACHABLE` 등 | 로봇이 보낸 VDA 오류 이름(EA-04 A 회신) | 「로봇이 목적지에 가지 못함 — 재시도/취소」 |

(`NUT_SWAP_NEEDS_USER`는 2026-12-04에 없어졌습니다. 너트를 운반하지 않으므로 너트 교체 작업이 생기지 않습니다.)

`arm_lock_cause` 값(EA-01, C `get_run`): `USER_E_STOP` · `HOLDING_AT_HOME` · `PURGE_FAILED` · `STOP_UNCONFIRMED` · `HOME_FAILED` · `GRIPPER_JAMMED`.

「오류/확인 필요」 표시는 `blocked_task_ids`가 비어 있지 않거나, `state` = `FAILED`인 작업이 있거나, `arm_lock_waiting_user`가 `true`일 때 켜면 됩니다.

### 작업 실패는 어디에 나타나나요?

`tasks[]`의 `state`와 `fail_reason`입니다.

- 실패하면 먼저 `FAILED`가 되고, 다음 판단 주기(1 s)에 `BLOCKED`로 바뀌어 `blocked_task_ids`에 들어갑니다(12/6 자동 복구 전까지는 모두 사용자 결정). `PAUSED` 중이어도 같습니다(2026-12-03 고침, 전에는 `RUNNING`이 될 때까지 `FAILED`로 남았음).
- `STOPPING` 중에는 파레트를 붙이기 전에 실패한 작업은 `CANCELED`, 파레트를 든 채 실패한 작업은 `BLOCKED`(사용자 복구)가 됩니다.
- `FAILED`는 한 주기만 보일 수 있으니 화면은 `FAILED`도 「확인 필요」로 표시해 주세요.
- `attempts`/`max_attempts`로 몇 번째 시도인지, `order_id`(`task_id#시도`)로 VDA `orderId`를 알 수 있습니다.
- `tasks`에는 열린 작업과 최근 몇 초 안에 끝난 작업만 들어 있습니다. 실패 이력을 오래 보여 주려면 화면이 따로 쌓아 두어야 합니다.

## 그 밖에 화면에서 쓸 것

- **상자 개수:** `pallets[].bins[].count` / `max_count`, 상자 채움 정도는 `bins[].fill`(`NORMAL` · `NEAR_FULL` · `FULL`), 파레트 채움은 `pallets[].fill`(가장 찬 상자). 파레트가 옮겨져도 개수가 따라갑니다. 볼트 파레트는 `bins`가 둘(`BOLT_A`·`BOLT_B`), 너트 셀은 하나(`NUT`)입니다.
- **쓰는 파레트·대기 파레트:** 셀(`CELL_1`·`CELL_2`)에서 `state` = `ACTIVE`가 지금 놓는 파레트, `STAGED`가 다음에 쓸 빈 파레트입니다.
- **파레트 위치:** `slot_id`(로봇 위면 빈 값이고 `on_robot_serial`에 로봇 이름).
- **분류 팔이 어느 상자에 놓는지:** `place_table[]`. `active` = `false`인 종류는 지금 놓을 상자가 없음(교체 중).
- **교대 구역:** 셀 자리마다 하나(`HZ_CELL_1`·`HZ_CELL_2`). `zone_locks[].holder`(`NONE` · `ARM` · `AMR`).

## 아직 정하지 않은 것

- 계획 경로·다음 지점: VDA `order`에서 읽을지, E 상태에 넣을지(EC-03, C와 협의).
