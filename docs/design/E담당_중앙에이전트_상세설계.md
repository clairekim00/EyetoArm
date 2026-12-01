# E 담당 중앙 에이전트 상세설계

문서 버전 0.1 · 설계 초안 · 2026-12-01

버전 규칙: 새 날짜의 변경을 처음 반영할 때 버전을 올리고, 같은 날짜의 추가 수정은 그 버전을 유지합니다.

| 버전 | 날짜 | 변경 |
|---|---|---|
| 0.1 | 2026-12-01 | 첫 초안. 4주차 「조사와 기반」(11/30~12/2) E 항목 중 **상태·작업 모델 설계**와 **규칙 기반 배정 설계** 초안(§4~§7). 계획 문서 v2.4 기준. 이 문서의 내용은 모두 **제안**이며, 계획 문서에서 이미 확정된 것은 「확정」과 근거 절을 함께 적음 |
| 0.1 (코드 확인) | 2026-12-01 | main `9077f8a`의 C 실행 관리자 코드 확인 반영: §4.2에 `get_run` 지금 모습과 `e_stop_latched`·`recovery_required` 필드, §4.4에 개수 발행 코드가 없음과 **너트에는 C 상자 도착 확인이 없음**(근거 결정은 협업 요청 EA-03), 팀 회의 결정 너트 개수 기본값 10개, §11 담당자 A 줄 |
| 0.1 (메시지 초안) | 2026-12-01 | §3.1 E가 내는 메시지·서비스 초안 추가(`eyetoarm_interfaces`에 9개 파일, 빌드 확인). 이름·필드는 §4·§5, 협업 요청 EX-01·EC-01·EC-03 그대로이고 `BinInfo.msg` 하나를 더함 |

기준 문서: [시스템 계획](../architecture/시스템_아키텍처_및_프로젝트_계획.md) §2.1(분류 팔 상태의 주인·복구 승인 규칙), §2.8~§2.8.3, §3 「4~5주차 담당 확정」, §8·§9, §10.6.

## 1. 목적과 범위

중앙 에이전트는 분류 팔과 이동 로봇의 상태를 모아 **무엇을 언제 옮길지 정하고, 실패하면 복구를 결정**합니다(계획 §2.8 범위 1번). 이 문서는 그 판단에 쓰는 자료 구조(상태 모델)와 작업 단위(작업 모델), 판단 규칙의 첫 초안입니다.

범위 밖: 주행·도킹(담당자 B, 인식·주행), 지도·자리 좌표와 상자 교체 기준값(담당자 D, 지도·좌표), 로봇 쪽 VDA 연결부와 분류 팔 실행(담당자 A, 로봇 실행), MQTT 중계와 화면(담당자 C, 통신·화면).

## 2. 전제 (계획 문서에서 확정된 것)

| 전제 | 근거 |
|---|---|
| 이동 로봇 1대로 시작. 2대는 1대 통합 뒤 정함 | §2.8 값 미결 표 |
| 파레트 가안: 볼트 상자 A·B가 한 파레트, 너트 상자가 다른 파레트 | §2.8 값 미결 표 |
| E ↔ 분류 팔은 ROS 2(C 실행 관리자 서비스·조회)만. TCP·VDA는 안 씀 | §2.1 「분류 팔 상태의 주인」 |
| E ↔ 이동 로봇은 VDA 5050 3.0.0 over MQTT(`mosquitto`, `paho-mqtt`). `order`·`state` 우선 | §2.8.1 |
| 분류 팔 상태(실행·잠금·잠금 원인·시도 횟수)의 주인은 C 실행 관리자. E는 읽기만 하고 명령은 C 서비스로 | §2.1 |
| 상자 개수의 근거는 C 「상자 도착 확인」. 파레트 단위로 들고 다니는 것은 E 파레트 등록부 | §2.8 범위 3번 |
| 상자별 최대 개수·「꽉 참」·「꽉 참에 가까움」 기준값은 담당자 D가 정함. E는 그 값으로 판단 | §2.8 값 미결 표 |
| 교대 구역 잠금의 주인은 E. 기본 분류 팔 우선, 「꽉 참에 가까움」이면 이동 로봇 우선 | §2.8.2 |
| 복구 기본은 사용자 `RECOVER`. 자동 복구 스위치(기본 끔)를 켜면 자동 허용 종류만 잠금당 1회 | §2.1 「복구 승인 규칙」 |
| 물류 연동은 사용자 「시작」 한 번 승인 아래 E가 지시를 스스로 냄. 사용자는 언제든 멈추거나 끔 | §2.1 작업별 실행 승인 |
| 시간 기록은 로봇 동작은 시뮬 초 + 실제 초·배율, 처리량은 실제 초 | §10.6 |

## 3. 구조 (제안)

```text
 입력 어댑터                     판단 (순수 함수)              출력 어댑터
┌────────────────────┐        ┌──────────────────┐        ┌────────────────────────┐
│ C get_run 조회     │──┐     │                  │   ┌───▶│ VDA order (MQTT)       │
│ C 상자 개수 토픽    │──┤     │  decide(world,   │   │    │ C 서비스(복구·계획 수정)│
│ VDA state (MQTT)   │──┼──▶ 세계 상태 ──▶ now)  │───┼───▶│ 현재 놓을 상자 표 발행  │
│ VDA connection     │──┤   (§4)        → 결정 목록 │   │    │ 교대 구역 잠금 상태 발행│
│ 화면 시작·정지·스위치│──┘     │                  │   └───▶│ 이벤트 기록(jsonl)      │
└────────────────────┘        └──────────────────┘        └────────────────────────┘
```

- **노드 하나, 판단은 한 스레드.** 입력은 콜백에서 세계 상태에 반영만 하고, 판단은 주기 tick(제안 1 s, 시뮬 시계)과 중요한 사건(작업 완료·실패, 개수 변화, 잠금 요청) 때 실행합니다. 같은 세계 상태에 두 판단이 동시에 돌지 않게 하기 위함입니다.
- **판단은 순수 함수** `decide(world, now) -> list[Decision]`로 둡니다. ROS·MQTT 없이 단위 시험으로 시나리오(상자 참, 로봇 끊김, 충전 등)를 검사할 수 있습니다.
- 위치(제안): ROS 패키지 `robot_ws/src/central_agent/`(노드·어댑터), 판단·모델은 ROS 의존 없는 파이썬 모듈로 같은 패키지 안에 둡니다. 이동 로봇 패키지(`amr_*`, 담당자 A)와 분리합니다.

### 3.1 E가 내는 메시지·서비스 (초안)

파일은 `robot_ws/src/eyetoarm_interfaces/`에 두었습니다(빌드 확인 2026-12-01). 이 패키지는 분류 팔 쪽과 같이 쓰므로, 여기에 둘지 담당자 A에게 확인합니다(협업 요청 EA-06). 안 되면 `central_agent_interfaces` 패키지를 따로 만듭니다. 이름은 모두 제안입니다.

| 이름(제안) | 형식 | 방향 | 내용 | 근거 |
|---|---|---|---|---|
| `/central_agent/place_table` | `msg/PlaceTable` (`PlaceTableEntry[]`) | E → 담당자 A·B·D | 세대 번호, 부품 종류별 상자(`active=false`면 교체 중). 1 s마다 다시 발행, 3 s 못 받으면 오래됨 | §4.7, EX-01 |
| `/central_agent/zone_lock` | `srv/ZoneLock` | 분류 팔·이동 로봇 연결부 → E | `ACQUIRE`/`RELEASE`. 같은 `lease_id`로 `ACQUIRE`하면 임대 연장. 거절 사유 `QUEUED`·`HELD_BY_OTHER`·`UNKNOWN_ZONE`·`LEASE_MISMATCH`·`AGENT_OFF` | §4.6·§7, EX-01 |
| `/central_agent/zone_lock_state` | `msg/ZoneLockState` | E → 모두 | 보유자·임대 끝·우선 쪽·대기 줄 | §4.6 |
| `/central_agent/command` | `srv/AgentCommand` | 화면 → E | `START`·`PAUSE`·`RESUME`·`STOP`·`SET_AUTO_RECOVERY`·`RETRY`·`CANCEL`. 응답에 바뀐 `mode`·`run_id` | §4.1, EC-01 |
| `/central_agent/status` | `msg/AgentStatus` (`AgentTask[]`·`PalletInfo[]`(`BinInfo[]`)·`ZoneLockState[]`) | E → 화면 | 운전 상태, 작업 목록, 파레트 등록부와 상자별 개수·채움 정도, 잠금, 사용자 결정 대기(`blocked_task_ids`·`arm_lock_waiting_user`·`arm_lock_cause`) | §4·§5·§10, EC-03 |

- **시각:** 모든 `*_stamp_ns`·`lease_until_ns`는 SIM_TIME ns입니다(기존 `SortPart`와 같음). 시뮬이 멈추면 임대도 멈춥니다. `AgentStatus`에만 평가용 `wall_ns`를 더 둡니다.
- **문자열 상수:** 상태·종류 값은 기존 메시지처럼 문자열로 둡니다. 서비스 명령 이름은 상수(`AgentCommand.START` 등)로도 넣었습니다.
- **QoS 제안:** 놓을 상자 표와 잠금 상태는 reliable·transient local·depth 1입니다. 늦게 켜진 쪽도 마지막 값을 바로 받습니다.
- **`BinInfo.msg`를 더한 이유:** 상자별 개수·기준값·채움 정도를 파레트 안에 담기 위해서입니다. 너트 `full_count` 기본값 10(팀 회의 2026-12-01)도 여기로 나갑니다.
- **아직 넣지 않은 것:** 이동 로봇 요약(위치·배터리·이용 가능 상태)입니다. 화면이 VDA `state`를 직접 읽을지 E가 요약해 줄지는 EC-03 회신을 보고 정합니다. E가 **받는** 것(개수 토픽, `get_run` 확장, 복구·계획 수정 서비스)은 담당자 A의 몫이라 만들지 않았습니다.

## 4. 상태 모델 (세계 상태)

E가 들고 있는 모든 상태입니다. **E가 주인인 것**과 **남의 것을 비춰 둔 것(읽기 전용 사본)**을 구분합니다. 사본에는 항상 마지막 수신 시각을 두고, 오래되면 판단에 쓰지 않습니다.

| 묶음 | 주인 | 출처 |
|---|---|---|
| 에이전트 운전 상태 (§4.1) | E | 화면 명령 |
| 분류 팔 사본 (§4.2) | C 실행 관리자 | `get_run` 조회(넓힌 것) |
| 이동 로봇 사본 (§4.3) | 이동 로봇(담당자 A 연결부) | VDA `state`·`connection` |
| 파레트 등록부 (§4.4) | **E** | C 개수 + E 작업 결과 |
| 자리 표 (§4.5) | 자리 목록·좌표는 D, 점유는 **E** | D 설정 파일 + E 작업 결과 |
| 교대 구역 잠금 (§4.6) | **E** | E |
| 현재 놓을 상자 표 (§4.7) | **E** | E |
| 작업 목록 (§5) | **E** | E |

### 4.1 에이전트 운전 상태

| 필드 | 값 | 설명 |
|---|---|---|
| `mode` | `OFF` / `RUNNING` / `PAUSED` / `STOPPING` | `OFF`: 물류 연동 꺼짐(분류 팔은 교대 구역 단독 사용, §2.8 「중앙 에이전트가 없을 때」). `RUNNING`: 사용자 시작 승인 상태. `PAUSED`: 새 작업을 내지 않고 진행 중 작업은 끝냄. `STOPPING`: 진행 중 작업 취소 요청 뒤 `OFF`로 |
| `auto_recovery` | bool, 기본 `false` | 자동 복구 스위치(§2.1) |
| `auto_recovery_used` | int | 이번 실행에서 쓴 자동 복구 수. 상한은 정할 것 |
| `run_id` | 문자열 | 사용자 시작마다 새로. 기록·평가 묶음 단위 |

`mode` 전이: `OFF —시작→ RUNNING —일시정지→ PAUSED —재개→ RUNNING`, `RUNNING|PAUSED —정지→ STOPPING —진행 작업 없음→ OFF`. 시작·정지 명령 형식은 담당자 C와 정할 계약(§2.8 계약 미결 「물류 연동 시작·정지 명령과 상태」).

### 4.2 분류 팔 사본 (읽기 전용)

C 실행 관리자 `get_run`을 넓힌 조회에서 읽습니다. 지금 `GetSortRun.srv` 응답은 `active`·`sort_job_id`·`run_epoch`·`purge_required`뿐이므로, 아래 「추가 요청」 필드는 담당자 A(로봇 실행)에게 요청할 항목입니다(§2.8 계약 미결 「`get_run`의 잠금·원인 필드」).

| 필드 | 지금 있음? | 쓰는 곳 |
|---|---|---|
| `active`, `sort_job_id`, `run_epoch` | 있음 | 분류 중인지, 실행 바뀜 감지 |
| `locked`, `lock_cause`, `lock_id` | 추가 요청 | 복구 판단(§8). `lock_id`는 「잠금당 1회」를 세는 열쇠 |
| `auto_recovery_allowed` | 추가 요청 | C가 §2.1 표로 판정한 값. E는 다시 판정하지 않고 이 값을 따름 |
| `recovery_attempts` | 추가 요청 | 이 잠금에서 시도한 수 |
| `in_handover_zone` / `holding_part` | 추가 요청 | 잠금을 넘길 수 있는지(§7, 「든 채 넘기지 않음」) |
| `e_stop_latched`, `recovery_required` | 추가 요청 | 잠금 종류 구분. `e_stop_latched`는 TCP 서버가 이미 기다리는 이름(`tcp_server.py:187`) |
| `last_seen` | E가 붙임 | 오래됨 판정 |

**지금 코드 확인 (main `9077f8a`, 2026-12-01).** 서비스는 `/c_sort_goal_receiver/get_run`(`sort_manager.py:139`·389행)입니다. 잠금 상태는 C 실행 관리자 안에 `_estop_latched`·`_recovery_required`·`_purge_required`·`_run_paused`로 이미 있지만 응답에는 `purge_required`만 나옵니다. `_estop_latched` 하나가 「사용자 비상 정지」와 「부품을 쥔 채 HOME」(`_latch_if_holding`) 두 원인을 함께 나타내므로, `lock_cause`로 원인을 나누지 않으면 §2.1의 자동 허용 판정을 할 수 없습니다. 원인 코드 후보는 협업 요청 EA-01 표입니다. 조회 클라이언트 예시는 `run_control_client.py:24`.

### 4.3 이동 로봇 사본 (읽기 전용, VDA `state`에서)

| 필드 | VDA 3.0 출처 | 비고 |
|---|---|---|
| `serial` | `serialNumber` | 지금은 1대 |
| `connection` | `connection` 토픽 `connectionState` | `ONLINE`/`OFFLINE`/`CONNECTIONBROKEN` |
| `order_id`, `order_update_id` | `orderId`, `orderUpdateId` | 내 작업과 짝 맞추기 |
| `last_node_id`, `driving` | `lastNodeId`, `driving` | 진행 정도 |
| `pose` | `mobileRobotPosition` `x`·`y`·`theta`·`localized` | 화면·오류 판단 |
| `soc`, `charging` | `powerSupply.stateOfCharge`, `.charging` | §2.8.1 배터리 줄 |
| `action_states` | `actionStates[]` `actionId`·`actionStatus` | 작업 완료·실패 판정(§5.4) |
| `errors` | `errors[]` `errorType`·`errorLevel` | `FATAL`이면 작업 실패 처리 |
| `estop` | `safetyState.activeEmergencyStop` | 비상 정지면 새 작업 안 냄 |
| `last_state_at` | E가 붙임(시뮬·실제 시각 둘 다) | 오래됨 판정 |
| `carrying` | **E 기록** | 붙인 파레트 id. VDA `loads`에 실을지는 정할 것(§2.8 범위 3번) |

E가 만드는 **이용 가능 상태**(파생값, 배정에 씀):

| 파생 상태 | 조건(위에서부터 먼저 맞는 것) |
|---|---|
| `OFFLINE` | `connection ≠ ONLINE` 또는 `state`가 오래됨 |
| `FAULT` | `estop` 또는 `FATAL` 오류, 또는 `localized = false` |
| `CHARGING` | `charging = true` |
| `BUSY` | 내 작업이 이 로봇에 `DISPATCHED`/`RUNNING` |
| `LOW_BATTERY` | `soc < 낮음 기준`(히스테리시스, §6.3) |
| `IDLE` | 나머지 |

### 4.4 파레트 등록부 (E 주인)

```text
Pallet { pallet_id, kind: BOLT | NUT, location: SlotRef | OnRobot(serial),
         state, bins: [Bin] }
Bin    { bin_id, part_class: BOLT_A | BOLT_B | NUT, color, count, count_seq }
```

`bin_id`는 Gazebo 모델 이름(`sort_bin_bolt_a` 등)과 파레트 번호를 묶은 것으로 제안합니다(예: `P1/sort_bin_bolt_a`). 파레트를 바꿔 넣으면 같은 색 상자가 둘이 되므로 색만으로는 구분이 안 됩니다(§2.8.3).

**파레트 상태:**

| 상태 | 뜻 |
|---|---|
| `EMPTY_READY` | 빈 상자, 대기 자리에 있음 |
| `STAGED` | 빈 상자, 분류 셀 옆 예비 자리에 미리 옮겨 둠(§2.8.2 1단계) |
| `ACTIVE` | 분류 셀 자리에 있고 「현재 놓을 상자 표」에 올라 있음. 개수가 오르는 유일한 상태 |
| `FULL_WAITING` | 표에서 내림(꽉 참 또는 교체 시작). 운반 대기 |
| `IN_TRANSIT` | 이동 로봇 위 |
| `AT_DRAIN` | 비우는 곳에 있음 |
| `EMPTIED` | 비운 뒤 개수 0으로 되돌림 → `EMPTY_READY`로 |

**개수 반영 규칙:**

1. C가 상자 도착 확인마다 `(bin_id 또는 part_class, count, seq)`를 발행합니다(형식은 §2.8 계약 미결 「상자 개수 기록 자료형·토픽 이름」).
2. E는 `seq`가 마지막보다 클 때만 반영합니다(중복·순서 뒤바뀜 방지).
3. 개수는 `ACTIVE` 파레트의 상자에만 더합니다. `ACTIVE`가 아닌 상자에 개수가 오면 **이상 사건**으로 기록하고 반영하지 않습니다(옛 세대 표로 놓은 경우 등).
4. 파레트가 움직이면 개수는 등록부에서 파레트를 따라갑니다. 비운 뒤 0으로 되돌림은 제안(§2.8 값 미결 「비우는 곳과 비운 뒤 개수 기록 처리」).

**지금 코드 확인 (main `9077f8a`, 2026-12-01).**

- **볼트:** C의 도착 확인은 실행기 `gazebo_sort_executor.py:763~766`(`_wait_for_bin` → `bin_arrival` 사건)이고, 그 뒤 `sort_manager.py:557~565`가 결과 `SUCCEEDED`를 돌려줍니다. 개수 발행은 이 시점에 새로 넣어야 합니다.
- **상자별 개수를 세거나 발행하는 코드는 아직 없습니다.** 사건은 jsonl 기록(`SortEventLog`)에만 남고, 대시보드 수량은 모의 집계입니다.
- **너트에는 C 「상자 도착 확인」이 없습니다.** 실행기는 `PICK_PLACE`·볼트 목표만 받고(`gazebo_sort_executor.py:475`), B가 보내는 너트 `PASS_THROUGH` 목표는 `UNSUPPORTED_GOAL_KIND`로 실패합니다. 너트는 벨트 끝 주황 상자로 떨어지고 공급기(`gazebo_part_feeder.py` `BIN_REGIONS`)가 지울 뿐입니다. 따라서 위 규칙 1(C 도착 확인이 근거, 계획 §2.8 범위 3번)으로는 너트 파레트의 꽉 참을 알 수 없습니다. 근거를 무엇으로 할지는 협업 요청 EA-03 「새 질문」(① 공급기 감지 인정 / ② `PASS_THROUGH` 결과로 셈 / ③ 공급 수로 어림)에서 담당자 A가 정합니다. 정해질 때까지 너트 파레트 교체는 사용자 지시로만 합니다.
- **팀 회의 결정(2026-12-01): 너트 개수 기본값 10개.** E는 너트 상자의 「꽉 참」 기준 기본값으로 10을 씁니다(담당자 D가 기준값을 정하면 그 값을 따름).

**채움 정도(파생값):** `D 기준값`으로 `NORMAL` / `NEAR_FULL` / `FULL`. 파레트의 채움 정도는 그 파레트 상자 중 **가장 찬 것**으로 봅니다(볼트 A·B가 한 파레트이므로 한쪽만 차도 파레트 교체가 필요).

### 4.5 자리 표

| 필드 | 설명 |
|---|---|
| `slot_id` | 예: `CELL_BOLT`, `CELL_NUT`, `STAGE_BOLT`, `STAGE_NUT`, `STORE_1..n`, `DRAIN`, `CHARGER_1`, `PARK` |
| `kind` | `CELL`(분류 셀 자리) / `STAGE`(예비) / `STORE`(대기) / `DRAIN`(비우는 곳) / `CHARGER` / `PARK` |
| `vda_node_id` | VDA `order` node로 쓸 이름 |
| `in_handover_zone` | 교대 구역 안인지 → 들어갈 때 잠금 필요 |
| `occupied_by` | 파레트 id 또는 없음(E 기록) |
| `reserved_by` | 작업 id 또는 없음(두 작업이 같은 자리를 겨누지 않게) |

자리 목록·좌표·VDA node 이름은 담당자 D의 창고 배치·지점 그래프에서 받습니다(§8 표 12/3~12/6). E는 설정 파일로 읽고 점유·예약만 바꿉니다. 빈 공간 확인을 감지로 할지는 정할 것(§2.8.2 5단계) — 초안은 **자리 표만** 씁니다.

### 4.6 교대 구역 잠금 (E 주인)

```text
ZoneLock { zone_id, holder: NONE | ARM | AMR(serial), lease_id, granted_at,
           lease_until, waiting: [ARM | AMR] }
```

- 들어가는 쪽이 요청 → E가 허가 → 다 쓰면 반납. 허가에는 `lease_id`를 줍니다.
- **임대 시간**(`lease_until`)을 둬서, 잠금을 쥔 쪽이 끊기면 영원히 막히지 않게 합니다. 끝난 뒤에도 바로 남에게 주지 않고 **그쪽이 구역 밖임을 확인한 뒤** 넘깁니다(팔: `in_handover_zone = false`, 로봇: 자리·위치). 확인이 안 되면 사용자 복구로 넘깁니다.
- 조회 형식(서비스 또는 latched 토픽)은 정할 것(§2.8 계약 미결 「교대 구역 잠금 조회」). 분류 팔 쪽 C 실행기와 이동 로봇 연결부가 **같은 조회**를 씀.

### 4.7 현재 놓을 상자 표 (E 주인)

```text
PlaceTable { generation, issued_at, entries: { BOLT_A: Entry, BOLT_B: Entry, NUT: Entry } }
Entry      { bin_id, pallet_id, slot_id, color }
```

- `ACTIVE` 파레트가 바뀔 때만 `generation`을 1 올리고 새로 냅니다(§2.8.3).
- 바뀌지 않아도 주기적으로(제안 1 s) 같은 세대를 다시 냅니다 → 받는 쪽이 「오래됨」을 판정할 수 있게(§2.8 「중앙 에이전트가 없을 때 분류 팔 기본 동작」).
- 어떤 부품 종류의 활성 상자가 없으면(교체 중) 그 항목을 비워 냅니다. 그 부품을 어떻게 처리할지(멈춤/흘려보냄)는 분류 계획 수정안 계약(§2.8 계약 미결)에서 정합니다.

## 5. 작업 모델

### 5.1 작업의 단위: VDA `order` 1건 = 작업 1건

작업을 작게 둬야 실패 지점이 분명하고 재시도가 쉽습니다. 여러 작업을 묶은 것은 **계획**(§5.3)이라 부릅니다.

| 작업 종류 | 뜻 | VDA `order` 모양(제안) |
|---|---|---|
| `MOVE_PALLET` | 파레트를 자리 A에서 B로 | node[A](도킹·붙이기·들기) → edge → node[B](내리기·떼기) |
| `CHARGE` | 충전소로 가서 충전 | node[CHARGER](`startCharging`) |
| `GO_TO` | 빈 몸으로 자리 이동(대기 자리 복귀 등) | node[목표] |

```text
Task { task_id, kind, plan_id, priority, robot (serial | none),
       pallet_id, from_slot, to_slot, needs_zone_lock,
       state, order_id, order_update_id, attempts, max_attempts,
       fail_reason, created_at, dispatched_at, finished_at   # 시각은 시뮬·실제 둘 다 }
```

### 5.2 작업 상태 전이

```mermaid
stateDiagram-v2
    [*] --> PENDING
    PENDING --> ASSIGNED: 로봇 IDLE·배터리 충분·자리 예약됨
    ASSIGNED --> WAIT_LOCK: 교대 구역 자리 포함
    WAIT_LOCK --> DISPATCHED: 잠금 허가
    ASSIGNED --> DISPATCHED: 잠금 불필요
    DISPATCHED --> RUNNING: state.orderId가 내 order와 같음
    DISPATCHED --> FAILED: 수락 시간 초과
    RUNNING --> SUCCEEDED: 마지막 node 도달 + 모든 action FINISHED
    RUNNING --> FAILED: action FAILED / FATAL 오류 / 로봇 끊김
    FAILED --> PENDING: 자동 재시도 허용(§8)
    FAILED --> BLOCKED: 사용자 결정 필요
    BLOCKED --> PENDING: 사용자 재시도
    BLOCKED --> CANCELED: 사용자 취소
    PENDING --> CANCELED: 정지·계획 취소
    SUCCEEDED --> [*]
    CANCELED --> [*]
```

**작업이 끝날 때 E가 바꾸는 것 (한 곳에서만):**

| 사건 | 파레트 등록부 | 자리 표 | 잠금 |
|---|---|---|---|
| `MOVE_PALLET` 붙이기 action `FINISHED` | `location = OnRobot`, `IN_TRANSIT` | from 자리 `occupied_by` 비움 | — |
| `MOVE_PALLET` `SUCCEEDED` | `location = to`, 상태는 계획이 정함 | to 자리 점유, 예약 해제 | 교대 구역 나간 것 확인 뒤 반납 |
| 붙이기 전 `FAILED` | 그대로 | from 그대로, to 예약 해제 | 반납 |
| 붙인 뒤 `FAILED` | `IN_TRANSIT` 유지(**로봇 위에 있다고 봄**) | to 예약 해제 | 로봇 위치가 구역 밖일 때만 반납 |

### 5.3 계획: 파레트 교체 (§2.8.2를 작업으로 풀기)

볼트 파레트를 예로 듭니다(너트도 같음). 자리 이름은 §4.5 예시이며, 실제 셀 주변에 `STAGE` 자리를 둘 수 있는지는 담당자 D의 배치에 달려 있습니다.

| 순서 | 계기 | 작업 | 파레트 상태 변화 |
|---|---|---|---|
| 1 | 파레트가 `NEAR_FULL` | `MOVE_PALLET(STORE_k → STAGE_BOLT)` (빈 파레트 미리 가져다 둠) | 빈 파레트 `EMPTY_READY → STAGED` |
| 2 | 파레트가 `FULL` | (작업 아님) 놓을 상자 표에서 내리고 세대 +1, 잠금 우선순위를 이동 로봇으로 | 찬 파레트 `ACTIVE → FULL_WAITING` |
| 3 | 2 직후 | C에 분류 계획 수정안 전달(형식 정할 것) | — |
| 4 | 교대 구역 잠금 허가 | `MOVE_PALLET(CELL_BOLT → DRAIN)` | `FULL_WAITING → IN_TRANSIT → AT_DRAIN` |
| 5 | 4 성공 | `MOVE_PALLET(STAGE_BOLT → CELL_BOLT)` | 빈 파레트 `STAGED → ACTIVE`, 놓을 상자 표 세대 +1 |
| 6 | 5 성공 | 비우기(시뮬은 개수 0으로) → `MOVE_PALLET(DRAIN → STORE_k)` | `AT_DRAIN → EMPTIED → EMPTY_READY` |

- 계획 문서 §2.8.2 3단계의 「미리 옮겨 둔 빈 파레트로 바로 전환」을 고르면 순서 4·5 사이 분류가 멈추는 시간이 짧아집니다. 이 초안은 그 방식을 기본으로 둡니다.
- 1을 `NEAR_FULL`에서 하는 이유: 꽉 찬 뒤 빈 파레트를 가지러 가면 그동안 분류가 멈춥니다.
- `STAGE` 자리가 없으면 4와 5 사이에 로봇이 빈 파레트를 가지러 갔다 와야 하므로, 그만큼 분류가 멈춥니다(배치 결정을 D와 맞출 것).

### 5.4 VDA 매핑과 판정 (제안, 담당자 A·C와 맞출 것)

- `orderId` = `task_id`, 재시도는 같은 `orderId`가 아닌 **새 `orderId`**(`task_id#attempt`)로 보냅니다. 갱신(`orderUpdateId`)은 이번 범위에서 쓰지 않습니다.
- `actionType` 후보: 붙이기·들기 `pick`, 내리기·떼기 `drop`, 충전 `startCharging`/`stopCharging`. `pick`·`drop`은 VDA 2.x의 미리 정한 동작 이름이며 3.0에서 매개변수를 확인하지 못했습니다(§2.8.1 「확인 못 함」). 최종 이름은 §2.8 계약 미결 「VDA 5050 `actionType` 이름」.
- 모든 action `blockingType = HARD`(움직이면서 붙이지 않음).
- 성공: `lastNodeId == 마지막 node` 이고 이 order의 모든 `actionStatus == FINISHED`.
- 실패: 이 order의 action 하나라도 `FAILED`, 또는 `errorLevel == FATAL`, 또는 `RUNNING` 중 로봇 `OFFLINE`이 기준 시간 넘게 지속.
- 수락 시간 초과: `DISPATCHED` 뒤 기준 시간 안에 `state.orderId`가 바뀌지 않으면 실패(값은 정할 것).

## 6. 판단 규칙 (규칙 기반 배정 초안)

tick마다 아래를 위에서부터 차례로 봅니다. 한 tick에 로봇 1대에 새 작업은 최대 1건.

### 6.1 막는 조건 (하나라도 맞으면 새 작업을 내지 않음)

1. `mode ≠ RUNNING`.
2. 분류 팔 사본 또는 로봇 사본이 오래됨 → 잠금 새 허가도 하지 않음.
3. 로봇 `FAULT` 또는 `OFFLINE`.
4. 사용자 결정 대기(`BLOCKED`) 작업이 그 로봇에 걸려 있음.

### 6.2 우선순위

| 순위 | 작업 | 생기는 조건 |
|---|---|---|
| P0 | 복구 작업 | §8 |
| P1 | 꽉 찬 파레트 빼기·빈 파레트 넣기(§5.3 순서 4·5) | 파레트 `FULL` |
| P2 | 긴급 충전 | `soc < 위험 기준` 이고 운반 중이 아님 |
| P3 | 빈 파레트 미리 가져다 두기(§5.3 순서 1) | 파레트 `NEAR_FULL`, `STAGE` 비어 있음 |
| P4 | 충전 | `LOW_BATTERY` |
| P5 | 비운 파레트 되돌리기(§5.3 순서 6) | `AT_DRAIN` |
| P6 | 대기 자리로 | 할 일 없음, 로봇이 교대 구역 안에 있음 |

같은 순위면 먼저 생긴 작업부터. 이동 로봇이 2대가 되면 「작업 시작 자리까지 가장 가까운 IDLE 로봇」을 붙입니다(지금은 1대라 배정은 사실상 순서 정하기).

### 6.3 배터리 규칙

- 낮음·회복 기준은 `ts_power` 방식의 히스테리시스(참고값 30 % / 60 %, 정할 것, §2.8 값 미결).
- 새 `MOVE_PALLET`를 맡기기 전에 **예상 소모**(경로 길이 × 주행 소모 + 시간 × 정지 소모)를 더해 끝난 뒤 잔량이 위험 기준보다 높을 때만 맡깁니다. 경로 길이는 D의 지점 그래프로 어림합니다.
- 운반 중 낮음이 되면 **그 운반은 끝내고** 충전(파레트를 든 채 충전하러 가지 않음). 정할 것: §2.8 값 미결 「운반 중 잔량 부족 시 처리」.
- `CHARGE`는 `charging = true`이고 잔량이 회복 기준을 넘으면 `stopCharging`으로 끝냅니다.

## 7. 교대 구역 잠금 규칙

1. 기본은 분류 팔 우선. 어떤 파레트라도 `NEAR_FULL` 이상이면 이동 로봇 우선(§2.8.2).
2. 우선 쪽이 바뀌어도 **쥔 쪽에게서 빼앗지 않습니다.** 분류 팔은 들고 있는 한 건을 마치고 구역을 나간 뒤 반납합니다(§2.8.2 지켜야 할 조건). E는 기다리는 줄에서 우선 쪽에 다음 허가를 줍니다.
3. 이동 로봇 우선일 때 분류 팔이 계속 요청하면, 이동 로봇 작업이 `ASSIGNED` 상태인 동안에는 분류 팔에 새 허가를 주지 않습니다(굶음 방지).
4. 잠금을 쥔 쪽의 사본이 오래되면 허가를 그대로 두고 사용자 복구로 넘깁니다(누가 구역 안에 있는지 모르므로 자동으로 넘기지 않음).

## 8. 복구 모델

### 8.1 분류 팔 잠금 (§2.1 「복구 승인 규칙」 그대로)

| 조건 | E 동작 |
|---|---|
| `auto_recovery = false` | 기록하고 화면에 「사용자 승인 대기」. 아무것도 보내지 않음 |
| 켜짐, `auto_recovery_allowed = true`, 이 `lock_id`에서 E가 아직 시도 안 함, 전체 상한 미만 | 교대 구역 잠금을 먼저 잡은 뒤(§2.8 계약 미결 「동시 복구」) C 복구 서비스를 「시작한 쪽 = 에이전트」로 1회 호출 |
| 자동 복구 실패 | 스위치와 상관없이 사용자 승인으로 넘김 |
| 그 밖의 원인 | 사용자 전용 |

자동 허용 여부는 **C가 판정한 `auto_recovery_allowed`를 따릅니다.** E가 원인 표를 따로 들고 있으면 두 곳의 판정이 어긋날 수 있기 때문입니다.

### 8.2 이동 로봇 작업 실패 (제안, 계획 문서에 아직 없음 → 담당자 A 결정 필요)

| 실패 | 자동 후보 | 이유·조건 |
|---|---|---|
| 붙이기 전 주행·도킹 실패 | 재시도 1회 | 파레트를 안 들었고 위치를 앎(`localized`). 두 번째 실패면 사용자 |
| 붙이기(`pick`) 실패 | 재시도 1회 | 들지 않은 상태가 확인될 때만 |
| 붙인 뒤 주행 실패 | 사용자 전용 | 파레트를 든 채라 어디에 내릴지 사람 판단 |
| 내리기(`drop`) 실패 | 사용자 전용 | 파레트 위치를 모름 |
| 로봇 `OFFLINE`/`FATAL`/비상 정지 | 사용자 전용 | 상태를 모름. 비상 정지는 사람이 건 것 |
| 위치 잃음(`localized = false`) | 사용자 전용 | 다시 위치 잡기는 사람이 |

모든 자동 시도는 §8.1과 같은 「자동 복구 스위치」와 「실행 전체 상한」을 함께 씁니다.

## 9. 끊김·재시작

- **E가 꺼졌다 켜지면:** 등록부·자리 표·작업 목록·잠금·놓을 상자 표 세대를 바뀔 때마다 파일로 저장(제안: `data/central_agent/state.json`, 원자적 쓰기)하고, 켜질 때 읽은 뒤 VDA `state`·C 조회와 맞춰 봅니다. 맞지 않으면(예: 저장은 `RUNNING`인데 로봇은 order 없음) 그 작업을 `BLOCKED`로 두고 사용자에게 묻습니다. 세대 번호는 재시작해도 줄이지 않습니다.
- **E가 끊기면 다른 쪽은:** 놓을 상자 표·잠금 상태가 「오래됨」이 되어 분류 팔은 새 목표를 받지 않고 기다립니다(§2.8 확정 원칙). 기준 시간은 정할 것 — 제안: 발행 주기 1 s의 3배인 3 s.

## 10. 기록 (평가 §10.6용)

한 줄 한 사건 JSON(`jsonl`) 하나에 모읍니다. 모든 줄에 `run_id`, `sim_time_ns`(`/clock`), `wall_time`, `rtf`(그때 배율)를 넣습니다.

| 사건 | 평가 지표 |
|---|---|
| 작업 상태 바뀜(`task_id`, 이전→다음, 원인) | 운반 성공률, 지시 → 운반 완료 시간 |
| 개수 반영·이상 사건 | 분류 처리량 회귀 확인 |
| 잠금 요청·허가·반납 | 파레트 교체 중 분류 멈춘 시간 |
| 복구 시작·결과(시작한 쪽, 시도 번호, 스위치) | 복구 성공률(§2.8 계약 미결 「복구 기록 필드」와 같게) |
| 충전 배정 지연 | 충전 대기 지연 |

## 11. 다른 담당에게 필요한 것 (12/2까지 계약)

| 받을 곳 | 필요한 것 | 계획 문서 줄 |
|---|---|---|
| 담당자 A(로봇 실행) | `get_run`에 §4.2 「추가 요청」 필드(원인 코드로 비상 정지와 쥔 채 HOME 구분), 복구 서비스의 「시작한 쪽」, 상자 개수 토픽 `(bin_id, count, seq)`(지금 발행 코드 없음), **너트 개수의 근거 결정**, §8.2 이동 로봇 실패 자동 복구 범위 결정 | 계약 미결 「분류 팔 상태 조회·명령 서비스 형식」, 「상자 개수 기록」 |
| 담당자 A·C | `actionType` 이름, `order` 모양(§5.4), `state` 주기, 성공·실패 판정 | 계약 미결 「VDA 5050 `actionType` 이름」 |
| 담당자 C(통신·화면) | 물류 연동 시작·일시정지·정지, 자동 복구 스위치, 사용자 재시도·취소 명령 형식. E가 내는 상태(§4.1, 작업 목록, 파레트 등록부) 중 화면이 읽을 것 | 계약 미결 「물류 연동 시작·정지 명령과 상태」 |
| 담당자 D(지도·좌표) | 자리 목록(§4.5)과 VDA node 이름, `STAGE` 자리를 둘 수 있는지, 상자 교체 기준값, 지점 그래프(거리 어림) | 값 미결 「상자 교체 기준」, §8 D 칸 |
| 담당자 A·B·D | 놓을 상자 표 형식(§4.7) 동의 | 계약 미결 「현재 놓을 상자 표」 |
| 담당자 A(분류 팔)·A(로봇 연결부) | 교대 구역 잠금 요청·허가·반납 조회 형식(§4.6) | 계약 미결 「교대 구역 잠금 조회」 |

## 12. 이 초안에서 정할 것

| 항목 | 초안의 제안 | 결정할 사람 |
|---|---|---|
| 판단 tick 주기 | 1 s(시뮬 시계) | E |
| 놓을 상자 표·잠금 「오래됨」 기준 | 3 s | E, 담당자 A 동의 |
| 작업 수락 시간 초과, 로봇 끊김 허용 시간 | 정할 것(한 번 운반 시간을 잰 뒤) | E |
| `STAGE` 자리 유무 | 있다고 가정 | 담당자 D |
| 이동 로봇 실패 자동 복구 범위(§8.2) | 표대로 | 담당자 A 결정 |
| 자동 복구 실행 전체 상한 | 정할 것(예: 3회) | 담당자 A 결정 |
| 파레트 채움 정도를 가장 찬 상자로 볼지 | 그렇게 봄 | E |
| 상태 저장 파일 위치 | `data/central_agent/state.json` | E |
| 패키지 이름·위치 | `robot_ws/src/central_agent` | E |
