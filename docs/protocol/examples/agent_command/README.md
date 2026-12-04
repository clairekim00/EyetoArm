# `SET_MAX_COUNT`·`EMPTY_BIN` 명령 예시 (EC-04, 12/2 안건 #21)

담당자 C의 EC-04 회신(2026-12-01) 요청으로 E가 만든 예시입니다. 대시보드에서 부품 종류별 상자 최대 개수(= 「꽉 참」)를 바꿀 때 씁니다.

- **필드:** [`AgentCommand.srv`](../../../../robot_ws/src/eyetoarm_interfaces/srv/AgentCommand.srv)와 같습니다. 요청은 `---` 위, 응답은 아래입니다.
- **토픽:** 요청은 `eyetoarm/agent/command`(대시보드 → E), 응답은 `eyetoarm/agent/command_reply`(E → 대시보드). QoS 1, retain 없음(EC-01 C 회신).
- **안 쓰는 필드:** `task_id`·`flag`는 `SET_MAX_COUNT`에서 쓰지 않습니다. 예시에는 전체 모양을 보이려고 넣었고, 빼고 보내도 E가 기본값으로 채웁니다.

## 파일

| 파일 | 내용 |
|---|---|
| [set_max_count_request.json](set_max_count_request.json) | 볼트 A의 최대 개수를 8로 바꾸는 요청 |
| [set_max_count_reply_ok.json](set_max_count_reply_ok.json) | 받아들임 |
| [set_max_count_reply_over_limit.json](set_max_count_reply_over_limit.json) | 거절: 담당자 D가 정한 상한을 넘음 |
| [empty_bin_request.json](empty_bin_request.json) | 사람이 너트 상자를 비운 뒤 「개수 0」(`EMPTY_BIN`, 2026-12-04 추가) |
| [empty_bin_reply_ok.json](empty_bin_reply_ok.json) | 받아들임 |

## 거절 이유(`reason`)

| 값 | 언제 |
|---|---|
| `OVER_LIMIT` | `max_count`가 담당자 D가 준 상자 크기 상한보다 큼. 상한은 아직 안 정해져서, 정해지기 전까지는 나오지 않음 |
| `BAD_VALUE` | `max_count`가 0 |
| `UNKNOWN_PART_CLASS` | `part_class`가 `BOLT_A` · `BOLT_B` · `NUT`가 아님 |
| `BAD_COMMAND` | `command`를 모름, 필드 형식이 틀림 |

화면이 입력 칸에서 1 ~ 상한으로 미리 막으면 `OVER_LIMIT`·`BAD_VALUE`는 거의 볼 일이 없습니다.

## 함께 정하자고 하신 것 (E 제안)

| 질문 | E 제안 |
|---|---|
| 부품 종류별인지 | **종류별** 하나씩입니다. 같은 종류의 상자는 크기가 같아서, 파레트를 바꿔 새로 들어오는 상자에도 같은 값을 씁니다 |
| 실행 중 바꿔도 되는지 | **됩니다.** `OFF`·`PAUSED`일 때도 받습니다. 새 값이 지금 개수보다 작거나 같으면 그 상자는 바로 `FULL`이 되어 교체를 시작합니다(운전 중일 때). 볼트는 파레트 하나에 A·B 상자가 같이 있어, 한 종류만 차도 파레트째 바뀝니다(12/2 팀 회의) |
| 상태 스냅샷에 언제 보이는지 | 받아들인 즉시 적용하고, 바로 다음 `eyetoarm/agent/status`(바뀔 때 발행)의 `pallets[].bins[].max_count`·`near_full_count`·`fill`에 보입니다. 응답보다 상태가 먼저 올 수도 있습니다 |

- **기준 값은 E 상태 하나:** 화면은 입력 칸의 값을 따로 들고 있지 말고, 상태 스냅샷의 `max_count`를 표시해 주세요. 응답이 `accepted: true`여도 표시는 상태로 바뀌는 것을 기다리면 됩니다(시작·정지와 같은 방식).
- **「꽉 참에 가까움」도 같이 바뀝니다:** `near_full_count`는 담당자 D 값이 있으면 그 값(새 최대 이하로), 없으면 `max_count - 3`(최소 1)으로 E가 다시 계산합니다.
- **같은 요청 다시 보내기:** 응답을 못 받아 다시 보낼 때는 같은 `request_id`를 쓰면, E는 다시 적용하지 않고 처음 응답을 그대로 보냅니다.
- **E 재시작:** 바꾼 최대 개수는 E 상태 파일에 남아, E가 다시 켜져도 그대로입니다(2026-12-02부터, E 상세설계 §9). 다시 켜진 E는 운전 상태 `PAUSED`로 시작하니 화면에서 `RESUME`을 보내 주세요. 화면은 재접속 때 상태 스냅샷의 `max_count`를 보고, 원하는 값과 다를 때만 다시 보내면 됩니다. `status_seq`는 재시작 뒤에도 줄지 않습니다.

## `EMPTY_BIN` (너트 상자 「개수 0」, 2026-12-04 추가)

너트는 운반하지 않습니다(12/2 팀 회의 N3). 너트 상자가 꽉 차면 E는 너트 셀(`CELL_NUT`)의 파레트를 `FULL_WAITING`으로 두고 너트 표를 끕니다(`place_table` `NUT` `active` = `false`). 사람이 상자를 비운 뒤 화면에서 `EMPTY_BIN`을 보내면 E가 개수를 0으로 하고 너트 표를 다시 켭니다(너트 세대 +1 → C도 0부터 셈).

- **필드:** `command` = `EMPTY_BIN`, `part_class` = `NUT`. `task_id`·`flag`·`max_count`는 쓰지 않습니다.
- **거절 이유:** `UNKNOWN_PART_CLASS`(모르는 종류), `NOT_FIXED_BIN`(볼트처럼 파레트째 바꾸는 상자), `BAD_STATE`.
- **언제:** 꽉 차기 전에도 받습니다(비우고 싶을 때 언제든).
- **이름은 E 제안입니다**(12/2 안건 #21 「임시안으로 진행」). 다른 이름·형식이 좋으면 알려 주세요.
