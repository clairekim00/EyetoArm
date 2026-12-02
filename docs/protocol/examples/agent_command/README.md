# `SET_MAX_COUNT` 명령 예시 (EC-04)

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
| 실행 중 바꿔도 되는지 | **됩니다.** `OFF`·`PAUSED`일 때도 받습니다. 새 값이 지금 개수보다 작거나 같으면 그 상자는 바로 `FULL`이 되어 교체를 시작합니다(운전 중일 때) |
| 상태 스냅샷에 언제 보이는지 | 받아들인 즉시 적용하고, 바로 다음 `eyetoarm/agent/status`(바뀔 때 발행)의 `pallets[].bin.max_count`·`near_full_count`·`fill`에 보입니다. 응답보다 상태가 먼저 올 수도 있습니다 |

- **기준 값은 E 상태 하나:** 화면은 입력 칸의 값을 따로 들고 있지 말고, 상태 스냅샷의 `max_count`를 표시해 주세요. 응답이 `accepted: true`여도 표시는 상태로 바뀌는 것을 기다리면 됩니다(시작·정지와 같은 방식).
- **「꽉 참에 가까움」도 같이 바뀝니다:** `near_full_count`는 담당자 D 값이 있으면 그 값(새 최대 이하로), 없으면 `max_count - 3`(최소 1)으로 E가 다시 계산합니다.
- **같은 요청 다시 보내기:** 응답을 못 받아 다시 보낼 때는 같은 `request_id`를 쓰면, E는 다시 적용하지 않고 처음 응답을 그대로 보냅니다.
- **E 재시작:** 바꾼 최대 개수는 E 상태 파일에 남아, E가 다시 켜져도 그대로입니다(2026-12-02부터, E 상세설계 §9). 다시 켜진 E는 운전 상태 `PAUSED`로 시작하니 화면에서 `RESUME`을 보내 주세요. 화면은 재접속 때 상태 스냅샷의 `max_count`를 보고, 원하는 값과 다를 때만 다시 보내면 됩니다. `status_seq`는 재시작 뒤에도 줄지 않습니다.
