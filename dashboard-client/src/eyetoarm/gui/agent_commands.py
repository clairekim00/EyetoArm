"""Build validated MQTT requests for the central agent command contract."""

from __future__ import annotations

import uuid


COMMANDS = frozenset({
    "START", "PAUSE", "RESUME", "STOP", "SET_AUTO_RECOVERY", "RETRY", "CANCEL",
    "SET_MAX_COUNT", "EMPTY_BIN",
})
PART_CLASSES = frozenset({"BOLT_A", "BOLT_B", "NUT"})
UINT32_MAX = (1 << 32) - 1


def build_request(command: str, **fields) -> dict:
    """Return an AgentCommand JSON object or raise ValueError for invalid input."""
    if command not in COMMANDS:
        raise ValueError("알 수 없는 명령입니다.")
    expected = {
        "START": set(), "PAUSE": set(), "RESUME": set(), "STOP": set(),
        "SET_AUTO_RECOVERY": {"flag"}, "RETRY": {"task_id"}, "CANCEL": {"task_id"},
        "SET_MAX_COUNT": {"part_class", "max_count"}, "EMPTY_BIN": {"part_class"},
    }[command]
    if set(fields) != expected:
        raise ValueError("명령 필드가 계약과 일치하지 않습니다.")
    if command == "SET_AUTO_RECOVERY" and type(fields["flag"]) is not bool:
        raise ValueError("자동 복구 값은 true 또는 false여야 합니다.")
    if command in {"RETRY", "CANCEL"} and (
            not isinstance(fields["task_id"], str) or not fields["task_id"].strip()):
        raise ValueError("작업 ID를 선택하세요.")
    if command in {"SET_MAX_COUNT", "EMPTY_BIN"}:
        if fields["part_class"] not in PART_CLASSES:
            raise ValueError("부품 종류가 올바르지 않습니다.")
    if command == "EMPTY_BIN" and fields["part_class"] != "NUT":
        raise ValueError("EMPTY_BIN은 고정 너트 상자에만 사용할 수 있습니다.")
    if command == "SET_MAX_COUNT":
        value = fields["max_count"]
        if type(value) is not int or not 1 <= value <= UINT32_MAX:
            raise ValueError("최대 개수는 1~4294967295 정수여야 합니다.")
    return {
        "request_id": str(uuid.uuid4()),
        "command": command,
        "requester": "GUI",
        **fields,
    }
