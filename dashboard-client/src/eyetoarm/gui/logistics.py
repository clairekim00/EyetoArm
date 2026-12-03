"""E의 AgentStatus 스냅샷을 물류 관제 화면에 표시할 값으로 변환한다."""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

EXAMPLE_DIR = Path(__file__).resolve().parents[4] / "docs" / "protocol" / "examples" / "agent_status"
SCENES = (
    ("정상 운영", "status_running.json"),
    ("일시정지", "status_paused.json"),
    ("사용자 확인 대기", "status_needs_user.json"),
)
MODE_LABELS = {"RUNNING": "운영 중", "PAUSED": "일시정지", "STOPPING": "정지 중", "OFF": "꺼짐"}
TASK_LABELS = {"RUNNING": "진행 중", "PENDING": "대기", "DISPATCHED": "전송됨",
               "BLOCKED": "확인 대기", "FAILED": "실패", "CANCELED": "취소됨"}
PART_LABELS = {"BOLT_A": "볼트 A", "BOLT_B": "볼트 B", "NUT": "너트"}
TASK_REASONS = {"NUT_SWAP_NEEDS_USER": "너트 교체 확인", "NODE_UNREACHABLE": "목적지 도달 실패"}
ARM_REASONS = {"GRIPPER_JAMMED": "그리퍼 걸림"}


@dataclass(frozen=True)
class LogisticsDisplay:
    mode: str
    tasks: tuple[str, ...]
    robots: tuple[str, ...]
    bins: tuple[str, ...]
    alerts: tuple[str, ...]

    @classmethod
    def from_status(cls, status: dict) -> LogisticsDisplay:
        mode = status["mode"]
        if not isinstance(mode, str):
            raise ValueError("잘못된 mode")
        tasks = []
        robots = []
        alerts = []
        blocked_ids = set(status["blocked_task_ids"])
        for task in status["tasks"]:
            task_id, state = task["task_id"], task["state"]
            order_id = task.get("order_id", "")
            order_text = f"  ·  주문 {order_id}" if order_id else ""
            tasks.append(f"{task_id}  ·  {TASK_LABELS.get(state, state)}{order_text}")
            if task_id in blocked_ids or state == "FAILED":
                reason = task["fail_reason"]
                alerts.append(f"물류 작업 {task_id}  ·  {TASK_REASONS.get(reason, reason or '사유 미확인')}")

        for robot in status.get("robots", []):
            serial = robot["serial"]
            connection = "오래된 상태" if robot.get("stale") else robot["connection"]
            motion = "주행 중" if robot["driving"] else "정지"
            order_id = robot.get("order_id", "")
            order_text = f" · 주문 {order_id}" if order_id else " · 주문 없음"
            battery = f" · 배터리 {robot['state_of_charge']:.0f}%"
            charging = " · 충전 중" if robot["charging"] else ""
            estop = " · 비상정지" if robot["estop"] else ""
            pose = ""
            if robot["localized"]:
                pose = f" · 위치 ({robot['x']:.2f}, {robot['y']:.2f}) / {robot['map_id']}"
            else:
                pose = " · 위치 미확정"
            robots.append(f"{serial} · {connection} · {motion}{order_text}{battery}{charging}{estop}{pose}")

        bins = []
        for pallet in status["pallets"]:
            bin_info = pallet["bin"]
            part = bin_info["part_class"]
            bins.append(f"{PART_LABELS.get(part, part)}  ·  {bin_info['bin_id']}"
                        f"  ·  {bin_info['count']} / {bin_info['max_count']}")

        if status["arm_lock_waiting_user"] is True:
            cause = status["arm_lock_cause"]
            alerts.append(f"분류 팔 복구 대기  ·  {ARM_REASONS.get(cause, cause or '원인 미확인')}")
        return cls(MODE_LABELS.get(mode, mode), tuple(tasks), tuple(robots), tuple(bins), tuple(alerts))


def load_example(filename: str) -> LogisticsDisplay:
    status = json.loads((EXAMPLE_DIR / filename).read_text(encoding="utf-8"))
    return LogisticsDisplay.from_status(status)
