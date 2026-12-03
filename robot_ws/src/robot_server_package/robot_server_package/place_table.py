"""#538: 중앙 에이전트 기능(E)이 내는 「현재 놓을 상자 표」(`/central_agent/place_table`)를 C 실행 관리자가 들고 있는 곳.

로봇 실행 설계 §5.4(종류별 세대 검사), §5.6(표가 오래되면 새 목표를 받지 않음), §9.3(`bin_id`는 표의 값을 그대로),
§9.6(종류별 `generation`, 활성 상자가 없는 종류는 새 목표를 받지 않음). ROS 없이 시험할 수 있게 메시지 대신
항목의 속성만 읽는다. 시각은 부르는 쪽이 준다(C 실행 관리자는 팔 노드의 SIM 시계를 씀).
"""
from __future__ import annotations

from dataclasses import dataclass
from threading import Lock

PLACE_TABLE_TOPIC = "/central_agent/place_table"   # E agent.yaml place_table_topic
PLACE_TABLE_CLASSES = ("BOLT_A", "BOLT_B", "NUT")    # PlaceTable.msg: 항목은 언제나 종류마다 하나
STALE_AFTER_NS = 3_000_000_000                       # 3 s(12/2 회의 결정, E agent.yaml stale_after_s와 같음)
INT64_MAX = 2 ** 63 - 1


class PlaceTableError(ValueError):
    """받은 표가 형식에 맞지 않음. 표 전체를 버린다(앞서 받은 표를 그대로 둠)."""


@dataclass(frozen=True)
class TableEntry:
    """표의 부품 종류 한 줄(PlaceTableEntry.msg)."""
    part_class: str
    active: bool
    generation: int
    bin_id: str
    pallet_id: str
    slot_id: str
    color: str


@dataclass(frozen=True)
class TableUpdate:
    """표 하나를 받은 결과. ``first``: 처음 받음, ``recovered``: 오래됨 뒤 다시 받음, ``changed``: 앞 표와 달라진 종류."""
    first: bool
    recovered: bool
    changed: tuple


def _entry(raw) -> TableEntry:
    """메시지 항목(또는 같은 속성을 가진 것) 하나를 검사해 TableEntry로 바꾼다."""
    generation = raw.generation
    if isinstance(generation, bool) or not isinstance(generation, int) or not 0 <= generation <= INT64_MAX:
        raise PlaceTableError(f"bad generation for {raw.part_class!r}: {generation!r}")
    entry = TableEntry(str(raw.part_class), bool(raw.active), int(generation), str(raw.bin_id),
                       str(raw.pallet_id), str(raw.slot_id), str(raw.color))
    if entry.active and not entry.bin_id:
        raise PlaceTableError(f"active entry without bin_id: {entry.part_class}")
    return entry


class PlaceTableView:
    """마지막으로 받은 표와 받은 시각. 목표 스레드·구독 콜백·타이머가 함께 쓰므로 모든 읽기·쓰기를 잠근다."""

    def __init__(self, stale_after_ns: int = STALE_AFTER_NS) -> None:
        self._lock = Lock()
        self._stale_after_ns = int(stale_after_ns)
        self._entries = None          # {part_class: TableEntry}, 아직 못 받았으면 None
        self._publish_stamp_ns = 0
        self._received_ns = None
        self._stale_reported = False  # 오래됨을 한 번만 알리고, 다시 받으면 되돌림

    def update(self, publish_stamp_ns, raw_entries, now_ns) -> TableUpdate:
        """표 하나를 받음. 형식이 틀리면 PlaceTableError(아무것도 바꾸지 않음)."""
        entries = {}
        for raw in raw_entries:
            entry = _entry(raw)
            if entry.part_class not in PLACE_TABLE_CLASSES:
                raise PlaceTableError(f"unknown part_class: {entry.part_class!r}")
            if entry.part_class in entries:
                raise PlaceTableError(f"duplicate part_class: {entry.part_class}")
            entries[entry.part_class] = entry
        missing = [c for c in PLACE_TABLE_CLASSES if c not in entries]
        if missing:
            raise PlaceTableError(f"missing part_class: {', '.join(missing)}")

        with self._lock:
            old = self._entries
            first = old is None
            recovered = self._stale_reported and not first
            changed = tuple(c for c in PLACE_TABLE_CLASSES if first or old[c] != entries[c])
            self._entries = entries
            self._publish_stamp_ns = int(publish_stamp_ns)
            self._received_ns = int(now_ns)
            self._stale_reported = False
        return TableUpdate(first, recovered, changed)

    def has_table(self) -> bool:
        """표를 한 번이라도 받았으면 참."""
        with self._lock:
            return self._entries is not None

    def entry(self, part_class):
        """그 종류의 항목. 표가 없으면 None."""
        with self._lock:
            return None if self._entries is None else self._entries.get(part_class)

    def is_stale(self, now_ns) -> bool:
        """표를 아직 못 받았거나, 시각을 모르거나(0 이하), 마지막으로 받은 뒤 기준 시간을 넘었으면 참."""
        with self._lock:
            return self._stale_locked(now_ns)

    def became_stale(self, now_ns) -> bool:
        """방금 오래됨이 되었으면 한 번만 참(실행 기록용). 다시 받으면 되돌린다."""
        with self._lock:
            if self._stale_reported or not self._stale_locked(now_ns):
                return False
            self._stale_reported = True
            return True

    def age_ns(self, now_ns):
        """마지막으로 받은 뒤 지난 시간. 못 받았으면 None."""
        with self._lock:
            return None if self._received_ns is None else int(now_ns) - self._received_ns

    def publish_stamp_ns(self) -> int:
        """마지막으로 받은 표의 publish_stamp_ns(E 시계)."""
        with self._lock:
            return self._publish_stamp_ns

    def _stale_locked(self, now_ns) -> bool:
        if self._received_ns is None or now_ns <= 0:
            return True
        return now_ns - self._received_ns > self._stale_after_ns


__all__ = ["PLACE_TABLE_CLASSES", "PLACE_TABLE_TOPIC", "STALE_AFTER_NS", "PlaceTableError", "PlaceTableView",
           "TableEntry", "TableUpdate"]
