"""파레트 등록부·자리·놓을 상자 표 규칙 (E 상세설계 §4.4·§4.5·§4.7). ROS 의존 없음.

- 개수 반영: C BinCount의 누적값을 덮어씀. seq·실행·ACTIVE·종류별 세대를 검사하고,
  맞지 않으면 반영하지 않고 이유를 돌려줌(이상 사건은 호출한 쪽이 기록).
- 채움 정도: 상자마다 NORMAL / NEAR_FULL / FULL. 파레트 하나에 상자 하나라 파레트 = 상자.
- 파레트 상태 전이: 허용된 것만. ACTIVE에 들어가거나 나올 때만 그 종류의 세대 +1.
- 자리: 한 자리에 파레트 하나, 예약 하나.
"""

from __future__ import annotations

from dataclasses import dataclass

from central_agent.config import AgentConfig
from central_agent.model import (
    AgentState, Bin, CountUpdate, Fill, Pallet, PalletState, PlaceEntry, Slot,
    SlotKind, Threshold, World, ZoneLock, PART_CLASSES,
)

S = PalletState


class RegistryError(ValueError):
    """허용되지 않는 등록부 변경(프로그램 오류 또는 잘못된 명령)."""


# ---- 만들기 ----

def build_world(cfg: AgentConfig) -> World:
    """설정에서 시작 세계 상태를 만든다. CELL 자리의 파레트는 ACTIVE, 나머지는 EMPTY_READY."""
    slots = {
        s.slot_id: Slot(s.slot_id, s.kind, s.part_class, s.vda_node_id, s.in_handover_zone,
                        s.x, s.y)
        for s in cfg.slots.values()
    }
    thresholds = {
        pc: Threshold(t.part_class, t.max_count, t.near_full_count, t.near_full_from_d,
                      t.upper_limit)
        for pc, t in cfg.thresholds.items()
    }
    world = World(
        agent=AgentState(auto_recovery=bool(cfg.agent.get('recovery', {})
                                            .get('auto_recovery_default', False))),
        pallets={},
        slots=slots,
        place_table={pc: PlaceEntry(pc) for pc in PART_CLASSES},
        thresholds=thresholds,
        zone_locks={z: ZoneLock(z) for z in cfg.agent.get('zone_lock', {}).get('zones', [])},
        near_full_margin=cfg.near_full_margin,
    )
    for pc in cfg.initial_pallets:
        pallet = Pallet(pc.pallet_id, pc.part_class, S.EMPTY_READY,
                        Bin(pc.bin_id, pc.part_class, pc.color))
        world.pallets[pallet.pallet_id] = pallet
        put_on_slot(world, pallet.pallet_id, pc.slot_id)
        if slots[pc.slot_id].kind == SlotKind.CELL:
            set_state(world, pallet.pallet_id, S.ACTIVE)
    return world


# ---- 채움 정도 ----

def fill_of(count: int, th: Threshold) -> str:
    if count >= th.max_count:
        return Fill.FULL
    if count >= th.near_full_count:
        return Fill.NEAR_FULL
    return Fill.NORMAL


def pallet_fill(world: World, pallet_id: str) -> str:
    p = _pallet(world, pallet_id)
    return fill_of(p.bin.count, world.thresholds[p.part_class])


def set_max_count(world: World, part_class: str, max_count: int) -> str | None:
    """대시보드 SET_MAX_COUNT (§3.1, EC-04). 거절이면 이유 문자열, 받으면 None.

    담당자 D 값이 없으면 near_full도 max - margin으로 다시 계산한다.
    """
    th = world.thresholds.get(part_class)
    if th is None:
        return 'UNKNOWN_PART_CLASS'
    if max_count <= 0:
        return 'BAD_VALUE'
    if th.upper_limit is not None and max_count > th.upper_limit:
        return 'OVER_LIMIT'
    th.max_count = max_count
    if th.near_full_from_d:
        th.near_full_count = min(th.near_full_count, max_count)
    else:
        th.near_full_count = max(0, max_count - world.near_full_margin)
    return None


# ---- 개수 반영 ----

class CountReason:
    OLD_SEQ = 'OLD_SEQ'                    # 중복·순서 뒤바뀜: 조용히 버림
    UNKNOWN_BIN = 'UNKNOWN_BIN'
    CLASS_MISMATCH = 'CLASS_MISMATCH'
    NOT_ACTIVE = 'NOT_ACTIVE'
    OLD_GENERATION = 'OLD_GENERATION'
    COUNT_WENT_DOWN = 'COUNT_WENT_DOWN'
    ANOMALIES = (UNKNOWN_BIN, CLASS_MISMATCH, NOT_ACTIVE, OLD_GENERATION, COUNT_WENT_DOWN)


@dataclass(frozen=True)
class CountResult:
    applied: bool
    reason: str = ''            # 반영 안 했을 때 CountReason
    fill_before: str = ''
    fill_after: str = ''

    @property
    def anomaly(self) -> bool:
        return self.reason in CountReason.ANOMALIES

    @property
    def fill_changed(self) -> bool:
        return self.applied and self.fill_before != self.fill_after


def apply_count(world: World, u: CountUpdate) -> CountResult:
    """BinCount 한 건을 반영한다 (§4.4 「개수 반영 규칙」)."""
    run_key = (u.sort_job_id, u.run_epoch)
    if world.count_run_key != run_key:
        # C 실행이 바뀌면 seq를 다시 센다(C 재시작 등).
        world.count_run_key = run_key
        world.last_count_seq = 0
    if u.seq <= world.last_count_seq:
        return CountResult(False, CountReason.OLD_SEQ)
    world.last_count_seq = u.seq

    p = world.pallet_by_bin(u.bin_id)
    if p is None:
        return CountResult(False, CountReason.UNKNOWN_BIN)
    if p.part_class != u.part_class:
        return CountResult(False, CountReason.CLASS_MISMATCH)
    if p.state != S.ACTIVE:
        return CountResult(False, CountReason.NOT_ACTIVE)
    if u.place_table_generation != world.place_table[p.part_class].generation:
        return CountResult(False, CountReason.OLD_GENERATION)
    if u.count < p.bin.count:
        return CountResult(False, CountReason.COUNT_WENT_DOWN)

    th = world.thresholds[p.part_class]
    before = fill_of(p.bin.count, th)
    p.bin.count = u.count
    p.bin.count_seq = u.seq
    return CountResult(True, '', before, fill_of(p.bin.count, th))


# ---- 파레트 상태 전이 ----

ALLOWED = {
    S.EMPTY_READY: {S.STAGED, S.ACTIVE, S.IN_TRANSIT},
    S.STAGED: {S.ACTIVE, S.IN_TRANSIT},
    S.ACTIVE: {S.FULL_WAITING},
    # FULL_WAITING → ACTIVE(교체 취소)는 두지 않음: C는 상자가 표에 오를 때 개수를 0부터 세므로
    # 찬 상자를 다시 올리면 개수가 어긋남(EA-03 회신 「count의 뜻」). 빈 상자만 ACTIVE.
    S.FULL_WAITING: {S.IN_TRANSIT},
    S.IN_TRANSIT: {S.AT_DRAIN, S.STAGED, S.ACTIVE, S.EMPTY_READY, S.FULL_WAITING},
    S.AT_DRAIN: {S.EMPTIED},
    S.EMPTIED: {S.EMPTY_READY},
}


def set_state(world: World, pallet_id: str, new: str) -> None:
    """파레트 상태를 바꾼다. 허용되지 않으면 RegistryError.

    ACTIVE로 들어가면 놓을 상자 표에 올리고, ACTIVE에서 나오면 내린다. 어느 쪽이든 그 종류 세대 +1.
    EMPTIED가 되면 개수를 0으로 되돌린다.
    """
    p = _pallet(world, pallet_id)
    if new not in ALLOWED.get(p.state, set()):
        raise RegistryError(f'{pallet_id}: {p.state} → {new} 전이는 허용되지 않음')
    if new == S.ACTIVE:
        _check_can_activate(world, p)
    if new == S.IN_TRANSIT and p.on_robot is None:
        raise RegistryError(f'{pallet_id}: IN_TRANSIT은 로봇 위에서만 (take_onto_robot 먼저)')
    if new != S.IN_TRANSIT and p.on_robot is not None:
        raise RegistryError(f'{pallet_id}: 로봇 위에서는 {new}이 될 수 없음 (put_on_slot 먼저)')

    old = p.state
    p.state = new
    entry = world.place_table[p.part_class]
    if old == S.ACTIVE:
        entry.generation += 1
        entry.active = False
        entry.bin_id = entry.pallet_id = entry.slot_id = entry.color = ''
    if new == S.ACTIVE:
        entry.generation += 1
        entry.active = True
        entry.bin_id, entry.pallet_id = p.bin.bin_id, p.pallet_id
        entry.slot_id, entry.color = p.slot_id or '', p.bin.color
        p.bin.place_table_generation = entry.generation
    if new == S.EMPTIED:
        p.bin.count = 0
        p.bin.count_seq = 0


def _check_can_activate(world: World, p: Pallet) -> None:
    slot = world.slots.get(p.slot_id or '')
    if slot is None or slot.kind != SlotKind.CELL or slot.part_class != p.part_class:
        raise RegistryError(f'{p.pallet_id}: ACTIVE는 {p.part_class} CELL 자리에서만 '
                            f'(지금 {p.slot_id})')
    other = world.active_pallet(p.part_class)
    if other is not None and other.pallet_id != p.pallet_id:
        raise RegistryError(f'{p.part_class}에 이미 ACTIVE 파레트 {other.pallet_id}가 있음')
    if p.bin.count != 0:
        raise RegistryError(f'{p.pallet_id}: 빈 상자만 ACTIVE가 될 수 있음 (개수 {p.bin.count})')


# ---- 위치: 자리 ↔ 로봇 ----

def put_on_slot(world: World, pallet_id: str, slot_id: str, task_id: str | None = None) -> None:
    """파레트를 자리에 내려놓는다. 다른 파레트가 있거나 다른 작업이 예약한 자리면 RegistryError.

    task_id가 그 자리 예약과 같으면 예약을 풀고 점유로 바꾼다.
    """
    p = _pallet(world, pallet_id)
    slot = _slot(world, slot_id)
    if p.slot_id is not None:
        raise RegistryError(f'{pallet_id}: 이미 {p.slot_id}에 있음')
    if slot.occupied_by is not None:
        raise RegistryError(f'{slot_id}: 이미 {slot.occupied_by}가 있음')
    if slot.reserved_by is not None and slot.reserved_by != task_id:
        raise RegistryError(f'{slot_id}: 작업 {slot.reserved_by}가 예약함')
    if slot.part_class not in (None, p.part_class):
        raise RegistryError(f'{slot_id}: {slot.part_class} 자리에 {p.part_class} 파레트')
    slot.occupied_by = pallet_id
    slot.reserved_by = None
    p.slot_id = slot_id
    p.on_robot = None


def take_onto_robot(world: World, pallet_id: str, serial: str) -> None:
    """붙이기 성공(VDA loads에 파레트가 들어옴): 자리를 비우고 IN_TRANSIT (§5.2 표)."""
    p = _pallet(world, pallet_id)
    if p.on_robot is not None:
        raise RegistryError(f'{pallet_id}: 이미 로봇 {p.on_robot} 위')
    if any(q.on_robot == serial for q in world.pallets.values()):
        raise RegistryError(f'로봇 {serial}은 이미 파레트를 들고 있음')
    if p.state not in {s for s, nxt in ALLOWED.items() if S.IN_TRANSIT in nxt}:
        raise RegistryError(f'{pallet_id}: {p.state}에서는 들 수 없음')
    if p.slot_id is not None:
        world.slots[p.slot_id].occupied_by = None
    p.slot_id = None
    p.on_robot = serial
    set_state(world, pallet_id, S.IN_TRANSIT)


def drop_from_robot(world: World, pallet_id: str, slot_id: str, new_state: str,
                    task_id: str | None = None) -> None:
    """내리기 성공: 자리에 두고 계획이 정한 상태로 (§5.2 표)."""
    p = _pallet(world, pallet_id)
    if p.on_robot is None:
        raise RegistryError(f'{pallet_id}: 로봇 위가 아님')
    if new_state not in ALLOWED[S.IN_TRANSIT]:
        raise RegistryError(f'{pallet_id}: 내린 뒤 {new_state}은 허용되지 않음')
    serial = p.on_robot
    p.on_robot = None
    try:
        put_on_slot(world, pallet_id, slot_id, task_id)
    except RegistryError:
        p.on_robot = serial
        raise
    try:
        set_state(world, pallet_id, new_state)
    except RegistryError:
        world.slots[slot_id].occupied_by = None
        p.slot_id, p.on_robot = None, serial
        raise


# ---- 자리 예약 ----

def reserve_slot(world: World, slot_id: str, task_id: str) -> None:
    """두 작업이 같은 자리를 겨누지 않게 예약 (§4.5). 같은 작업의 다시 예약은 그대로 둠."""
    slot = _slot(world, slot_id)
    if slot.reserved_by == task_id:
        return
    if slot.reserved_by is not None:
        raise RegistryError(f'{slot_id}: 작업 {slot.reserved_by}가 이미 예약함')
    if slot.occupied_by is not None:
        raise RegistryError(f'{slot_id}: {slot.occupied_by}가 있어 예약할 수 없음')
    slot.reserved_by = task_id


def release_slot(world: World, slot_id: str, task_id: str) -> None:
    slot = _slot(world, slot_id)
    if slot.reserved_by == task_id:
        slot.reserved_by = None


# ---- 놓을 상자 표 ----

def place_table_entries(world: World) -> list[PlaceEntry]:
    """발행할 순서(BOLT_A, BOLT_B, NUT)로."""
    return [world.place_table[pc] for pc in PART_CLASSES]


# ---- 내부 ----

def _pallet(world: World, pallet_id: str) -> Pallet:
    try:
        return world.pallets[pallet_id]
    except KeyError:
        raise RegistryError(f'없는 파레트: {pallet_id}') from None


def _slot(world: World, slot_id: str) -> Slot:
    try:
        return world.slots[slot_id]
    except KeyError:
        raise RegistryError(f'없는 자리: {slot_id}') from None
