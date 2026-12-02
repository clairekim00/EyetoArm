"""파레트 등록부·자리·놓을 상자 표 규칙 (E 상세설계 §4.4·§4.5·§4.7). ROS 의존 없음.

- 개수 반영: C BinCount의 누적값을 덮어씀. seq·실행·ACTIVE·종류별 세대를 검사하고,
  맞지 않으면 반영하지 않고 이유를 돌려줌(이상 사건은 호출한 쪽이 기록).
- 채움 정도: 상자마다 NORMAL / NEAR_FULL / FULL. 파레트 하나에 상자 하나라 파레트 = 상자.
- 파레트 상태 전이: 허용된 것만. ACTIVE에 들어가거나 나올 때만 그 종류의 세대 +1.
- 자리: 한 자리에 파레트 하나, 예약 하나.
"""

from __future__ import annotations

from dataclasses import dataclass

from central_agent.config import AgentConfig, effective_near_full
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
                      t.upper_limit, t.d_near_full)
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
                        Bin(pc.bin_id, pc.part_class, pc.color), load_id=pc.load_id)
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

    「꽉 참에 가까움」은 담당자 D의 원래 값과 새 최대로 다시 계산한다(E-04·E-05).
    """
    th = world.thresholds.get(part_class)
    if th is None:
        return 'UNKNOWN_PART_CLASS'
    if max_count <= 0:
        return 'BAD_VALUE'
    if th.upper_limit is not None and max_count > th.upper_limit:
        return 'OVER_LIMIT'
    th.max_count = max_count
    th.near_full_count = effective_near_full(max_count, th.d_near_full, world.near_full_margin)
    return None


# ---- 개수 반영 ----

class CountReason:
    OLD_SEQ = 'OLD_SEQ'                    # 중복·순서 뒤바뀜: 조용히 버림
    OLD_RUN = 'OLD_RUN'                    # 옛 실행(작은 run_epoch)의 늦은 메시지 (E-01)
    UNKNOWN_BIN = 'UNKNOWN_BIN'
    CLASS_MISMATCH = 'CLASS_MISMATCH'
    NOT_ACTIVE = 'NOT_ACTIVE'
    OLD_GENERATION = 'OLD_GENERATION'
    COUNT_WENT_DOWN = 'COUNT_WENT_DOWN'
    ANOMALIES = (OLD_RUN, UNKNOWN_BIN, CLASS_MISMATCH, NOT_ACTIVE, OLD_GENERATION,
                 COUNT_WENT_DOWN)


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
    if u.run_epoch < world.count_run_epoch:
        return CountResult(False, CountReason.OLD_RUN)        # E-01: seq도 건드리지 않음
    world.count_run_epoch = u.run_epoch                       # 새 실행이어도 seq는 이어서(E-08)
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


# 상태마다 파레트가 놓일 수 있는 자리 종류 (E-03). IN_TRANSIT은 로봇 위라 자리가 없음.
SLOT_KINDS = {
    S.ACTIVE: {SlotKind.CELL},
    S.FULL_WAITING: {SlotKind.CELL},
    S.STAGED: {SlotKind.STAGE},
    S.AT_DRAIN: {SlotKind.DRAIN},
    S.EMPTIED: {SlotKind.DRAIN},
    S.EMPTY_READY: {SlotKind.STORE, SlotKind.DRAIN},   # DRAIN: 비운 직후, 대기 자리로 옮기기 전
}
# 빈 상자여야 하는 상태 (E-03). EMPTIED는 들어갈 때 0으로 만듦.
EMPTY_STATES = {S.EMPTY_READY, S.STAGED, S.ACTIVE}


def check_state(world: World, pallet_id: str, new: str, slot_id: str | None = None) -> None:
    """set_state(·drop_from_robot)가 바꾸기 전에 하는 검사. 아무것도 바꾸지 않는다.

    slot_id: 그 상태가 될 때 파레트가 있을 자리(주지 않으면 지금 자리).
    """
    p = _pallet(world, pallet_id)
    if new not in ALLOWED.get(p.state, set()):
        raise RegistryError(f'{pallet_id}: {p.state} → {new} 전이는 허용되지 않음')
    if new == S.IN_TRANSIT:
        return
    slot = world.slots.get(slot_id if slot_id is not None else (p.slot_id or ''))
    if slot is None:
        raise RegistryError(f'{pallet_id}: {new}은 자리 위에서만')
    if slot.kind not in SLOT_KINDS.get(new, set()):
        raise RegistryError(f'{pallet_id}: {new} 파레트는 {slot.slot_id}({slot.kind}) 자리에 둘 수 없음')
    if new in EMPTY_STATES and p.bin.count != 0:
        raise RegistryError(f'{pallet_id}: {new}은 빈 상자만 (개수 {p.bin.count})')
    if new == S.ACTIVE:
        _check_can_activate(world, p, slot.slot_id)


def set_state(world: World, pallet_id: str, new: str) -> None:
    """파레트 상태를 바꾼다. 허용되지 않으면 RegistryError(아무것도 바꾸지 않음).

    ACTIVE로 들어가면 놓을 상자 표에 올리고, ACTIVE에서 나오면 내린다. 어느 쪽이든 그 종류 세대 +1.
    EMPTIED가 되면 개수를 0으로 되돌린다.
    """
    p = _pallet(world, pallet_id)
    if new == S.IN_TRANSIT and p.on_robot is None:
        raise RegistryError(f'{pallet_id}: IN_TRANSIT은 로봇 위에서만 (take_onto_robot 먼저)')
    if new != S.IN_TRANSIT and p.on_robot is not None:
        raise RegistryError(f'{pallet_id}: 로봇 위에서는 {new}이 될 수 없음 (drop_from_robot 사용)')
    check_state(world, pallet_id, new)
    _apply_state(world, p, new)


def _apply_state(world: World, p: Pallet, new: str) -> None:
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


def _check_can_activate(world: World, p: Pallet, slot_id: str) -> None:
    slot = world.slots.get(slot_id)
    if slot is None or slot.kind != SlotKind.CELL or slot.part_class != p.part_class:
        raise RegistryError(f'{p.pallet_id}: ACTIVE는 {p.part_class} CELL 자리에서만 '
                            f'(지금 {slot_id})')
    other = world.active_pallet(p.part_class)
    if other is not None and other.pallet_id != p.pallet_id:
        raise RegistryError(f'{p.part_class}에 이미 ACTIVE 파레트 {other.pallet_id}가 있음')
    if p.bin.count != 0:
        raise RegistryError(f'{p.pallet_id}: 빈 상자만 ACTIVE가 될 수 있음 (개수 {p.bin.count})')


# ---- 위치: 자리 ↔ 로봇 ----

def _check_put(world: World, p: Pallet, slot_id: str, task_id: str | None) -> None:
    slot = _slot(world, slot_id)
    if p.slot_id is not None:
        raise RegistryError(f'{p.pallet_id}: 이미 {p.slot_id}에 있음')
    if slot.occupied_by is not None:
        raise RegistryError(f'{slot_id}: 이미 {slot.occupied_by}가 있음')
    if slot.reserved_by is not None and slot.reserved_by != task_id:
        raise RegistryError(f'{slot_id}: 작업 {slot.reserved_by}가 예약함')
    if slot.part_class not in (None, p.part_class):
        raise RegistryError(f'{slot_id}: {slot.part_class} 자리에 {p.part_class} 파레트')


def _occupy(world: World, p: Pallet, slot_id: str) -> None:
    slot = world.slots[slot_id]
    slot.occupied_by = p.pallet_id
    slot.reserved_by = None
    p.slot_id = slot_id
    p.on_robot = None


def put_on_slot(world: World, pallet_id: str, slot_id: str, task_id: str | None = None) -> None:
    """파레트를 자리에 놓는다(상태는 그대로, 시작 배치용). 다른 파레트가 있거나 다른 작업이
    예약한 자리면 RegistryError. task_id가 그 자리 예약과 같으면 예약을 풀고 점유로 바꾼다.
    """
    p = _pallet(world, pallet_id)
    _check_put(world, p, slot_id, task_id)
    _occupy(world, p, slot_id)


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
    """내리기 성공: 자리에 두고 계획이 정한 상태로 (§5.2 표).

    자리(점유·예약·종류)와 상태(전이·자리 종류·빈 상자·ACTIVE 조건)를 모두 먼저 검사하고,
    통과하면 그때 바꾼다. 실패하면 아무것도 바뀌지 않는다(E-02).
    """
    p = _pallet(world, pallet_id)
    if p.on_robot is None:
        raise RegistryError(f'{pallet_id}: 로봇 위가 아님')
    _check_put(world, p, slot_id, task_id)
    check_state(world, pallet_id, new_state, slot_id)
    _occupy(world, p, slot_id)
    _apply_state(world, p, new_state)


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
