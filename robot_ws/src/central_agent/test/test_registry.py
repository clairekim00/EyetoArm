"""파레트 등록부·자리·놓을 상자 표 시험 (E 상세설계 §4.4·§4.5·§4.7, 작업계획 12/3)."""

from pathlib import Path

import pytest

from central_agent.config import load_config
from central_agent.model import ArmView, AmrView, CountUpdate, Fill, PalletState as S
from central_agent.registry import (
    CountReason, RegistryError, apply_count, build_world, drop_from_robot, pallet_fill,
    place_table_entries, put_on_slot, release_slot, reserve_slot, set_max_count, set_state,
    take_onto_robot,
)

CONFIG_DIR = Path(__file__).resolve().parent.parent / 'config'


@pytest.fixture
def world():
    # 시작: P1/P2/P3 = BOLT_A/BOLT_B/NUT 셀에서 ACTIVE, P4/P5/P6 = STORE_1..3에서 EMPTY_READY
    return build_world(load_config(CONFIG_DIR))


def cnt(world, pallet_id, count, seq, gen=None, job='J1', epoch=1):
    p = world.pallets[pallet_id]
    g = world.place_table[p.part_class].generation if gen is None else gen
    return apply_count(world, CountUpdate(p.bin.bin_id, p.part_class, count, seq, g,
                                          sort_job_id=job, run_epoch=epoch))


# ---- 시작 상태 ----

def test_build_world_initial_state(world):
    assert [p.state for p in (world.pallets[i] for i in ('P1', 'P2', 'P3'))] == [S.ACTIVE] * 3
    assert [world.pallets[i].state for i in ('P4', 'P5', 'P6')] == [S.EMPTY_READY] * 3
    entries = place_table_entries(world)
    assert [e.part_class for e in entries] == ['BOLT_A', 'BOLT_B', 'NUT']
    assert all(e.active and e.generation == 1 for e in entries)
    assert entries[0].bin_id == 'P1/sort_bin_bolt_a' and entries[0].slot_id == 'CELL_BOLT_A'
    assert world.slots['STORE_1'].occupied_by == 'P4'
    assert world.agent.auto_recovery is False


# ---- 개수 반영 ----

def test_count_overwrites_cumulative_value(world):
    assert cnt(world, 'P1', 1, 1).applied
    assert cnt(world, 'P1', 2, 2).applied
    assert world.pallets['P1'].bin.count == 2     # 더하지 않고 C 누적값으로 덮어씀
    assert world.pallets['P1'].bin.count_seq == 2


def test_duplicate_seq_ignored_quietly(world):
    cnt(world, 'P1', 1, 1)
    r = cnt(world, 'P1', 1, 1)
    assert not r.applied and r.reason == CountReason.OLD_SEQ and not r.anomaly


def test_out_of_order_seq_ignored(world):
    assert cnt(world, 'P1', 5, 5).applied
    r = cnt(world, 'P1', 3, 3)                  # 늦게 도착한 옛 값
    assert r.reason == CountReason.OLD_SEQ
    assert world.pallets['P1'].bin.count == 5


def test_seq_shared_across_bins(world):
    # seq는 C 실행 관리자 하나가 모든 상자에 이어서 센다(너트 공급기 포함).
    assert cnt(world, 'P1', 1, 1).applied
    assert cnt(world, 'P3', 1, 2).applied
    assert cnt(world, 'P2', 1, 2).reason == CountReason.OLD_SEQ


def test_new_run_continues_seq(world):
    # A 결정(E-08): C가 다시 시작해도 count·seq를 이어서 냄 → 실행이 바뀌어도 seq를 되돌리지 않음
    cnt(world, 'P1', 3, 10, epoch=1)
    assert cnt(world, 'P1', 4, 11, epoch=2).applied
    assert cnt(world, 'P1', 5, 1, epoch=3).reason == CountReason.OLD_SEQ


def test_late_message_from_old_run_is_dropped(world):
    # A 요청 E-01 재현: run_epoch 2의 seq 1·2 뒤 run_epoch 1의 seq 10·count 9 → 버림
    assert cnt(world, 'P1', 1, 1, epoch=2).applied
    assert cnt(world, 'P1', 2, 2, epoch=2).applied
    r = cnt(world, 'P1', 9, 10, epoch=1)
    assert not r.applied and r.reason == CountReason.OLD_RUN and r.anomaly
    assert world.pallets['P1'].bin.count == 2
    assert world.last_count_seq == 2                 # 옛 실행 메시지는 seq도 건드리지 않음
    assert cnt(world, 'P1', 3, 3, epoch=2).applied


def test_count_for_inactive_bin_is_anomaly(world):
    r = cnt(world, 'P4', 1, 1)                  # STORE에 있는 빈 파레트
    assert not r.applied and r.reason == CountReason.NOT_ACTIVE and r.anomaly
    assert world.pallets['P4'].bin.count == 0


def test_count_with_old_generation_is_anomaly(world):
    r = cnt(world, 'P1', 1, 1, gen=0)
    assert r.reason == CountReason.OLD_GENERATION and r.anomaly


def test_unknown_bin_and_class_mismatch(world):
    r = apply_count(world, CountUpdate('P9/sort_bin_bolt_a', 'BOLT_A', 1, 1, 1))
    assert r.reason == CountReason.UNKNOWN_BIN
    r = apply_count(world, CountUpdate('P1/sort_bin_bolt_a', 'NUT', 1, 2, 1))
    assert r.reason == CountReason.CLASS_MISMATCH


def test_count_going_down_is_anomaly(world):
    cnt(world, 'P1', 4, 1)
    r = cnt(world, 'P1', 3, 2)
    assert r.reason == CountReason.COUNT_WENT_DOWN and world.pallets['P1'].bin.count == 4


# ---- 채움 정도 ----

@pytest.mark.parametrize('count,fill', [(0, Fill.NORMAL), (6, Fill.NORMAL), (7, Fill.NEAR_FULL),
                                        (9, Fill.NEAR_FULL), (10, Fill.FULL), (12, Fill.FULL)])
def test_fill_boundaries_default_10(world, count, fill):
    # 최대 10(팀 회의 2026-12-01), 꽉 참에 가까움 7(담당자 D 값 전 임시: 10 - 3)
    cnt(world, 'P1', count, 1)
    assert pallet_fill(world, 'P1') == fill


def test_fill_change_reported(world):
    r = cnt(world, 'P1', 6, 1)
    assert r.applied and not r.fill_changed
    r = cnt(world, 'P1', 7, 2)
    assert r.fill_changed and (r.fill_before, r.fill_after) == (Fill.NORMAL, Fill.NEAR_FULL)


def test_only_bolt_a_full_leaves_others(world):
    cnt(world, 'P1', 10, 1)
    cnt(world, 'P2', 3, 2)
    assert pallet_fill(world, 'P1') == Fill.FULL
    assert pallet_fill(world, 'P2') == Fill.NORMAL      # 파레트 하나에 상자 하나
    set_state(world, 'P1', S.FULL_WAITING)
    t = world.place_table
    assert (t['BOLT_A'].active, t['BOLT_A'].generation) == (False, 2)
    assert (t['BOLT_B'].active, t['BOLT_B'].generation) == (True, 1)   # 종류별 세대
    assert cnt(world, 'P2', 4, 3).applied                # 볼트 B는 분류 계속


def test_set_max_count(world):
    assert set_max_count(world, 'NUT', 20) is None
    th = world.thresholds['NUT']
    assert (th.max_count, th.near_full_count) == (20, 17)
    assert set_max_count(world, 'BOLT_A', 0) == 'BAD_VALUE'
    assert set_max_count(world, 'SCREW', 5) == 'UNKNOWN_PART_CLASS'
    world.thresholds['BOLT_B'].upper_limit = 12          # 담당자 D 상한
    assert set_max_count(world, 'BOLT_B', 13) == 'OVER_LIMIT'
    cnt(world, 'P1', 5, 1)
    set_max_count(world, 'BOLT_A', 5)                    # 지금 개수 이하로 내리면 바로 FULL
    assert pallet_fill(world, 'P1') == Fill.FULL


# ---- 상태 전이·세대 ----

def test_full_swap_flow_generation_changes_only_on_active(world):
    """§5.3 교체: 볼트 A 파레트 P1(꽉 참) → DRAIN, 빈 파레트 P4 → STAGE → CELL."""
    cnt(world, 'P1', 10, 1)
    gen = lambda: world.place_table['BOLT_A'].generation  # noqa: E731
    # 1. 빈 파레트 미리 가져다 둠
    take_onto_robot(world, 'P4', 'amr_1')
    drop_from_robot(world, 'P4', 'STAGE_BOLT_A', S.STAGED)
    assert gen() == 1
    # 2. 꽉 참 → 표에서 내림
    set_state(world, 'P1', S.FULL_WAITING)
    assert gen() == 2 and not world.place_table['BOLT_A'].active
    # 4. 꽉 찬 파레트를 비우는 곳으로
    take_onto_robot(world, 'P1', 'amr_1')
    assert world.slots['CELL_BOLT_A'].occupied_by is None
    drop_from_robot(world, 'P1', 'DRAIN', S.AT_DRAIN)
    assert gen() == 2
    # 5·6. 예비 파레트를 셀로 → 표에 올림
    take_onto_robot(world, 'P4', 'amr_1')
    drop_from_robot(world, 'P4', 'CELL_BOLT_A', S.ACTIVE)
    e = world.place_table['BOLT_A']
    assert gen() == 3 and e.active and e.pallet_id == 'P4' and e.slot_id == 'CELL_BOLT_A'
    assert world.pallets['P4'].bin.place_table_generation == 3
    # 7. 비우기
    set_state(world, 'P1', S.EMPTIED)
    assert world.pallets['P1'].bin.count == 0
    set_state(world, 'P1', S.EMPTY_READY)
    assert world.place_table['BOLT_B'].generation == 1   # 다른 종류는 그대로
    # 새 상자 개수는 새 세대로만
    assert cnt(world, 'P4', 1, 2).applied
    assert cnt(world, 'P1', 11, 3, gen=2).reason == CountReason.NOT_ACTIVE


@pytest.mark.parametrize('pallet,new', [('P1', S.AT_DRAIN), ('P1', S.EMPTY_READY),
                                        ('P4', S.EMPTIED), ('P4', S.FULL_WAITING)])
def test_invalid_transition_raises(world, pallet, new):
    with pytest.raises(RegistryError, match='허용되지 않음'):
        set_state(world, pallet, new)


def test_activate_rules(world):
    with pytest.raises(RegistryError, match=r'STORE_1\(STORE\) 자리에 둘 수 없음'):
        set_state(world, 'P4', S.ACTIVE)                 # STORE 자리
    cnt(world, 'P1', 3, 1)
    set_state(world, 'P1', S.FULL_WAITING)
    with pytest.raises(RegistryError, match='허용되지 않음'):
        set_state(world, 'P1', S.ACTIVE)                 # 교체 취소로 찬 상자를 다시 올리지 않음
    take_onto_robot(world, 'P1', 'amr_1')
    with pytest.raises(RegistryError, match='NUT 자리에 BOLT_A'):
        drop_from_robot(world, 'P1', 'STAGE_NUT', S.STAGED)     # 다른 종류의 자리
    drop_from_robot(world, 'P1', 'DRAIN', S.AT_DRAIN)
    set_state(world, 'P1', S.EMPTIED)
    set_state(world, 'P1', S.EMPTY_READY)
    take_onto_robot(world, 'P1', 'amr_1')
    drop_from_robot(world, 'P1', 'CELL_BOLT_A', S.ACTIVE)       # 비운 뒤에는 다시 ACTIVE 가능
    assert world.place_table['BOLT_A'].generation == 3


def test_two_active_same_class_rejected(world):
    take_onto_robot(world, 'P4', 'amr_1')
    with pytest.raises(RegistryError):
        drop_from_robot(world, 'P4', 'CELL_BOLT_A', S.ACTIVE)   # P1이 자리를 차지
    assert world.pallets['P4'].on_robot == 'amr_1'             # 실패하면 되돌림


# ---- 자리 ----

def test_slot_double_reservation_rejected(world):
    reserve_slot(world, 'STAGE_BOLT_A', 'T1')
    reserve_slot(world, 'STAGE_BOLT_A', 'T1')            # 같은 작업은 그대로
    with pytest.raises(RegistryError, match='T1'):
        reserve_slot(world, 'STAGE_BOLT_A', 'T2')
    with pytest.raises(RegistryError, match='P4'):
        reserve_slot(world, 'STORE_1', 'T3')             # 파레트가 있는 자리
    release_slot(world, 'STAGE_BOLT_A', 'T2')            # 남의 예약은 풀지 않음
    assert world.slots['STAGE_BOLT_A'].reserved_by == 'T1'


def test_drop_on_reserved_slot_needs_same_task(world):
    reserve_slot(world, 'STAGE_BOLT_A', 'T1')
    take_onto_robot(world, 'P4', 'amr_1')
    with pytest.raises(RegistryError, match='예약'):
        drop_from_robot(world, 'P4', 'STAGE_BOLT_A', S.STAGED, task_id='T2')
    drop_from_robot(world, 'P4', 'STAGE_BOLT_A', S.STAGED, task_id='T1')
    s = world.slots['STAGE_BOLT_A']
    assert (s.occupied_by, s.reserved_by) == ('P4', None)


def test_one_pallet_per_slot_and_robot(world):
    with pytest.raises(RegistryError, match='이미'):
        put_on_slot(world, 'P4', 'STORE_2')              # P4는 이미 STORE_1에
    take_onto_robot(world, 'P4', 'amr_1')
    with pytest.raises(RegistryError, match='이미 파레트'):
        take_onto_robot(world, 'P5', 'amr_1')
    with pytest.raises(RegistryError, match='이미 P5'):
        drop_from_robot(world, 'P4', 'STORE_2', S.EMPTY_READY)


# ---- 사본 오래됨 ----

def test_views_stale():
    arm = ArmView()
    assert arm.is_stale(now_ns=0, limit_ns=3_000_000_000)          # 한 번도 못 받음
    arm.last_seen_ns = 1_000_000_000
    assert not arm.is_stale(4_000_000_000, 3_000_000_000)
    assert arm.is_stale(4_000_000_001, 3_000_000_000)
    amr = AmrView('amr_1', last_seen_ns=0)
    assert not amr.is_stale(3_000_000_000, 3_000_000_000)


# ---- 담당자 A 코드 검토 요청 (A 협업 요청 §9 E-02~E-05) ----

def test_failed_drop_keeps_reservation(world):
    # E-02 재현: T1이 예약한 자리에 내리다 상태 단계에서 실패 → 예약은 T1로 남아야 함
    reserve_slot(world, 'STAGE_BOLT_A', 'T1')
    cnt(world, 'P1', 3, 1)
    set_state(world, 'P1', S.FULL_WAITING)
    take_onto_robot(world, 'P1', 'amr_1')            # 찬 파레트(개수 3)
    with pytest.raises(RegistryError):
        drop_from_robot(world, 'P1', 'STAGE_BOLT_A', S.STAGED, task_id='T1')
    s = world.slots['STAGE_BOLT_A']
    assert (s.reserved_by, s.occupied_by) == ('T1', None)
    p = world.pallets['P1']
    assert (p.on_robot, p.slot_id, p.state) == ('amr_1', None, S.IN_TRANSIT)   # 아무것도 안 바뀜


def test_full_pallet_cannot_become_empty_state(world):
    # E-03 재현: 개수 10인 파레트를 CELL 자리에 EMPTY_READY로 내리기 → 거부
    cnt(world, 'P1', 10, 1)
    set_state(world, 'P1', S.FULL_WAITING)
    take_onto_robot(world, 'P1', 'amr_1')
    with pytest.raises(RegistryError, match='둘 수 없음'):
        drop_from_robot(world, 'P1', 'CELL_BOLT_A', S.EMPTY_READY)
    world.slots['STORE_4'] = world.slots['STORE_1'].__class__(
        'STORE_4', 'STORE', None, 'n_store_4', False)
    with pytest.raises(RegistryError, match='빈 상자만'):
        drop_from_robot(world, 'P1', 'STORE_4', S.EMPTY_READY)        # 자리는 맞아도 찬 상자


@pytest.mark.parametrize('slot,state', [('STORE_2', S.AT_DRAIN), ('DRAIN', S.STAGED),
                                        ('STAGE_BOLT_A', S.ACTIVE), ('DRAIN', S.FULL_WAITING)])
def test_state_must_match_slot_kind(world, slot, state):
    # E-03: 상태별 자리 종류 표(AT_DRAIN은 DRAIN, STAGED는 STAGE, ACTIVE·FULL_WAITING은 CELL)
    if world.slots[slot].occupied_by:
        world.slots[slot].occupied_by = None
        world.pallets['P5'].slot_id = None
    take_onto_robot(world, 'P4', 'amr_1')
    with pytest.raises(RegistryError, match='둘 수 없음'):
        drop_from_robot(world, 'P4', slot, state)
    assert world.pallets['P4'].on_robot == 'amr_1'


def test_max_count_change_keeps_d_value(world):
    # E-04 재현: D 값 7·최대 10 → 최대 5 → 다시 10 → 7로 돌아와야 함
    th = world.thresholds['NUT']
    th.d_near_full, th.near_full_from_d, th.near_full_count = 7, True, 7
    set_max_count(world, 'NUT', 5)
    assert th.near_full_count == 5
    set_max_count(world, 'NUT', 10)
    assert th.near_full_count == 7


def test_small_max_count_keeps_empty_bin_normal(world):
    # E-05 재현: 너트 최대 3 → 빈 파레트 P3는 NORMAL
    set_max_count(world, 'NUT', 3)
    assert world.thresholds['NUT'].near_full_count == 1
    assert pallet_fill(world, 'P3') == Fill.NORMAL
    cnt(world, 'P3', 1, 1)
    assert pallet_fill(world, 'P3') == Fill.NEAR_FULL
