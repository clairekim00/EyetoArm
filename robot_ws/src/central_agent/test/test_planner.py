"""판단 규칙 시험 (E 상세설계 §5.3·§6·§7, 작업계획 12/4).

가짜 이동 로봇·가짜 분류 팔을 tick마다 움직여 결정에 반응하게 한다.
"""

from dataclasses import replace
from pathlib import Path

import pytest

from central_agent import tasks, zonelock
from central_agent.config import load_config
from central_agent.model import (
    AgentMode, AmrView, CountUpdate, Holder, PalletState as P, Priority, SortPlan, TaskKind,
    TaskState as T,
)
from central_agent.planner import NUT_NEEDS_USER, D, Params, apply, decide
from central_agent.registry import apply_count, build_world, set_state

CONFIG_DIR = Path(__file__).resolve().parent.parent / 'config'
SEC = 1_000_000_000
PRM = Params()


class Sim:
    """세계 상태 + 가짜 상대. tick()은 decide → apply → 상대 반응."""

    def __init__(self, soc=90.0, robot=True, arm_holds_lock=True):
        self.world = build_world(load_config(CONFIG_DIR))
        self.world.agent.mode = AgentMode.RUNNING
        self.now = 10 * SEC
        self.seq = 0
        self.log = []                 # (tick, decision)
        self.robot_ok = True          # False면 가짜 로봇이 order를 수행하지 않음
        self.arm_cooperates = True    # False면 넘김 요청을 무시하고 잠금을 쥠
        self.world.arm.last_seen_ns = self.now
        if robot:
            park = self.world.slots['PARK']
            self.world.amrs['amr_1'] = AmrView(
                'amr_1', connection='ONLINE', localized=True, soc=soc, x=park.x, y=park.y,
                last_node_id=park.vda_node_id, last_seen_ns=self.now)
        if arm_holds_lock:
            r = zonelock.acquire(self.world, 'HANDOVER', Holder.ARM, '', '', self.now,
                                 PRM.lease_ns)
            self.arm_lease = r.lease_id

    @property
    def lock(self):
        return self.world.zone_locks['HANDOVER']

    def count(self, pallet_id, count):
        p = self.world.pallets[pallet_id]
        self.seq += 1
        return apply_count(self.world, CountUpdate(
            p.bin.bin_id, p.part_class, count, self.seq,
            self.world.place_table[p.part_class].generation, sort_job_id='J', run_epoch=1))

    def tick(self, n=1, prm=PRM):
        for _ in range(n):
            self.now += SEC
            w = self.world
            w.arm.last_seen_ns = self.now
            for v in w.amrs.values():
                v.last_seen_ns = self.now
            ds = decide(w, self.now, prm)
            apply(w, ds, self.now, prm)
            self.log += [(self.now // SEC, d) for d in ds]
            for d in ds:
                if d.kind == D.STOP_CHARGING:
                    w.amrs[d.serial].charging = False
            self._robot()
            self._arm()

    def _robot(self):
        if not self.robot_ok:
            return
        w = self.world
        for t in list(w.tasks.values()):
            if t.state == T.DISPATCHED:
                tasks.mark_running(t, self.now)
            elif t.state == T.RUNNING:
                tasks.succeed(w, t, self.now)
                s = w.slots[t.to_slot]
                v = w.amrs[t.robot]
                v.x, v.y, v.last_node_id = s.x, s.y, s.vda_node_id
                if t.kind == TaskKind.CHARGE:
                    v.charging = True

    def _arm(self):
        w, lock = self.world, self.lock
        if lock.holder == Holder.ARM and lock.handover_requested and self.arm_cooperates:
            zonelock.release(w, 'HANDOVER', lock.lease_id)       # 한 건 마치고 HOME에서 반납
        elif lock.holder == Holder.ARM:
            zonelock.acquire(w, 'HANDOVER', Holder.ARM, '', lock.lease_id, self.now,
                             PRM.lease_ns)                       # 임대 갱신
        elif lock.holder == Holder.NONE:
            zonelock.acquire(w, 'HANDOVER', Holder.ARM, '', '', self.now, PRM.lease_ns)

    def kinds(self, kind):
        return [d for _, d in self.log if d.kind == kind]

    def moves(self):
        return [(t.pallet_id, t.from_slot, t.to_slot) for t in
                sorted(self.world.tasks.values(), key=lambda t: int(t.task_id[1:]))
                if t.kind == TaskKind.MOVE_PALLET]


def state_history(sim, pallet_id, ticks):
    hist = [sim.world.pallets[pallet_id].state]
    for _ in range(ticks):
        sim.tick()
        s = sim.world.pallets[pallet_id].state
        if s != hist[-1]:
            hist.append(s)
    return hist


# ---- 교체 한 바퀴 (작업계획 12/4 완료 기준, 상세설계 §5.3) ----

def test_full_swap_cycle_follows_design_5_3():
    sim = Sim()
    w = sim.world
    sim.count('P1', 7)                               # 꽉 참에 가까움
    sim.tick(5)
    assert w.pallets['P4'].state == P.STAGED         # 1. 빈 파레트를 예비 자리에
    assert w.place_table['BOLT_A'].generation == 1   #    아직 표는 그대로
    assert sim.lock.holder == Holder.ARM             #    교대 구역 밖 작업이라 잠금은 분류 팔
    sim.count('P1', 10)                              # 꽉 참
    p1 = state_history(sim, 'P1', 25)
    assert p1 == [P.ACTIVE, P.FULL_WAITING, P.AT_DRAIN, P.EMPTY_READY]
    e = w.place_table['BOLT_A']
    assert (e.active, e.pallet_id, e.generation) == (True, 'P4', 3)    # 2(+1)·6(+1)
    assert w.pallets['P4'].state == P.ACTIVE
    assert sim.moves() == [('P4', 'STORE_1', 'STAGE_BOLT_A'),          # 1
                           ('P1', 'CELL_BOLT_A', 'DRAIN'),             # 4
                           ('P4', 'STAGE_BOLT_A', 'CELL_BOLT_A'),      # 5
                           ('P1', 'DRAIN', 'STORE_1')]                 # 7
    swap_plans = {t.plan_id for t in w.tasks.values() if t.kind == TaskKind.MOVE_PALLET}
    assert swap_plans == {'SWAP/BOLT_A/1'}          # 교체 한 번의 네 작업은 같은 plan_id
    plans = [(d.part_class, d.value, d.generation) for d in sim.kinds(D.SET_SORT_PLAN)]
    assert plans == [('BOLT_A', SortPlan.HOLD, 2), ('BOLT_A', SortPlan.PLACE, 3)]   # 3·6
    assert w.place_table['BOLT_B'].generation == 1   # 다른 종류는 그대로
    assert sim.kinds(D.REQUEST_HANDOVER)             # 분류 팔에 넘김 요청
    assert all(t.state == T.SUCCEEDED for t in w.tasks.values())
    sim.tick(3)
    assert sim.lock.holder == Holder.ARM and not sim.lock.handover_requested  # 분류 팔로 돌아감
    assert sim.lock.priority == Holder.ARM


def test_other_classes_keep_sorting_during_swap():
    sim = Sim()
    sim.count('P1', 10)
    sim.tick(2)
    assert sim.world.sort_plan == {'BOLT_A': SortPlan.HOLD, 'BOLT_B': SortPlan.PLACE,
                                   'NUT': SortPlan.PLACE}
    assert sim.count('P2', 1).applied                # 볼트 B 개수는 계속 반영


def test_nut_swap_waits_for_user():
    sim = Sim()
    sim.count('P3', 10)
    sim.tick(4)
    rm = [t for t in sim.world.tasks.values() if t.pallet_id == 'P3' and t.to_slot == 'DRAIN']
    assert rm and rm[0].state == T.BLOCKED and rm[0].fail_reason == NUT_NEEDS_USER
    assert any(d.part_class == 'NUT' for d in sim.kinds(D.NOTIFY))
    assert sim.world.pallets['P3'].state == P.FULL_WAITING
    tasks.retry(sim.world, rm[0], sim.now)           # 사용자가 공급을 멈추고 재시도
    sim.tick(20)
    assert rm[0].state == T.SUCCEEDED and sim.world.place_table['NUT'].active


# ---- 막는 조건 (§6.1) ----

@pytest.mark.parametrize('mode', [AgentMode.OFF, AgentMode.PAUSED])
def test_no_decisions_unless_running(mode):
    sim = Sim()
    sim.world.agent.mode = mode
    sim.count('P1', 10)
    assert decide(sim.world, sim.now + SEC, PRM) == []


def test_stale_arm_blocks_everything():
    sim = Sim()
    sim.count('P1', 10)
    sim.world.arm.last_seen_ns = sim.now - 4 * SEC
    assert decide(sim.world, sim.now, PRM) == []


@pytest.mark.parametrize('break_robot', [
    lambda v: setattr(v, 'estop', True),
    lambda v: setattr(v, 'localized', False),
    lambda v: v.errors.append(('navigationError', 'FATAL')),
    lambda v: setattr(v, 'connection', 'CONNECTIONBROKEN'),
])
def test_faulty_or_offline_robot_gets_no_task(break_robot):
    sim = Sim()
    break_robot(sim.world.amrs['amr_1'])
    sim.count('P1', 7)
    ds = decide(sim.world, sim.now, PRM)
    assert any(d.kind == D.CREATE_TASK for d in ds)          # 작업은 생김
    apply(sim.world, ds, sim.now, PRM)
    assert not [d for d in decide(sim.world, sim.now, PRM) if d.kind == D.ASSIGN]


def test_blocked_task_on_robot_stops_new_tasks():
    sim = Sim()
    t = tasks.new_task(sim.world, TaskKind.GO_TO, Priority.PARK, 0, to_slot='PARK',
                       robot='amr_1', state=T.BLOCKED)
    sim.count('P1', 7)
    sim.tick(3)
    assert t.state == T.BLOCKED
    assert not sim.kinds(D.ASSIGN)


def test_robot_fault_before_dispatch_unassigns():
    sim = Sim()
    sim.arm_cooperates = False                       # 잠금을 쥔 채라 빼기 작업은 WAIT_LOCK에 머묾
    sim.count('P1', 10)
    t = None
    for _ in range(10):
        sim.tick()
        t = next((x for x in sim.world.tasks.values() if x.to_slot == 'DRAIN'), None)
        if t is not None and t.state == T.WAIT_LOCK:
            break
    assert t is not None and t.state == T.WAIT_LOCK
    sim.world.amrs['amr_1'].estop = True
    sim.tick()
    assert t.state == T.PENDING and t.fail_reason == 'FAULT' and t.robot == ''
    assert sim.world.slots['DRAIN'].reserved_by is None


def test_failed_task_goes_to_user():
    sim = Sim()
    sim.robot_ok = False
    sim.count('P1', 7)
    sim.tick(3)
    t = next(iter(sim.world.tasks.values()))
    tasks.mark_running(t, sim.now)
    tasks.fail(sim.world, t, sim.now, 'DOCKING_FAILED')
    sim.tick()
    assert t.state == T.BLOCKED and t.fail_reason == 'DOCKING_FAILED'


# ---- 우선순위·배정 (§6.2) ----

def test_one_new_task_per_robot_per_tick_and_priority_order():
    sim = Sim()
    sim.robot_ok = False
    w = sim.world
    w.amrs['amr_1'].estop = True                      # 작업이 쌓이는 동안 로봇을 못 씀
    sim.count('P1', 7)                                # P3 빈 파레트 미리(볼트 A)
    sim.count('P2', 10)                               # 꽉 참 → 다음 tick에 P1 빼기 작업
    sim.tick(3)
    pending = [t for t in w.tasks.values() if t.state == T.PENDING]
    assert {t.priority for t in pending} >= {Priority.SWAP, Priority.STAGE_EMPTY}
    w.amrs['amr_1'].estop = False
    sim.tick()
    assigns = sim.kinds(D.ASSIGN)
    assert len(assigns) == 1                          # 로봇 1대 → 한 번에 1건
    assert w.tasks[assigns[0].task_id].priority == Priority.SWAP   # P1이 P3보다 먼저


def test_low_battery_robot_charges_instead_of_swap():
    sim = Sim(soc=25.0)
    sim.robot_ok = False
    sim.count('P1', 10)
    sim.tick(3)
    assigned = [sim.world.tasks[d.task_id] for d in sim.kinds(D.ASSIGN)]
    assert [t.kind for t in assigned] == [TaskKind.CHARGE]
    assert assigned[0].priority == Priority.CHARGE


def test_critical_battery_is_urgent_charge():
    sim = Sim(soc=10.0)
    sim.robot_ok = False
    sim.tick(2)
    t = next(iter(sim.world.tasks.values()))
    assert t.kind == TaskKind.CHARGE and t.priority == Priority.URGENT_CHARGE


def test_not_enough_battery_for_move_is_not_assigned():
    sim = Sim(soc=40.0)                               # 낮음(30) 위
    sim.robot_ok = False
    hungry = replace(PRM, drive_pct_per_m=5.0)        # 몇 m만 가도 위험 기준(15) 밑
    sim.count('P1', 7)
    sim.tick(3, prm=hungry)
    assert not sim.kinds(D.ASSIGN)
    assert sim.world.tasks['T1'].state == T.PENDING


def test_battery_hysteresis_and_stop_charging():
    sim = Sim(soc=29.0)
    sim.robot_ok = False
    w, v = sim.world, sim.world.amrs['amr_1']
    sim.tick()
    assert w.amr_low['amr_1']
    v.soc = 45.0
    sim.tick()
    assert w.amr_low['amr_1']                         # 회복(60) 전까지 낮음 유지
    v.soc, v.charging = 61.0, True
    ds = decide(w, sim.now + SEC, PRM)
    assert any(d.kind == D.STOP_CHARGING for d in ds)
    assert any(d.kind == D.SET_LOW_BATTERY and not d.value for d in ds)


def test_carrying_robot_does_not_go_charge_mid_transport():
    sim = Sim()
    sim.robot_ok = False
    sim.count('P1', 7)
    sim.tick(3)
    t = next(iter(sim.world.tasks.values()))
    tasks.mark_running(t, sim.now)
    tasks.mark_attached(sim.world, t)
    sim.world.amrs['amr_1'].soc = 20.0               # 운반 중 낮음
    sim.tick()
    assert not [x for x in sim.world.tasks.values() if x.kind == TaskKind.CHARGE]


# ---- 교대 구역 잠금 (§7) ----

def test_lock_priority_switches_to_amr_on_full_not_near_full():
    sim = Sim()
    sim.tick()
    assert sim.lock.priority == Holder.ARM
    sim.count('P2', 7)                               # 꽉 참에 가까움: 미리 가져다 두기는 구역 밖
    sim.tick(3)
    assert sim.lock.priority == Holder.ARM
    assert any(t.to_slot == 'STAGE_BOLT_B' for t in sim.world.tasks.values())
    sim.count('P2', 10)
    sim.tick()
    assert sim.lock.priority == Holder.AMR
    assert [d.value for d in sim.kinds(D.SET_LOCK_PRIORITY)] == [Holder.AMR]


def test_lock_priority_follows_real_zone_task():
    sim = Sim(robot=False)                           # 배정 없이 작업만 있음
    tasks.new_task(sim.world, TaskKind.GO_TO, Priority.PARK, 0, to_slot='PARK',
                   zone_id='HANDOVER')
    sim.tick()
    assert sim.lock.priority == Holder.AMR


def test_lock_priority_back_to_arm_while_nut_swap_waits_for_user():
    sim = Sim()
    sim.count('P3', 10)
    sim.tick(4)
    rm = next(t for t in sim.world.tasks.values() if t.to_slot == 'DRAIN')
    assert rm.state == T.BLOCKED
    assert Holder.AMR in [d.value for d in sim.kinds(D.SET_LOCK_PRIORITY)]
    assert sim.lock.priority == Holder.ARM            # 사용자 대기 동안 분류 팔을 굶기지 않음
    assert sim.lock.holder == Holder.ARM


def test_arm_lock_is_not_taken_away():
    sim = Sim()
    sim.arm_cooperates = False                       # 분류 팔이 아직 한 건을 하는 중
    sim.count('P1', 10)
    sim.tick(6)
    t = next(t for t in sim.world.tasks.values() if t.to_slot == 'DRAIN')
    assert t.state == T.WAIT_LOCK                     # 보내지 않고 기다림
    assert sim.lock.holder == Holder.ARM and sim.lock.handover_requested
    assert not sim.kinds(D.GRANT_LOCK)
    assert all(sim.world.tasks[d.task_id].to_slot != 'DRAIN' for d in sim.kinds(D.DISPATCH))
    # 넘김 요청 중에도 분류 팔의 갱신은 받아 줌
    r = zonelock.acquire(sim.world, 'HANDOVER', Holder.ARM, '', sim.lock.lease_id, sim.now,
                         PRM.lease_ns)
    assert r.granted
    sim.arm_cooperates = True                        # 한 건 마치고 반납
    sim.tick(2)
    assert sim.lock.holder == Holder.AMR and t.state in (T.DISPATCHED, T.RUNNING, T.SUCCEEDED)


def test_arm_gets_no_new_lease_while_handover_requested():
    sim = Sim()
    zonelock.release(sim.world, 'HANDOVER', sim.arm_lease)
    sim.lock.handover_requested = True
    r = zonelock.acquire(sim.world, 'HANDOVER', Holder.ARM, '', '', sim.now, PRM.lease_ns)
    assert not r.granted and r.reason == 'QUEUED'


def test_expired_arm_lease_released_only_when_outside_and_empty_handed():
    sim = Sim()
    w = sim.world
    w.arm.in_handover_zone, w.arm.holding_part = True, True
    later = sim.lock.lease_until_ns + SEC
    w.arm.last_seen_ns = later
    w.amrs['amr_1'].last_seen_ns = later
    assert not [d for d in decide(w, later, PRM) if d.kind == D.RELEASE_LOCK]
    w.arm.in_handover_zone, w.arm.holding_part = False, False
    assert [d.value for d in decide(w, later, PRM) if d.kind == D.RELEASE_LOCK] == [
        'LEASE_EXPIRED']


def test_zone_lock_service_replies():
    sim = Sim()
    w = sim.world
    assert zonelock.acquire(w, 'NOPE', Holder.ARM, '', '', 0, 1).reason == 'UNKNOWN_ZONE'
    r = zonelock.acquire(w, 'HANDOVER', Holder.AMR, 'amr_1', '', sim.now, PRM.lease_ns)
    assert not r.granted and r.reason == 'HELD_BY_OTHER' and 'AMR' in sim.lock.waiting
    r = zonelock.acquire(w, 'HANDOVER', Holder.ARM, '', 'L999', sim.now, PRM.lease_ns)
    assert r.reason == 'LEASE_MISMATCH'
    w.agent.mode = AgentMode.OFF
    assert zonelock.acquire(w, 'HANDOVER', Holder.ARM, '', '', 0, 1).reason == 'AGENT_OFF'


# ---- 정지 ----

def test_stopping_cancels_pending_and_turns_off():
    sim = Sim()
    sim.robot_ok = False
    sim.count('P1', 7)
    sim.world.amrs['amr_1'].estop = True             # 배정 못 하게
    sim.tick(2)
    sim.world.agent.mode = AgentMode.STOPPING
    sim.tick()
    assert all(t.state == T.CANCELED for t in sim.world.tasks.values())
    assert sim.world.agent.mode == AgentMode.OFF


# ---- 12/3: PAUSED·STOPPING 중 실패, 충전 중 끼워 넣기 ----

def _running_task(sim):
    sim.robot_ok = False
    sim.count('P1', 7)
    sim.tick(3)
    t = next(iter(sim.world.tasks.values()))
    tasks.mark_running(t, sim.now)
    return t


def test_failed_task_is_blocked_while_paused():
    sim = Sim()
    t = _running_task(sim)
    sim.world.agent.mode = AgentMode.PAUSED
    tasks.fail(sim.world, t, sim.now, 'DOCKING_FAILED')
    sim.tick()
    assert t.state == T.BLOCKED and t.fail_reason == 'DOCKING_FAILED'
    assert [d.kind for n, d in sim.log if n == sim.now // SEC] == [D.BLOCK_TASK]  # 그 밖은 없음


def test_failed_task_is_blocked_while_arm_is_stale():
    sim = Sim()
    t = _running_task(sim)
    tasks.fail(sim.world, t, sim.now, 'DOCKING_FAILED')
    sim.world.arm.last_seen_ns = sim.now - 10 * SEC
    ds = decide(sim.world, sim.now, PRM)
    assert [d.kind for d in ds] == [D.BLOCK_TASK]


def test_stopping_cancels_failed_task_and_goes_off():
    sim = Sim()
    t = _running_task(sim)
    tasks.fail(sim.world, t, sim.now, 'DOCKING_FAILED')
    sim.world.agent.mode = AgentMode.STOPPING
    sim.tick()
    assert t.state == T.CANCELED
    assert sim.world.agent.mode == AgentMode.OFF


def test_stopping_blocks_failed_task_that_holds_pallet():
    sim = Sim()
    t = _running_task(sim)
    tasks.mark_attached(sim.world, t)
    tasks.fail(sim.world, t, sim.now, 'NAVIGATION_FAILED')
    sim.world.agent.mode = AgentMode.STOPPING
    sim.tick()
    assert t.state == T.BLOCKED                       # 든 파레트는 사용자 복구
    assert sim.world.agent.mode == AgentMode.OFF


def _charging_sim(soc):
    sim = Sim(soc=soc)
    w, v = sim.world, sim.world.amrs['amr_1']
    ch = w.slots['CHARGER_1']
    v.x, v.y, v.last_node_id, v.charging = ch.x, ch.y, ch.vda_node_id, True
    w.amr_low['amr_1'] = True                         # 낮음으로 충전하러 왔음
    return sim


def test_full_swap_interrupts_charging():
    sim = _charging_sim(45.0)
    sim.count('P1', 10)
    sim.tick(4)                                       # 꽉 참 → 빼기 작업 → 충전 멈춤 → 배정
    stops = sim.kinds(D.STOP_CHARGING)
    assert [d.value for d in stops] == ['SWAP_WAITING']
    first = sim.world.tasks[sim.kinds(D.ASSIGN)[0].task_id]
    assert first.priority == Priority.SWAP and first.kind == TaskKind.MOVE_PALLET
    sim.tick(30)
    assert sim.world.place_table['BOLT_A'].active          # 교체 끝남
    stage = next(t for t in sim.world.tasks.values() if t.to_slot == 'STAGE_BOLT_A')
    assert stage.state == T.CANCELED                       # 셀이 먼저 비어 P4는 셀로 바로
    assert sim.world.place_table['BOLT_A'].pallet_id == 'P4'
    assert any(t.kind == TaskKind.CHARGE and t.state == T.SUCCEEDED
               for t in sim.world.tasks.values())          # 그 뒤 다시 충전하러 감


def test_near_full_staging_does_not_interrupt_charging():
    sim = _charging_sim(45.0)
    sim.count('P1', 7)
    sim.tick(3)
    assert not sim.kinds(D.STOP_CHARGING)
    assert not sim.kinds(D.ASSIGN)


@pytest.mark.parametrize('soc,prm', [
    (29.0, PRM),                                      # 낮음 기준(30) 밑
    (45.0, replace(PRM, drive_pct_per_m=5.0)),        # 운반 뒤 위험 기준(15) 밑
])
def test_full_swap_does_not_interrupt_charging_without_battery(soc, prm):
    sim = _charging_sim(soc)
    sim.count('P1', 10)
    sim.tick(3, prm=prm)
    assert not sim.kinds(D.STOP_CHARGING)


# ---- 12/2: 일시정지·정지 중 교대 구역 잠금 정리 ----

def _robot_took_zone_lock(sim):
    """빼기 운반이 구역 잠금을 받아 로봇 위에서 진행 중(RUNNING)인 순간에 가짜 로봇을 멈춘다."""
    sim.count('P1', 10)
    t = None
    for _ in range(20):
        sim.tick()
        t = next((x for x in sim.world.tasks.values() if x.to_slot == 'DRAIN'), None)
        if t is not None and t.state == T.RUNNING:
            break
    sim.robot_ok = False
    assert t is not None and t.state == T.RUNNING and sim.lock.holder == Holder.AMR
    return t


def test_paused_releases_robot_lock_after_zone_work_and_grants_nothing():
    sim = Sim()
    t = _robot_took_zone_lock(sim)
    sim.world.agent.mode = AgentMode.PAUSED
    sim.lock.handover_requested, sim.lock.handover_to = True, Holder.AMR
    tasks.succeed(sim.world, t, sim.now)                       # 로봇이 구역 일을 마치고
    v = sim.world.amrs['amr_1']
    v.last_node_id = sim.world.slots['DRAIN'].vda_node_id     # 구역 밖으로 나감
    tasks.new_task(sim.world, TaskKind.GO_TO, Priority.PARK, sim.now, to_slot='CELL_NUT',
                   zone_id='HANDOVER', robot='amr_1', state=T.WAIT_LOCK)
    sim.robot_ok = True
    sim.tick(2)
    assert sim.lock.holder != Holder.AMR or sim.lock.holder_serial != 'amr_1'
    assert not sim.lock.handover_requested and sim.lock.priority == Holder.ARM
    paused = [d for n, d in sim.log if n > (sim.now // SEC) - 2]
    assert not [d for d in paused if d.kind in (D.GRANT_LOCK, D.REQUEST_HANDOVER, D.DISPATCH)]


def test_paused_keeps_robot_priority_while_zone_order_runs():
    sim = Sim()
    _robot_took_zone_lock(sim)
    sim.world.agent.mode = AgentMode.PAUSED
    ds = decide(sim.world, sim.now, PRM)
    assert not [d for d in ds if d.kind in (D.RELEASE_LOCK, D.SET_LOCK_PRIORITY)]


def test_stop_to_off_clears_zone_locks():
    sim = Sim()
    t = _robot_took_zone_lock(sim)
    sim.world.agent.mode = AgentMode.STOPPING
    tasks.succeed(sim.world, t, sim.now)
    sim.world.amrs['amr_1'].last_node_id = 'n_drain'
    sim.tick()
    assert sim.world.agent.mode == AgentMode.OFF
    lk = sim.lock
    assert (lk.holder, lk.handover_requested, lk.priority, lk.waiting) == \
        (Holder.NONE, False, Holder.ARM, [])


# ---- #261: 같은 tick에 취소한 작업을 다시 배정하지 않음(로봇 2대) ----

def test_issue_261_canceled_stage_task_is_not_reassigned_same_tick():
    """amr_2가 꽉 찬 P1을 들고 가는 중(셀 빔), P4 → STAGE 대기, amr_1은 놂(A 재현 그대로)."""
    sim = Sim()
    w = sim.world
    park = w.slots['PARK']
    w.amrs['amr_2'] = AmrView('amr_2', connection='ONLINE', localized=True, soc=90.0,
                              x=park.x, y=park.y, last_node_id=park.vda_node_id,
                              last_seen_ns=sim.now)
    set_state(w, 'P1', P.FULL_WAITING)
    drain = tasks.new_task(w, TaskKind.MOVE_PALLET, Priority.SWAP, sim.now, pallet_id='P1',
                           from_slot='CELL_BOLT_A', to_slot='DRAIN', target_state=P.AT_DRAIN,
                           zone_id='HANDOVER')
    tasks.assign(w, drain, 'amr_2', sim.now)
    tasks.dispatch(drain, sim.now)
    tasks.mark_running(drain, sim.now)
    tasks.mark_attached(w, drain)
    stage = tasks.new_task(w, TaskKind.MOVE_PALLET, Priority.STAGE_EMPTY, sim.now,
                           pallet_id='P4', from_slot='STORE_1', to_slot='STAGE_BOLT_A',
                           target_state=P.STAGED)
    ds = decide(w, sim.now, PRM)
    assert [d.kind for d in ds if d.task_id == stage.task_id] == [D.CANCEL_TASK]
    apply(w, ds, sim.now, PRM)                                # 예외 없음
    assert stage.state == T.CANCELED and w.slots['STAGE_BOLT_A'].reserved_by is None
    # 다음 tick: 셀로 바로 가는 새 작업(P4 → CELL)을 놀던 amr_1이 맡음
    w.amrs['amr_1'].last_seen_ns = w.amrs['amr_2'].last_seen_ns = sim.now + SEC
    w.arm.last_seen_ns = sim.now + SEC
    ds = decide(w, sim.now + SEC, PRM)
    to_cell = next(t for t in w.tasks.values() if t.to_slot == 'CELL_BOLT_A')
    assert [(d.task_id, d.serial) for d in ds if d.kind == D.ASSIGN] == \
        [(to_cell.task_id, 'amr_1')]


# ---- #267: RETRY가 CHARGE·GO_TO의 로봇을 지우지 않음 ----

def _blocked_charge(sim):
    """amr_1용 CHARGE가 보내진 뒤 실패해 사용자 결정 대기(스위치 꺼짐)."""
    sim.robot_ok = False
    ch = None
    for _ in range(5):
        sim.tick()
        ch = next((t for t in sim.world.tasks.values() if t.kind == TaskKind.CHARGE), None)
        if ch is not None and ch.state == T.DISPATCHED:
            break
    tasks.mark_running(ch, sim.now)
    tasks.fail(sim.world, ch, sim.now, 'NODE_UNREACHABLE')
    sim.tick()
    assert ch.state == T.BLOCKED and ch.robot == 'amr_1'
    return ch


def test_issue_267_retried_charge_keeps_robot_and_no_duplicate():
    sim = Sim(soc=25.0)
    ch = _blocked_charge(sim)
    tasks.retry(sim.world, ch, sim.now)                       # 사용자 RETRY
    assert ch.robot == 'amr_1'
    sim.tick()
    charges = [t for t in sim.world.tasks.values() if t.kind == TaskKind.CHARGE]
    assert [(t.task_id, t.robot) for t in charges] == [(ch.task_id, 'amr_1')]
    assert ch.state in (T.ASSIGNED, T.DISPATCHED)


def test_issue_267_retried_charge_does_not_go_to_other_robot():
    sim = Sim(soc=25.0)
    ch = _blocked_charge(sim)
    park = sim.world.slots['PARK']
    sim.world.amrs['amr_2'] = AmrView('amr_2', connection='ONLINE', localized=True, soc=90.0,
                                      x=park.x, y=park.y, last_node_id=park.vda_node_id,
                                      last_seen_ns=sim.now)          # 배터리 넉넉한 로봇이 놂
    sim.world.amrs['amr_1'].estop = True                               # amr_1은 지금 못 맡음
    tasks.retry(sim.world, ch, sim.now)
    sim.tick(2)
    assert ch.state == T.PENDING and ch.robot == 'amr_1'              # amr_2에 가지 않음
    assert not [d for d in sim.kinds(D.ASSIGN) if d.task_id == ch.task_id and d.serial == 'amr_2']


def test_issue_267_go_to_keeps_robot_but_move_pallet_is_freed():
    sim = Sim()
    w = sim.world
    go = tasks.new_task(w, TaskKind.GO_TO, Priority.PARK, 0, to_slot='PARK', robot='amr_1',
                        state=T.BLOCKED)
    mv = tasks.new_task(w, TaskKind.MOVE_PALLET, Priority.STAGE_EMPTY, 0, pallet_id='P4',
                        from_slot='STORE_1', to_slot='STAGE_BOLT_A', target_state=P.STAGED,
                        robot='amr_1', state=T.BLOCKED)
    tasks.retry(w, go, sim.now)
    tasks.retry(w, mv, sim.now)
    assert (go.robot, mv.robot) == ('amr_1', '')


# ---- #266: 다른 로봇이 맡는 운반 때문에 충전을 멈추지 않음(로봇 2대) ----

def _two_robots(sim, amr1_charging=True, amr2='idle'):
    w = sim.world
    ch, park = w.slots['CHARGER_1'], w.slots['PARK']
    if amr1_charging:
        v1 = w.amrs['amr_1']
        v1.x, v1.y, v1.last_node_id, v1.charging, v1.soc = ch.x, ch.y, ch.vda_node_id, True, 45.0
        w.amr_low['amr_1'] = True
    v2 = AmrView('amr_2', connection='ONLINE', localized=True, soc=90.0, x=park.x, y=park.y,
                 last_node_id=park.vda_node_id, last_seen_ns=sim.now)
    if amr2 == 'charging':
        v2.x, v2.y, v2.last_node_id, v2.charging, v2.soc = ch.x, ch.y, ch.vda_node_id, True, 45.0
        w.amr_low['amr_2'] = True
    w.amrs['amr_2'] = v2


def _pending_drain(sim):
    set_state(sim.world, 'P1', P.FULL_WAITING)
    return tasks.new_task(sim.world, TaskKind.MOVE_PALLET, Priority.SWAP, sim.now,
                          pallet_id='P1', from_slot='CELL_BOLT_A', to_slot='DRAIN',
                          target_state=P.AT_DRAIN, zone_id='HANDOVER')


def _kinds(ds):
    return [(d.kind, d.task_id, d.serial) for d in ds if d.kind in (D.ASSIGN, D.STOP_CHARGING)]


def test_issue_266_idle_robot_takes_swap_and_charging_robot_keeps_charging():
    sim = Sim()
    _two_robots(sim)                                  # amr_1 충전 중 45 %, amr_2 놂 90 %
    t = _pending_drain(sim)
    assert _kinds(decide(sim.world, sim.now, PRM)) == [(D.ASSIGN, t.task_id, 'amr_2')]


def test_issue_266_charging_robot_still_interrupted_when_other_is_busy():
    sim = Sim()
    _two_robots(sim)
    sim.world.amrs['amr_2'].estop = True              # amr_2는 지금 못 맡음
    _pending_drain(sim)
    assert _kinds(decide(sim.world, sim.now, PRM)) == [(D.STOP_CHARGING, '', 'amr_1')]


def test_issue_266_one_swap_stops_only_one_charging_robot():
    sim = Sim()
    _two_robots(sim, amr2='charging')                 # 둘 다 충전 중
    _pending_drain(sim)
    assert _kinds(decide(sim.world, sim.now, PRM)) == [(D.STOP_CHARGING, '', 'amr_1')]


def test_two_idle_robots_never_get_the_same_task():
    """#266을 고치며 같은 곳에서 찾은 것: 놀던 로봇 2대가 한 작업을 함께 받아 노드가 죽던 것."""
    sim = Sim()
    _two_robots(sim, amr1_charging=False)
    w = sim.world
    one = tasks.new_task(w, TaskKind.MOVE_PALLET, Priority.STAGE_EMPTY, sim.now, pallet_id='P4',
                         from_slot='STORE_1', to_slot='STAGE_BOLT_A', target_state=P.STAGED)
    ds = decide(w, sim.now, PRM)
    assert _kinds(ds) == [(D.ASSIGN, one.task_id, 'amr_1')]
    apply(w, ds, sim.now, PRM)                        # 예외 없음
    two = tasks.new_task(w, TaskKind.MOVE_PALLET, Priority.STAGE_EMPTY, sim.now, pallet_id='P5',
                         from_slot='STORE_2', to_slot='STAGE_BOLT_B', target_state=P.STAGED)
    three = tasks.new_task(w, TaskKind.MOVE_PALLET, Priority.STAGE_EMPTY, sim.now,
                           pallet_id='P6', from_slot='STORE_3', to_slot='STAGE_NUT',
                           target_state=P.STAGED)
    w.amrs['amr_1'].last_seen_ns = w.amrs['amr_2'].last_seen_ns = sim.now
    assert _kinds(decide(w, sim.now, PRM)) == [(D.ASSIGN, two.task_id, 'amr_2')]
    assert three.state == T.PENDING                   # 로봇마다 한 tick에 1건
