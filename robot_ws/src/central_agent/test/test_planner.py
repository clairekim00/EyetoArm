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
from central_agent.registry import apply_count, build_world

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

def test_lock_priority_switches_to_amr_on_near_full():
    sim = Sim()
    sim.tick()
    assert sim.lock.priority == Holder.ARM
    sim.count('P2', 7)
    sim.tick()
    assert sim.lock.priority == Holder.AMR
    assert [d.value for d in sim.kinds(D.SET_LOCK_PRIORITY)] == [Holder.AMR]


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
