"""판단 규칙 (E 상세설계 §5.3·§6·§7). ROS 의존 없음.

decide(world, now_ns, params) -> list[Decision]: 세계 상태를 바꾸지 않고 결정만 낸다.
apply(world, decisions, now_ns, params): 결정을 세계 상태에 반영한다. 밖으로 보내는 것
(VDA order, C ~/set_sort_plan, 충전 멈춤, 사용자 알림)은 노드가 같은 결정을 보고 보낸다.

한 tick 순서: 막는 조건 → 실패 작업 → 배터리 → 파레트 교체(§5.3) → 잠금 우선·넘김(§7)
→ 배정(로봇마다 새 작업 최대 1건, 순위·생긴 순서) → 보내기.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from central_agent import recovery, registry, tasks, zonelock
from central_agent.config import AgentConfig
from central_agent.model import (
    PART_CLASSES, AgentMode, Fill, Holder, Pallet, PalletState as P, Priority, SlotKind, SortPlan,
    Task, TaskKind, TaskState as T, World,
)


# ---- 매개변수 ----

@dataclass(frozen=True)
class Params:
    stale_ns: int = 3_000_000_000
    lease_ns: int = 20_000_000_000
    battery_low: float = 30.0
    battery_recover: float = 60.0
    battery_critical: float = 15.0
    drive_pct_per_m: float = 0.15
    idle_pct_per_s: float = 0.01
    speed_mps: float = 0.3
    handling_s: float = 30.0
    auto_recovery_limit: int = 3          # 실행 전체 자동 복구 상한(분류 팔·이동 로봇 함께)

    @classmethod
    def from_config(cls, cfg: AgentConfig) -> 'Params':
        a, b = cfg.agent, cfg.agent.get('battery', {})
        return cls(
            stale_ns=int(float(a['stale_after_s']) * 1e9),
            lease_ns=int(float(a.get('zone_lock', {}).get('lease_s', 20.0)) * 1e9),
            battery_low=float(b.get('low_percent', 30.0)),
            battery_recover=float(b.get('recover_percent', 60.0)),
            battery_critical=float(b.get('critical_percent', 15.0)),
            drive_pct_per_m=float(b.get('drive_percent_per_m', 0.15)),
            idle_pct_per_s=float(b.get('idle_percent_per_s', 0.01)),
            speed_mps=float(b.get('est_speed_mps', 0.3)),
            handling_s=float(b.get('est_handling_s', 30.0)),
            auto_recovery_limit=int(a.get('recovery', {}).get('run_auto_recovery_limit', 3)),
        )


# ---- 결정 ----

@dataclass(frozen=True)
class Decision:
    kind: str
    task_id: str = ''
    pallet_id: str = ''
    part_class: str = ''
    serial: str = ''
    zone_id: str = ''
    value: str = ''              # 결정마다 뜻이 다름(정렬 처리, 우선 쪽, 이유 등)
    generation: int = 0
    note: str = ''               # 기록용 덧말(예: 사용자에게 넘긴 이유)
    task: Task | None = field(default=None, compare=False)


class D:
    """결정 종류. ★ = 노드가 밖으로 보냄."""
    CREATE_TASK = 'CREATE_TASK'
    ASSIGN = 'ASSIGN'
    UNASSIGN = 'UNASSIGN'
    DISPATCH = 'DISPATCH'                    # ★ VDA order
    BLOCK_TASK = 'BLOCK_TASK'                # ★ 화면 「사용자 승인 대기」
    AUTO_RETRY = 'AUTO_RETRY'                # 자동 복구: 실패 작업 재시도 1회(§8.2)
    RECOVER_ARM = 'RECOVER_ARM'              # ★ C ~/recover_run(initiator AGENT, §8.1)
    CANCEL_TASK = 'CANCEL_TASK'
    DEACTIVATE = 'DEACTIVATE'                # 표에서 내림(ACTIVE → FULL_WAITING)
    SET_SORT_PLAN = 'SET_SORT_PLAN'          # ★ C ~/set_sort_plan
    EMPTY_PALLET = 'EMPTY_PALLET'            # 시뮬 비우기(AT_DRAIN → EMPTIED → EMPTY_READY)
    SET_LOCK_PRIORITY = 'SET_LOCK_PRIORITY'
    REQUEST_HANDOVER = 'REQUEST_HANDOVER'
    CLEAR_HANDOVER = 'CLEAR_HANDOVER'
    GRANT_LOCK = 'GRANT_LOCK'
    RELEASE_LOCK = 'RELEASE_LOCK'
    SET_LOW_BATTERY = 'SET_LOW_BATTERY'
    STOP_CHARGING = 'STOP_CHARGING'          # ★ VDA instantAction stopCharging
    NOTIFY = 'NOTIFY'                        # ★ 화면 알림
    SET_MODE = 'SET_MODE'


NUT_NEEDS_USER = 'NUT_SWAP_NEEDS_USER'


# ---- 로봇 이용 가능 상태 (§4.3) ----

class Avail:
    OFFLINE = 'OFFLINE'
    FAULT = 'FAULT'
    CHARGING = 'CHARGING'
    BUSY = 'BUSY'
    LOW_BATTERY = 'LOW_BATTERY'
    IDLE = 'IDLE'


def battery_low(world: World, serial: str, prm: Params) -> bool:
    """히스테리시스: 낮음이면 회복 기준까지, 아니면 낮음 기준 밑으로 갈 때 낮음."""
    soc = world.amrs[serial].soc
    if world.amr_low.get(serial, False):
        return soc < prm.battery_recover
    return soc < prm.battery_low


def availability(world: World, serial: str, now_ns: int, prm: Params) -> str:
    v = world.amrs[serial]
    if v.is_stale(now_ns, prm.stale_ns) or v.connection != 'ONLINE':
        return Avail.OFFLINE
    if v.estop or not v.localized or any(lvl == 'FATAL' for _, lvl in v.errors):
        return Avail.FAULT
    if v.charging:
        return Avail.CHARGING
    if any(t.robot == serial and t.state in T.ON_ROBOT for t in world.tasks.values()):
        return Avail.BUSY
    if battery_low(world, serial, prm):
        return Avail.LOW_BATTERY
    return Avail.IDLE


def estimate_use(world: World, serial: str, task: Task, prm: Params) -> float:
    """예상 소모 %(§6.3): 직선 거리 × 주행 소모 + 시간 × 정지 소모. 임시 어림."""
    v = world.amrs[serial]
    pts = [(v.x, v.y)] + [(world.slots[s].x, world.slots[s].y)
                          for s in (task.from_slot, task.to_slot) if s]
    dist = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
    seconds = dist / prm.speed_mps + prm.handling_s
    return dist * prm.drive_pct_per_m + seconds * prm.idle_pct_per_s


# ---- decide ----

def decide(world: World, now_ns: int, prm: Params) -> list[Decision]:
    out: list[Decision] = []
    mode = world.agent.mode

    # 충전 멈춤은 운전 상태와 상관없이(충전소를 오래 막지 않게)
    for serial, v in world.amrs.items():
        if v.charging and v.soc >= prm.battery_recover and not v.is_stale(now_ns, prm.stale_ns):
            out.append(Decision(D.STOP_CHARGING, serial=serial))

    if mode == AgentMode.STOPPING:
        for t in world.open_tasks():
            if t.state in (T.PENDING, T.BLOCKED, T.FAILED) and not t.attached:
                out.append(Decision(D.CANCEL_TASK, task_id=t.task_id, value='STOPPING'))
            elif t.state == T.FAILED:      # 파레트를 든 채 실패: 취소할 수 없음 → 사용자 복구
                out.append(Decision(D.BLOCK_TASK, task_id=t.task_id, value=t.fail_reason))
        out += _lock_decisions(world, now_ns, prm, active=False)
        if not any(t.state in T.ON_ROBOT for t in world.tasks.values()):
            out.append(Decision(D.SET_MODE, value=AgentMode.OFF))
        return out

    # 실패한 작업: 자동 재시도 1회 또는 사용자 결정 대기(§8.2, recovery). 새 작업을 내는 것이
    # 아니므로 PAUSED·분류 팔 사본 오래됨에도 한다(화면 blocked_task_ids). PAUSED면 사용자.
    # 상한은 apply에서야 올라가므로, 이번 tick에 낸 자동 복구만큼 남은 상한을 줄여 넘긴다(#282).
    limit = prm.auto_recovery_limit
    if mode in (AgentMode.RUNNING, AgentMode.PAUSED):
        for t in world.open_tasks():
            if t.state != T.FAILED:
                continue
            why = recovery.task_auto_retry(world, t, now_ns, prm.stale_ns, limit)
            if why:
                out.append(Decision(D.BLOCK_TASK, task_id=t.task_id, value=t.fail_reason,
                                    note=why))
            else:
                out.append(Decision(D.AUTO_RETRY, task_id=t.task_id, value=t.fail_reason))
                limit -= 1

    # §6.1 ① 운전 중이 아님 ② 분류 팔 사본 오래됨 → 새 작업·잠금 허가 없음
    if mode == AgentMode.PAUSED:
        # 새로 허가·넘김 요청은 안 하지만, 로봇이 구역 일을 마쳤으면 잠금을 풀고 넘김 요청을
        # 내려 분류 팔이 일시정지 동안에도 구역을 쓰게 한다.
        return out + _lock_decisions(world, now_ns, prm, active=False)
    if mode != AgentMode.RUNNING or world.arm.is_stale(now_ns, prm.stale_ns):
        return out

    avail = {s: availability(world, s, now_ns, prm) for s in world.amrs}

    # 분류 팔 잠금 자동 복구(§8.1): 스위치·C 판정·잠금당 1회·상한·교대 구역에 로봇 없음
    if recovery.arm_should_recover(world, limit):
        out.append(Decision(D.RECOVER_ARM, value=recovery.arm_lock_key(world),
                            generation=world.arm.lock_id))

    for t in world.open_tasks():
        if t.state in (T.ASSIGNED, T.WAIT_LOCK) and avail.get(t.robot) in (
                Avail.OFFLINE, Avail.FAULT):
            out.append(Decision(D.UNASSIGN, task_id=t.task_id, value=avail[t.robot]))

    # 배터리 낮음 히스테리시스 갱신
    for serial in world.amrs:
        low = battery_low(world, serial, prm)
        if low != world.amr_low.get(serial, False):
            out.append(Decision(D.SET_LOW_BATTERY, serial=serial, value='1' if low else ''))

    out += _swap_decisions(world, now_ns)
    out += _battery_tasks(world, avail, prm)
    out += _park_tasks(world, avail)
    out += _lock_decisions(world, now_ns, prm)
    # 같은 tick에 취소한 작업은 배정·보내기 후보에서 뺀다(apply가 취소를 먼저 반영하므로, #261)
    canceled = {d.task_id for d in out if d.kind == D.CANCEL_TASK}
    out += _assign(world, avail, now_ns, prm, canceled)
    out += _dispatch(world, {d.task_id for d in out if d.kind == D.GRANT_LOCK}, canceled)
    return out


def _open_for_pallet(world: World, pallet_id: str) -> bool:
    return any(t.pallet_id == pallet_id for t in world.open_tasks())


def _open_to_slot(world: World, slot_id: str) -> bool:
    return any(t.to_slot == slot_id for t in world.open_tasks())


def _slot_free(world: World, slot_id: str) -> bool:
    s = world.slots[slot_id]
    return s.occupied_by is None and s.reserved_by is None and not _open_to_slot(world, slot_id)


def _slot_of(world: World, kind: str, part_class: str | None) -> str | None:
    for s in world.slots.values():
        if s.kind == kind and s.part_class == part_class:
            return s.slot_id
    return None


def _zone_for(world: World, *slot_ids: str) -> str:
    if any(slot_ids) and any(world.slots[s].in_handover_zone for s in slot_ids if s):
        return next(iter(world.zone_locks), '')
    return ''


def _create(out: list[Decision], world: World, kind: str, priority: int, **f) -> None:
    out.append(Decision(D.CREATE_TASK, value=kind, task=Task(
        task_id='', kind=kind, priority=priority, created_ns=0,
        zone_id=_zone_for(world, f.get('from_slot', ''), f.get('to_slot', '')), **f)))


def _swap_decisions(world: World, now_ns: int) -> list[Decision]:
    """§5.3 파레트 교체를 부품 종류마다 파레트 상태에서 다시 계산한다(재시작에도 안전)."""
    out: list[Decision] = []
    planned_to: set[str] = set()      # 이번 tick에 만든 작업의 도착 자리(중복 방지)

    def free(slot_id: str) -> bool:
        return slot_id not in planned_to and _slot_free(world, slot_id)

    def move(prio: int, pallet_id: str, frm: str, to: str, target: str, plan: str) -> None:
        planned_to.add(to)
        _create(out, world, TaskKind.MOVE_PALLET, prio, pallet_id=pallet_id, from_slot=frm,
                to_slot=to, target_state=target, plan_id=plan)

    for pc in PART_CLASSES:
        cell = _slot_of(world, SlotKind.CELL, pc)
        stage = _slot_of(world, SlotKind.STAGE, pc)
        entry = world.place_table[pc]
        active = world.active_pallet(pc)
        # 교체 한 번 = 빠지는 상자 하나. 그 상자가 ACTIVE가 된 세대로 묶는다(미리 가져다 두기·빼기·
        # 넣기·되돌리기가 모두 같은 plan_id). 표 세대는 내릴 때·올릴 때 +1이라 그대로 쓰면 갈라진다.
        out_gen = (active.bin.place_table_generation if active is not None
                   else max(entry.generation - 1, 0))
        plan = f'SWAP/{pc}/{out_gen}'

        def plan_of(p: Pallet) -> str:
            return f'SWAP/{pc}/{p.bin.place_table_generation}'
        mine = [p for p in world.pallets.values() if p.part_class == pc]
        staged = next((p for p in mine if p.state == P.STAGED and not _open_for_pallet(
            world, p.pallet_id)), None)
        staging = bool(stage) and any(t.to_slot == stage for t in world.open_tasks())
        spare = sorted((p for p in mine if p.state == P.EMPTY_READY and p.slot_id
                        and world.slots[p.slot_id].kind == SlotKind.STORE
                        and not _open_for_pallet(world, p.pallet_id)),
                       key=lambda p: p.pallet_id)

        if active is not None:
            fill = registry.pallet_fill(world, active.pallet_id)
            # 1. 꽉 참에 가까움 → 빈 파레트를 예비 자리에 미리
            if fill in (Fill.NEAR_FULL, Fill.FULL) and stage and staged is None \
                    and not staging and spare and free(stage):
                move(Priority.STAGE_EMPTY, spare[0].pallet_id, spare[0].slot_id, stage,
                     P.STAGED, plan)
            # 2. 꽉 참 → 표에서 내림
            if fill == Fill.FULL:
                out.append(Decision(D.DEACTIVATE, pallet_id=active.pallet_id, part_class=pc))
        # 3. 표에 없는 종류는 HOLD, 다시 오르면 PLACE (C ~/set_sort_plan)
        #    같은 tick에 DEACTIVATE가 먼저 반영되므로 세대는 그 뒤의 값(+1)을 보낸다.
        deactivating = active is not None and registry.pallet_fill(
            world, active.pallet_id) == Fill.FULL
        want = SortPlan.PLACE if entry.active and not deactivating else SortPlan.HOLD
        if world.sort_plan[pc] != want:
            gen = entry.generation + (1 if deactivating else 0)
            out.append(Decision(D.SET_SORT_PLAN, part_class=pc, value=want, generation=gen))
        # 4. 꽉 찬 파레트를 비우는 곳으로 (너트는 사용자 확인 뒤, §5.3)
        drain = _slot_of(world, SlotKind.DRAIN, None)
        for p in mine:
            if p.state == P.FULL_WAITING and p.slot_id and not _open_for_pallet(
                    world, p.pallet_id) and drain and free(drain):
                move(Priority.SWAP, p.pallet_id, p.slot_id, drain, P.AT_DRAIN, plan_of(p))
                if pc == 'NUT':
                    out.append(Decision(D.NOTIFY, part_class=pc,
                                        value='너트 파레트 교체: 너트 공급을 멈춘 뒤 재시도해 주세요'))
        # 5. 셀이 비면 예비 파레트(없으면 대기 자리의 빈 파레트)를 셀로
        if cell and free(cell) and active is None and not any(
                p.state == P.FULL_WAITING and p.slot_id == cell for p in mine):
            stage_task = next((t for t in world.open_tasks() if stage and t.to_slot == stage),
                              None)
            if staged is not None:
                move(Priority.SWAP, staged.pallet_id, staged.slot_id, cell, P.ACTIVE, plan)
            elif not staging and spare:
                move(Priority.SWAP, spare[0].pallet_id, spare[0].slot_id, cell, P.ACTIVE, plan)
            elif stage_task is not None and stage_task.state == T.PENDING:
                # 미리 가져다 두기가 아직 시작 전: 셀이 먼저 비었으면 예비 자리를 거치지 않고
                # 셀로 바로(P1). P3를 못 맡는 로봇(충전 중 끼워 넣기 뒤 등)도 맡을 수 있게.
                out.append(Decision(D.CANCEL_TASK, task_id=stage_task.task_id,
                                    value='CELL_EMPTY_FIRST'))
                move(Priority.SWAP, stage_task.pallet_id, stage_task.from_slot, cell, P.ACTIVE,
                     plan)
        # 6·7. 비우는 곳의 파레트: 비우고(시뮬) 대기 자리로
        for p in mine:
            if p.slot_id == drain and p.state == P.AT_DRAIN:
                out.append(Decision(D.EMPTY_PALLET, pallet_id=p.pallet_id))
            elif p.slot_id == drain and p.state == P.EMPTY_READY and not _open_for_pallet(
                    world, p.pallet_id):
                store = next((s.slot_id for s in world.slots.values()
                              if s.kind == SlotKind.STORE and free(s.slot_id)), None)
                if store:
                    move(Priority.RETURN_EMPTY, p.pallet_id, drain, store, P.EMPTY_READY,
                         plan_of(p))
    return out


def _battery_tasks(world: World, avail: dict[str, str], prm: Params) -> list[Decision]:
    out: list[Decision] = []
    charger = _slot_of(world, SlotKind.CHARGER, None)
    if not charger:
        return out
    for serial, a in avail.items():
        if a != Avail.LOW_BATTERY or any(t.kind == TaskKind.CHARGE and t.robot == serial
                                         for t in world.open_tasks()):
            continue
        if any(p.on_robot == serial for p in world.pallets.values()):
            continue   # 운반 중 낮음: 그 운반을 끝낸 뒤 충전(§6.3)
        urgent = world.amrs[serial].soc < prm.battery_critical
        _create(out, world, TaskKind.CHARGE,
                Priority.URGENT_CHARGE if urgent else Priority.CHARGE,
                to_slot=charger, robot=serial)
    return out


def _park_tasks(world: World, avail: dict[str, str]) -> list[Decision]:
    """P6: 할 일 없는 로봇이 교대 구역 node에 있으면 대기 자리로."""
    out: list[Decision] = []
    park = _slot_of(world, SlotKind.PARK, None)
    zone_nodes = {s.vda_node_id for s in world.slots.values() if s.in_handover_zone}
    for serial, a in avail.items():
        if a == Avail.IDLE and park and world.amrs[serial].last_node_id in zone_nodes and not any(
                t.robot == serial or t.state == T.PENDING for t in world.open_tasks()):
            _create(out, world, TaskKind.GO_TO, Priority.PARK, to_slot=park, robot=serial)
    return out


def _lock_decisions(world: World, now_ns: int, prm: Params,
                    active: bool = True) -> list[Decision]:
    """§7: 우선 쪽, 넘김 요청, 이동 로봇에 미리 주기, 반납 확인.

    이동 로봇 우선은 어떤 파레트라도 FULL이 되거나 그 구역을 지나는 작업이 실제로 생길 때부터
    (§7 규칙 1, D 회신 8). NEAR_FULL의 미리 가져다 두기는 구역 밖이라 분류 팔 우선을 유지한다.
    사용자 결정 대기(BLOCKED·FAILED) 작업은 언제 움직일지 모르므로 세지 않는다.

    active=False(PAUSED·STOPPING): 새 작업을 보내지 않으므로 허가·넘김 요청은 하지 않고,
    로봇에 보낸(DISPATCHED·RUNNING) 구역 작업만 구역 일로 본다. 반납·넘김 요청 내리기는 한다.
    """
    if not active:
        return _lock_housekeeping(world, now_ns, prm)
    out: list[Decision] = []
    user_wait = {t.pallet_id for t in world.open_tasks() if t.state in (T.BLOCKED, T.FAILED)}
    any_full = any(
        (p.state == P.ACTIVE and registry.pallet_fill(world, p.pallet_id) == Fill.FULL)
        or (p.state == P.FULL_WAITING and p.pallet_id not in user_wait)
        for p in world.pallets.values())
    waiting = [t for t in world.open_tasks() if t.needs_zone_lock and t.state in
               (T.ASSIGNED, T.WAIT_LOCK)]
    zone_nodes = {s.vda_node_id for s in world.slots.values() if s.in_handover_zone}
    for zid, lock in world.zone_locks.items():
        zone_work = any(t.zone_id == zid and t.state in (T.PENDING,) + T.ON_ROBOT
                        for t in world.open_tasks())
        want = Holder.AMR if any_full or zone_work else Holder.ARM
        if lock.priority != want:
            out.append(Decision(D.SET_LOCK_PRIORITY, zone_id=zid, value=want))
        w = next((t for t in sorted(waiting, key=lambda t: (t.priority, t.created_ns))
                  if t.zone_id == zid and t.state == T.WAIT_LOCK), None)
        if w is not None:
            if lock.holder == Holder.NONE:
                out.append(Decision(D.GRANT_LOCK, zone_id=zid, serial=w.robot, task_id=w.task_id))
            elif lock.holder == Holder.ARM and not lock.handover_requested:
                out.append(Decision(D.REQUEST_HANDOVER, zone_id=zid, value=Holder.AMR))
        # 이동 로봇이 쥔 잠금: 그 로봇의 구역 작업이 없고 구역 node 밖이면 푼다
        if lock.holder == Holder.AMR:
            r = lock.holder_serial
            busy = any(t.robot == r and t.zone_id == zid and t.state in T.ON_ROBOT
                       for t in world.tasks.values())
            if not busy and amr_outside(world, r, zone_nodes):
                out.append(Decision(D.RELEASE_LOCK, zone_id=zid, value='AMR_DONE'))
        # 분류 팔의 임대가 끝났고 구역 밖·빈손이면 푼다(쥔 쪽에게서 빼앗지 않음, §7 규칙 2·4)
        if lock.holder == Holder.ARM and arm_lease_done(world, lock, now_ns, prm):
            out.append(Decision(D.RELEASE_LOCK, zone_id=zid, value='LEASE_EXPIRED'))
        # 넘김이 끝났으면(이동 로봇 일 없음) 넘김 요청을 내림 → 분류 팔이 다시 받음
        if lock.handover_requested and not waiting and lock.holder != Holder.AMR and not any(
                t.zone_id == zid and t.state in T.ON_ROBOT for t in world.tasks.values()):
            out.append(Decision(D.CLEAR_HANDOVER, zone_id=zid))
    return out


def amr_outside(world: World, serial: str, zone_nodes: set[str]) -> bool:
    """로봇이 교대 구역 node 밖에 있다고 안다. 위치를 모르면(다시 켠 뒤 state를 아직 못 받음,
    last_node_id 빈 값) 밖으로 보지 않는다 — 구역 안에 서 있을 수 있다(#283)."""
    v = world.amrs.get(serial)
    return v is not None and v.last_node_id != '' and v.last_node_id not in zone_nodes


def arm_lease_done(world: World, lock, now_ns: int, prm: Params) -> bool:
    """분류 팔 임대가 끝났고 팔이 구역 밖·빈손이다. 팔 사본이 오래됐으면(다시 켠 뒤 get_run 응답
    전 포함) 위치·손을 모르므로 풀지 않는다(#286)."""
    arm = world.arm
    return (zonelock.lease_expired(lock, now_ns) and not arm.is_stale(now_ns, prm.stale_ns)
            and not arm.in_handover_zone and not arm.holding_part)


def _lock_housekeeping(world: World, now_ns: int, prm: Params) -> list[Decision]:
    """운전 중이 아닐 때의 잠금 정리: 분류 팔 우선, 일 마친 로봇의 잠금 반납, 넘김 요청 내림."""
    out: list[Decision] = []
    sent = (T.DISPATCHED, T.RUNNING)
    zone_nodes = {s.vda_node_id for s in world.slots.values() if s.in_handover_zone}
    for zid, lock in world.zone_locks.items():
        moving = any(t.zone_id == zid and t.state in sent for t in world.tasks.values())
        want = Holder.AMR if moving else Holder.ARM
        if lock.priority != want:
            out.append(Decision(D.SET_LOCK_PRIORITY, zone_id=zid, value=want))
        if lock.holder == Holder.AMR:
            r = lock.holder_serial
            busy = any(t.robot == r and t.zone_id == zid and t.state in sent
                       for t in world.tasks.values())
            if not busy and amr_outside(world, r, zone_nodes):
                out.append(Decision(D.RELEASE_LOCK, zone_id=zid, value='AMR_DONE'))
        if lock.holder == Holder.ARM and arm_lease_done(world, lock, now_ns, prm):
            out.append(Decision(D.RELEASE_LOCK, zone_id=zid, value='LEASE_EXPIRED'))
        if lock.handover_requested and lock.holder != Holder.AMR and not moving:
            out.append(Decision(D.CLEAR_HANDOVER, zone_id=zid))
    return out


def _swap_fits_low(world: World, serial: str, t: Task, prm: Params) -> bool:
    """충전 중 끼워 넣기(§6.3, D 회신 5): 「꽉 참」 운반(P1)만, 잔량이 낮음 기준보다 높을 때.
    운반 뒤 예상 잔량(위험 기준 위)은 _assign의 공통 검사가 본다."""
    return (t.kind == TaskKind.MOVE_PALLET and t.priority == Priority.SWAP
            and world.amrs[serial].soc > prm.battery_low)


def _assign(world: World, avail: dict[str, str], now_ns: int, prm: Params,
            skip: set[str] = frozenset()) -> list[Decision]:
    """로봇마다 한 tick에 새 작업 최대 1건. 순위 → 생긴 순서. §6.1 ③④, §6.3.

    1) 충전 중이 아닌 로봇부터 배정한다. 이번 tick에 맡긴 작업은 다른 로봇에 또 주지 않는다
       (로봇 2대가 같은 작업을 받아 TaskError로 노드가 죽던 것).
    2) 그 뒤에도 아무도 맡지 않은 「꽉 참」 운반이 남을 때만 충전 중 로봇의 충전을 멈춘다
       (놀던 다른 로봇이 맡는데도 충전을 멈추던 것, #266). 남은 운반 하나에 한 대만 멈춘다.
    """
    out: list[Decision] = []
    pending = sorted((t for t in world.open_tasks()
                      if t.state == T.PENDING and t.task_id not in skip),
                     key=lambda t: (t.priority, t.created_ns, int(t.task_id[1:])))
    blocked_robots = {t.robot for t in world.open_tasks() if t.state == T.BLOCKED and t.robot}
    taken: set[str] = set()
    charging = []
    for serial in sorted(world.amrs):
        a = avail[serial]
        if serial in blocked_robots:
            continue
        if a == Avail.CHARGING:
            charging.append(serial)
            continue
        if a not in (Avail.IDLE, Avail.LOW_BATTERY):
            continue
        if any(p.on_robot == serial for p in world.pallets.values()):
            continue
        for t in pending:
            if t.task_id in taken:
                continue
            if a == Avail.LOW_BATTERY and t.kind != TaskKind.CHARGE \
                    and not _swap_fits_low(world, serial, t, prm):
                continue
            if _can_take(world, serial, t, prm):
                out.append(Decision(D.ASSIGN, task_id=t.task_id, serial=serial))
                taken.add(t.task_id)
                break
    # 「꽉 참」 운반이 남아 기다리면 충전을 멈춘다. 멈춘 뒤에는 LOW_BATTERY(회복 전)로 다음
    # tick에 그 운반을 맡는다. 회복 기준을 넘었으면 decide 처음에 이미 멈춤.
    for serial in charging:
        if world.amrs[serial].soc >= prm.battery_recover:
            continue
        t = next((t for t in pending if t.task_id not in taken
                  and _can_take(world, serial, t, prm) and _swap_fits_low(world, serial, t, prm)),
                 None)
        if t is not None:
            out.append(Decision(D.STOP_CHARGING, serial=serial, value='SWAP_WAITING'))
            taken.add(t.task_id)                 # 다른 충전 중 로봇은 이 운반 때문에 멈추지 않음
    return out


def _can_take(world: World, serial: str, t: Task, prm: Params) -> bool:
    if t.robot and t.robot != serial:
        return False
    if t.kind == TaskKind.MOVE_PALLET:
        left = world.amrs[serial].soc - estimate_use(world, serial, t, prm)
        if left < prm.battery_critical:
            return False            # 배터리 부족: 이 작업은 맡기지 않음
        if world.slots[t.to_slot].reserved_by not in (None, t.task_id):
            return False
    return True


def _dispatch(world: World, granted_now: set[str],
              skip: set[str] = frozenset()) -> list[Decision]:
    """잠금이 필요 없거나, 그 로봇이 잠금을 쥐었거나 이번 tick에 받으면 보낸다."""
    out: list[Decision] = []
    for t in world.open_tasks():
        if t.task_id in skip:
            continue
        if t.state == T.ASSIGNED and not t.needs_zone_lock:
            out.append(Decision(D.DISPATCH, task_id=t.task_id, serial=t.robot))
        elif t.state == T.WAIT_LOCK:
            lock = world.zone_locks[t.zone_id]
            if t.task_id in granted_now or (lock.holder == Holder.AMR
                                            and lock.holder_serial == t.robot):
                out.append(Decision(D.DISPATCH, task_id=t.task_id, serial=t.robot))
    return out


# ---- apply ----

def apply(world: World, decisions: list[Decision], now_ns: int, prm: Params) -> list[Task]:
    """결정을 세계 상태에 반영한다. 새로 만든 작업 목록을 돌려준다."""
    created: list[Task] = []
    for d in decisions:
        k = d.kind
        if k == D.CREATE_TASK:
            f = {n: getattr(d.task, n) for n in ('pallet_id', 'from_slot', 'to_slot',
                                                 'target_state', 'zone_id', 'plan_id', 'robot')}
            t = tasks.new_task(world, d.task.kind, d.task.priority, now_ns, **f)
            p = world.pallets.get(t.pallet_id)
            if p is not None and p.part_class == 'NUT' and t.target_state == P.AT_DRAIN:
                t.state, t.fail_reason = T.BLOCKED, NUT_NEEDS_USER   # 사용자 확인 뒤(§5.3)
            created.append(t)
        elif k == D.ASSIGN:
            tasks.assign(world, world.tasks[d.task_id], d.serial, now_ns)
        elif k == D.UNASSIGN:
            tasks.unassign(world, world.tasks[d.task_id], now_ns, d.value)
        elif k == D.DISPATCH:
            tasks.dispatch(world.tasks[d.task_id], now_ns)
        elif k == D.BLOCK_TASK:
            tasks.block(world.tasks[d.task_id], now_ns, d.value)
        elif k == D.AUTO_RETRY:
            tasks.retry(world, world.tasks[d.task_id], now_ns)
            world.agent.auto_recovery_used += 1
        elif k == D.RECOVER_ARM:
            world.arm_recovery_tried.add(d.value)
            world.arm_recovery_pending = d.value
            world.agent.auto_recovery_used += 1
        elif k == D.CANCEL_TASK:
            tasks.cancel(world, world.tasks[d.task_id], now_ns, d.value)
        elif k == D.DEACTIVATE:
            registry.set_state(world, d.pallet_id, P.FULL_WAITING)
        elif k == D.SET_SORT_PLAN:
            world.sort_plan[d.part_class] = d.value
        elif k == D.EMPTY_PALLET:
            registry.set_state(world, d.pallet_id, P.EMPTIED)
            registry.set_state(world, d.pallet_id, P.EMPTY_READY)
        elif k == D.SET_LOCK_PRIORITY:
            world.zone_locks[d.zone_id].priority = d.value
        elif k == D.REQUEST_HANDOVER:
            lock = world.zone_locks[d.zone_id]
            lock.handover_requested, lock.handover_to = True, d.value
        elif k == D.CLEAR_HANDOVER:
            lock = world.zone_locks[d.zone_id]
            lock.handover_requested, lock.handover_to = False, ''
        elif k == D.GRANT_LOCK:
            zonelock.grant_to_amr(world, d.zone_id, d.serial, now_ns, prm.lease_ns)
        elif k == D.RELEASE_LOCK:
            zonelock.force_release(world.zone_locks[d.zone_id])
        elif k == D.SET_LOW_BATTERY:
            world.amr_low[d.serial] = bool(d.value)
        elif k == D.SET_MODE:
            world.agent.mode = d.value
            if d.value == AgentMode.OFF:              # 물류 연동 꺼짐: 구역은 분류 팔 단독(§2.8)
                for lock in world.zone_locks.values():
                    zonelock.force_release(lock)
                    lock.handover_requested, lock.handover_to = False, ''
                    lock.priority, lock.waiting = Holder.ARM, []
        # STOP_CHARGING, NOTIFY: 밖으로만 보냄
    return created
