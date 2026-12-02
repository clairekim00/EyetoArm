"""중앙 에이전트 노드의 ROS·MQTT 밖 부분 (E 상세설계 §3). 단위 시험 대상.

agent_node.py는 받은 메시지를 사전(dict)으로 바꿔 여기 on_*에 넣고, tick의 Outbox를 그대로
보낸다. 콜백(on_*)은 세계 상태에 넣기만 하고, 판단은 tick에서만 한다.

한 tick: VDA 사본으로 작업 판정(vda.update_tasks) → planner.decide → apply → 밖으로 보낼 것.

입력                                   출력
- 화면 명령 JSON(EC-01, MQTT)          - 명령 응답 JSON(EC-01, MQTT)
- VDA state·connection(MQTT)          - VDA order·instantActions(MQTT)
- C BinCount(ROS 토픽)                 - C ~/set_sort_plan 요청(ROS 서비스)
- C get_run 응답(ROS 서비스, 주기 조회)  - 놓을 상자 표·잠금 상태(ROS 토픽), 상태 스냅샷(MQTT)
- 교대 구역 잠금 요청(ROS 서비스)
"""

from __future__ import annotations

import datetime as dt
from collections import OrderedDict
from dataclasses import dataclass, field

from central_agent import planner, registry, tasks, vda, zonelock
from central_agent.config import AgentConfig
from central_agent.model import (
    PART_CLASSES, AgentMode as M, AmrView, CountUpdate, TaskState as T, World,
)
from central_agent.planner import D

COMMANDS = ('START', 'PAUSE', 'RESUME', 'STOP', 'SET_AUTO_RECOVERY', 'RETRY', 'CANCEL',
            'SET_MAX_COUNT')
MAX_ATTEMPTS = 2                 # 첫 시도 + 자동 재시도 1회(계획 §2.1 「잠금당 1회」)
RECENT_DONE_NS = 10 * 10**9      # 상태 스냅샷에 끝난 작업을 남겨 두는 시간
STOP_CHARGING_RESEND_NS = 3 * 10**9
REPLY_CACHE = 200                # 같은 request_id 응답을 기억하는 개수
# 화면 명령에서 문자열이어야 하는 필드(#263). 목록·객체가 오면 BAD_COMMAND.
COMMAND_STR_FIELDS = ('request_id', 'command', 'task_id', 'part_class', 'requester')

# C get_run 응답 필드 → ArmView 필드(이름이 같음, EA-01)
GET_RUN_FIELDS = ('active', 'sort_job_id', 'run_epoch', 'purge_required', 'e_stop_latched',
                  'recovery_required', 'locked', 'lock_id', 'lock_cause', 'auto_recovery_allowed',
                  'recovery_attempts', 'in_handover_zone', 'holding_part')


@dataclass
class Outbox:
    """tick 한 번에 밖으로 보낼 것."""
    mqtt: list[tuple[str, dict]] = field(default_factory=list)       # (토픽, JSON)
    sort_plan: list[dict] = field(default_factory=list)              # SortPlanEntry 사전들
    events: list[str] = field(default_factory=list)                  # 기록·로그용 한 줄


class AgentCore:
    def __init__(self, cfg: AgentConfig, world: World) -> None:
        self.cfg, self.world = cfg, world
        self.params = planner.Params.from_config(cfg)
        a = cfg.agent
        for serial in a['amr']['serials']:
            world.amrs.setdefault(serial, AmrView(serial))
        self.accept_timeout_ns = int(float(a['amr']['order_accept_timeout_s']) * 1e9)
        self.offline_grace_ns = int(float(a['amr']['offline_grace_s']) * 1e9)
        m = a['mqtt']
        self.manufacturer = str(m['manufacturer'])
        self.vda_prefix = f"{m['interface_name']}/{m['major_version']}/{self.manufacturer}"
        agent_prefix = str(m.get('agent_prefix', 'eyetoarm/agent'))      # EC-01 확정
        self.command_topic = f'{agent_prefix}/command'
        self.reply_topic = f'{agent_prefix}/command_reply'
        self.status_topic = f'{agent_prefix}/status'
        self.headers = vda.HeaderIds()
        self.status_seq = 0
        self._replies: OrderedDict[str, dict] = OrderedDict()
        self._last_run_id = ''
        self._stop_sent_ns: dict[str, int] = {}
        self._stop_seq = 0

    # ---- 토픽 이름 ----

    def vda_topic(self, serial: str, name: str) -> str:
        return f'{self.vda_prefix}/{serial}/{name}'

    def vda_subscriptions(self) -> list[str]:
        return [self.vda_topic(s, n) for s in sorted(self.world.amrs)
                for n in ('state', 'connection')]

    # ---- 입력: 화면 명령 (EC-01·EC-04) ----

    def on_command(self, msg, now_ns: int, wall_s: float) -> dict:
        """명령 JSON 하나 → 응답 JSON. 같은 request_id는 다시 실행하지 않고 처음 응답을 돌려준다."""
        rid = msg.get('request_id', '') if isinstance(msg, dict) else ''
        well_formed = isinstance(msg, dict) and all(
            isinstance(msg[k], str) for k in COMMAND_STR_FIELDS if k in msg)
        if well_formed and rid and rid in self._replies:
            return self._replies[rid]
        reason = self._run_command(msg, now_ns, wall_s) if well_formed else 'BAD_COMMAND'
        reply = {'request_id': rid, 'accepted': not reason, 'reason': reason,
                 'mode': self.world.agent.mode, 'run_id': self.world.agent.run_id}
        if well_formed and rid:                       # 문자열 request_id만 기억(#263)
            self._replies[rid] = reply
            while len(self._replies) > REPLY_CACHE:
                self._replies.popitem(last=False)
        return reply

    def _run_command(self, msg: dict, now_ns: int, wall_s: float) -> str:
        """실행하고 거절 이유를 돌려준다(받으면 '')."""
        cmd, agent, w = msg.get('command'), self.world.agent, self.world
        if cmd not in COMMANDS:
            return 'BAD_COMMAND'
        if cmd == 'START':
            if agent.mode != M.OFF:
                return 'BAD_STATE'
            agent.mode, agent.run_id, agent.auto_recovery_used = M.RUNNING, self._new_run_id(
                wall_s), 0
        elif cmd == 'PAUSE':
            if agent.mode != M.RUNNING:
                return 'BAD_STATE'
            agent.mode = M.PAUSED
        elif cmd == 'RESUME':
            if agent.mode != M.PAUSED:
                return 'BAD_STATE'
            agent.mode = M.RUNNING
        elif cmd == 'STOP':
            if agent.mode not in (M.RUNNING, M.PAUSED):
                return 'BAD_STATE'
            agent.mode = M.STOPPING
        elif cmd == 'SET_AUTO_RECOVERY':
            if not isinstance(msg.get('flag'), bool):
                return 'BAD_COMMAND'
            agent.auto_recovery = msg['flag']
        elif cmd in ('RETRY', 'CANCEL'):
            task = w.tasks.get(msg.get('task_id', ''))
            if task is None:
                return 'UNKNOWN_TASK'
            if task.state not in (T.BLOCKED, T.FAILED) and not (cmd == 'CANCEL'
                                                                and task.state == T.PENDING):
                return 'BAD_STATE'
            try:
                if cmd == 'RETRY':
                    tasks.retry(w, task, now_ns)
                else:
                    tasks.cancel(w, task, now_ns, 'USER_CANCEL')
            except tasks.TaskError:
                return 'BAD_STATE'          # 파레트를 든 채 실패: 사용자 복구(12/6 recovery)
        elif cmd == 'SET_MAX_COUNT':
            n = msg.get('max_count')
            if not isinstance(n, int) or isinstance(n, bool):
                return 'BAD_COMMAND'
            if msg.get('part_class') not in PART_CLASSES:
                return 'UNKNOWN_PART_CLASS'
            return registry.set_max_count(w, msg['part_class'], n) or ''
        return ''

    def _new_run_id(self, wall_s: float) -> str:
        """시작 시각을 붙인 실행 번호(이 컴퓨터 시계). 상태 파일 없이 다시 켜도 겹치지 않음(#269).

        같은 초에 다시 시작하면 -2, -3을 붙인다.
        """
        base = 'RUN-' + dt.datetime.fromtimestamp(wall_s).strftime('%Y%m%d-%H%M%S')
        prev = self._last_run_id or self.world.agent.run_id
        tail = prev[len(base) + 1:] if prev.startswith(base + '-') else ''
        if prev == base:
            rid = f'{base}-2'
        elif tail.isdigit():
            rid = f'{base}-{int(tail) + 1}'
        else:
            rid = base
        self._last_run_id = rid
        return rid

    # ---- 입력: VDA·C ----

    def on_vda(self, topic: str, msg, now_ns: int) -> str:
        """VDA state·connection. 쓸 수 없는 메시지면 이유 한 줄(기록용), 아니면 ''."""
        try:
            if topic.endswith('/state'):
                vda.apply_state(self.world, msg, now_ns)
            elif topic.endswith('/connection'):
                vda.apply_connection(self.world, msg, now_ns)
            else:
                return f'모르는 VDA 토픽 {topic}'
        except vda.StateError as e:
            return f'VDA 메시지 버림: {e}'
        return ''

    def on_bin_count(self, msg: dict) -> registry.CountResult:
        return registry.apply_count(self.world, CountUpdate(
            bin_id=msg['bin_id'], part_class=msg['part_class'], count=int(msg['count']),
            seq=int(msg['seq']), place_table_generation=int(msg['place_table_generation']),
            stamp_ns=int(msg.get('stamp_ns', 0)), sort_job_id=msg.get('sort_job_id', ''),
            run_epoch=int(msg.get('run_epoch', 0))))

    def on_get_run(self, resp: dict, now_ns: int) -> None:
        arm = self.world.arm
        for name in GET_RUN_FIELDS:
            if name in resp:
                setattr(arm, name, resp[name])
        arm.last_seen_ns = now_ns

    def on_unsent(self, topic: str, payload: dict, now_ns: int) -> str:
        """노드가 MQTT로 실제로 보내지 못한 메시지(#265). 로그용 한 줄을 돌려준다.

        order: 그 작업을 보내기 전으로 되돌려 다음 tick에 같은 orderId로 다시 보낸다.
        instantActions(stopCharging): 다시 보내기 막음을 풀어 다음 tick에 다시 보낸다.
        """
        if topic.endswith('/order'):
            oid = payload.get('orderId', '')
            task = next((t for t in self.world.tasks.values()
                         if t.order_id == oid and t.state == T.DISPATCHED), None)
            if task is None:
                return f'보내지 못한 order {oid}: 해당 작업 없음'
            tasks.undispatch(task, now_ns)
            return f'order {oid}를 보내지 못함(MQTT 연결 없음) → {task.task_id} {task.state}, 다시 보냄'
        if topic.endswith('/instantActions'):
            serial = topic.split('/')[-2]
            self._stop_sent_ns.pop(serial, None)
            return f'{serial} stopCharging을 보내지 못함(MQTT 연결 없음) → 다음 tick에 다시'
        return f'보내지 못함 {topic}'

    def on_zone_lock(self, req: dict, now_ns: int) -> zonelock.LockReply:
        zone, who, serial = req.get('zone_id', ''), req.get('requester', ''), req.get('serial', '')
        if req.get('action') == 'RELEASE':
            return zonelock.release(self.world, zone, req.get('lease_id', ''))
        return zonelock.acquire(self.world, zone, who, serial, req.get('lease_id', ''), now_ns,
                                self.params.lease_ns)

    # ---- tick ----

    def tick(self, now_ns: int, wall_s: float) -> Outbox:
        out = Outbox()
        w = self.world
        for e in vda.update_tasks(w, now_ns, self.accept_timeout_ns, self.offline_grace_ns):
            out.events.append(f'작업 {e.task_id} {e.kind} {e.reason}'.rstrip())
        decisions = planner.decide(w, now_ns, self.params)
        planner.apply(w, decisions, now_ns, self.params)
        ts = vda.iso_timestamp(wall_s)
        plan: dict[str, dict] = {}
        for d in decisions:
            if d.kind == D.DISPATCH:
                self._send_order(out, d.task_id, now_ns, ts)
            elif d.kind == D.STOP_CHARGING:
                self._send_stop_charging(out, d.serial, now_ns, ts)
            elif d.kind == D.SET_SORT_PLAN:
                plan[d.part_class] = {'part_class': d.part_class, 'action': d.value,
                                      'place_table_generation': d.generation}
            if d.kind not in (D.ASSIGN, D.DISPATCH, D.SET_LOW_BATTERY):
                what = d.task_id or d.pallet_id or d.part_class or d.zone_id
                out.events.append(f'결정 {d.kind} {what} {d.serial} {d.value}'.rstrip())
        out.sort_plan = list(plan.values())
        return out

    def _send_order(self, out: Outbox, task_id: str, now_ns: int, ts: str) -> None:
        task = self.world.tasks[task_id]
        topic = self.vda_topic(task.robot, 'order')
        header = vda.OrderHeader(self.manufacturer, task.robot)
        try:
            order = vda.build_order(self.world, task, header, self.headers.next(topic), ts)
        except vda.OrderBuildError as e:
            tasks.fail(self.world, task, now_ns, 'ORDER_BUILD_ERROR')
            out.events.append(f'작업 {task_id} order 못 만듦: {e}')
            return
        out.mqtt.append((topic, order))
        out.events.append(f'작업 {task_id} order {task.order_id} → {task.robot}')

    def _send_stop_charging(self, out: Outbox, serial: str, now_ns: int, ts: str) -> None:
        last = self._stop_sent_ns.get(serial)
        if last is not None and now_ns - last < STOP_CHARGING_RESEND_NS:
            return                       # 로봇 state가 바뀌기 전 같은 요청을 거듭 보내지 않음
        self._stop_sent_ns[serial] = now_ns
        self._stop_seq += 1
        topic = self.vda_topic(serial, 'instantActions')
        out.mqtt.append((topic, vda.build_stop_charging(
            vda.OrderHeader(self.manufacturer, serial), self.headers.next(topic), ts,
            f'stopCharging/{self._stop_seq}')))

    # ---- 출력: 표·잠금·상태 ----

    def place_table(self, now_ns: int) -> dict:
        return {'publish_stamp_ns': now_ns,
                'entries': [self._entry(pc) for pc in PART_CLASSES]}

    def _entry(self, pc: str) -> dict:
        e = self.world.place_table[pc]
        return {'part_class': pc, 'active': e.active, 'generation': e.generation,
                'bin_id': e.bin_id, 'pallet_id': e.pallet_id, 'slot_id': e.slot_id,
                'color': e.color}

    def zone_lock_states(self, now_ns: int) -> list[dict]:
        return [{'zone_id': z.zone_id, 'holder': z.holder, 'holder_serial': z.holder_serial,
                 'lease_id': z.lease_id, 'granted_stamp_ns': z.granted_ns,
                 'lease_until_ns': z.lease_until_ns, 'priority': z.priority,
                 'handover_requested': z.handover_requested, 'handover_to': z.handover_to,
                 'waiting': list(z.waiting), 'publish_stamp_ns': now_ns}
                for z in self.world.zone_locks.values()]

    def status(self, now_ns: int, wall_ns: int) -> dict:
        """eyetoarm/agent/status 전체 스냅샷(AgentStatus.msg 필드 이름, 예시 #244)."""
        w, a, arm = self.world, self.world.agent, self.world.arm
        self.status_seq += 1
        shown = [t for t in w.tasks.values() if t.state in T.OPEN
                 or now_ns - t.finished_ns <= RECENT_DONE_NS]
        return {
            'status_seq': self.status_seq, 'stamp_ns': now_ns, 'wall_ns': wall_ns,
            'mode': a.mode, 'run_id': a.run_id, 'auto_recovery': a.auto_recovery,
            'auto_recovery_used': a.auto_recovery_used,
            'tasks': [self._task(t) for t in sorted(shown, key=lambda t: int(t.task_id[1:]))],
            'pallets': [self._pallet(p) for p in sorted(w.pallets.values(),
                                                        key=lambda p: p.pallet_id)],
            'zone_locks': self.zone_lock_states(now_ns),
            'place_table': [self._entry(pc) for pc in PART_CLASSES],
            'blocked_task_ids': [t.task_id for t in sorted(w.tasks.values(),
                                                           key=lambda t: int(t.task_id[1:]))
                                 if t.state == T.BLOCKED],
            'arm_lock_waiting_user': bool(arm.locked) and not (a.auto_recovery
                                                               and arm.auto_recovery_allowed),
            'arm_lock_cause': arm.lock_cause if arm.locked else '',
        }

    @staticmethod
    def _task(t) -> dict:
        return {'task_id': t.task_id, 'kind': t.kind, 'plan_id': t.plan_id,
                'priority': t.priority, 'robot_serial': t.robot, 'pallet_id': t.pallet_id,
                'from_slot': t.from_slot, 'to_slot': t.to_slot,
                'needs_zone_lock': t.needs_zone_lock, 'state': t.state, 'order_id': t.order_id,
                'order_update_id': 0, 'attempts': t.attempts, 'max_attempts': MAX_ATTEMPTS,
                'fail_reason': t.fail_reason, 'created_stamp_ns': t.created_ns,
                'dispatched_stamp_ns': t.dispatched_ns, 'finished_stamp_ns': t.finished_ns}

    def _pallet(self, p) -> dict:
        th = self.world.thresholds[p.part_class]
        b = p.bin
        return {'pallet_id': p.pallet_id, 'part_class': p.part_class, 'state': p.state,
                'slot_id': p.slot_id or '', 'on_robot_serial': p.on_robot or '',
                'bin': {'bin_id': b.bin_id, 'part_class': b.part_class, 'color': b.color,
                        'count': b.count, 'count_seq': b.count_seq,
                        'place_table_generation': b.place_table_generation,
                        'max_count': th.max_count, 'near_full_count': th.near_full_count,
                        'fill': registry.fill_of(b.count, th)}}
