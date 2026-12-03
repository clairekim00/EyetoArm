"""instantActions 시험: stopCharging·cancelOrder, 모르는 actionType 거부, instantActionStates, 사건마다 state.

MQTT·주행·동작 서비스는 가짜다. 취소 시험은 order를 다른 스레드에서 돌리고 가짜 주행·동작을 사건으로 붙잡아 둔다.
"""
import json
import os
import threading

import pytest

from eyetoarm_amr import vda_messages as vm
from eyetoarm_amr.connector_core import ConnectorCore, Sources, TopicConfig
from eyetoarm_amr.instant_actions import MAX_INSTANT_STATES, MAX_SEEN_ACTION_IDS
from eyetoarm_amr.order_runner import CANCELLED_RESULT, OrderRunner, Outcome, Ports
from eyetoarm_amr.settings import DEFAULT_ACTION_MAP

from test_order_runner import with_load
from test_vda_messages import order as plain_order

SCHEMA_DIR = os.environ.get('EYETOARM_VDA_SCHEMA_DIR', '')
WAIT_S = 5.0


def order(**over):
    """기본 설정(파레트별 들기 서비스)에 맞게 loadId를 넣은 시험 order."""
    return with_load(plain_order(**over))


def instant(*actions, header_id=0):
    """instantActions 메시지(머리는 12/2 확정 값)."""
    return {'headerId': header_id, 'timestamp': '2026-12-02T00:00:00.000Z', 'version': '3.0.0',
            'manufacturer': 'eyetoarm', 'serialNumber': 'amr_1', 'actions': list(actions)}


def act(action_id, action_type, **params):
    """instant action 하나(blockingType NONE)."""
    a = {'actionId': action_id, 'actionType': action_type, 'blockingType': 'NONE'}
    if params:
        a['actionParameters'] = [{'key': k, 'value': v} for k, v in params.items()]
    return a


class Bus:
    """MQTT 발행 가짜."""

    def __init__(self):
        """보낸 메시지 목록."""
        self.sent = []
        self.lock = threading.Lock()

    def publish(self, topic, payload, qos, retain):
        """발행 기록(JSON 해석)."""
        with self.lock:
            self.sent.append((topic, json.loads(payload), qos, retain))

    def states(self):
        """보낸 state만."""
        with self.lock:
            return [m for t, m, _, _ in self.sent if t.endswith('/state')]


class World:
    """가짜 주행·동작·잠금. hold_nav·hold_action이면 그 호출을 사건이 풀릴 때까지 붙잡는다."""

    def __init__(self, hold_nav=False, hold_action=None, action_ok=True, charge_ok=True):
        """hold_action: 붙잡을 actionType(예 'pick')."""
        self.calls = []
        self.hold_nav = hold_nav
        self.hold_action = hold_action
        self.action_ok = action_ok
        self.charge_ok = charge_ok
        self.entered = threading.Event()        # 붙잡힌 호출에 들어옴
        self.release = threading.Event()        # 붙잡힌 호출을 풀어 줌
        self.nav_cancelled = threading.Event()
        self.released_locks = []

    def navigate(self, node_id, target):
        """주행: hold_nav면 취소될 때까지 기다리고 취소면 실패."""
        self.calls.append(('nav', node_id))
        if self.hold_nav:
            self.entered.set()
            assert self.nav_cancelled.wait(WAIT_S)
            return Outcome(False, 'Nav2 목표 취소됨')
        return Outcome(True, 'nav')

    def cancel_navigation(self):
        """cancelOrder가 부르는 주행 취소."""
        self.calls.append(('cancel_nav',))
        self.nav_cancelled.set()

    def run_action(self, service, action_type, params):
        """동작: hold_action이면 풀릴 때까지 기다린다."""
        self.calls.append(('act', service))
        if action_type == 'stopCharging':
            return Outcome(self.charge_ok, '충전 멈춤' if self.charge_ok else '충전기 응답 없음')
        if action_type == self.hold_action:
            self.entered.set()
            assert self.release.wait(WAIT_S)
        return Outcome(self.action_ok, f'{action_type} 결과')

    def acquire(self, node_id):
        """잠금: 늘 받음."""
        return True

    def release_lock(self, node_id):
        """잠금 반납 기록."""
        self.released_locks.append(node_id)


class Lock:
    """World를 order_runner.ZoneLock 모양으로."""

    def __init__(self, world):
        """감쌀 가짜 세계."""
        self.w = world

    def acquire(self, node_id):
        """늘 받음."""
        return self.w.acquire(node_id)

    def release(self, node_id):
        """반납 기록."""
        self.w.release_lock(node_id)


def make_core(bus, world, threaded=False, after_change=None):
    """가짜로 만든 연결부. threaded면 order 실행·서비스 호출을 진짜 스레드로(취소 시험), 아니면 바로 실행.
    after_change를 주면 OrderRunner가 state를 보낸 뒤(보내기 잠금 밖에서) 부른다."""
    threads = []

    def start(fn):
        """스레드 띄우기(끝까지 기다릴 수 있게 기록)."""
        t = threading.Thread(target=fn, daemon=True)
        threads.append(t)
        t.start()

    ports = Ports(world.navigate, world.run_action, zone_lock=Lock(world), cancel_navigation=world.cancel_navigation)
    sources = Sources(power=lambda: vm.power_supply(0.5, True))
    core = ConnectorCore(TopicConfig(), vm.BaseInfo('3.0.0', 'eyetoarm', 'amr_1'),
                         lambda on_change: OrderRunner(ports, DEFAULT_ACTION_MAP, {},
                                                       _then(on_change, after_change)),
                         bus.publish, sources, wall_clock=lambda: 0.0,
                         start_thread=start if threaded else (lambda fn: fn()),
                         run_action=world.run_action, stop_charging_service=DEFAULT_ACTION_MAP['stopCharging'])
    core.threads = threads
    return core


def _then(on_change, after_change):
    """on_change 뒤에 after_change를 부르는 함수(after_change가 없으면 on_change 그대로)."""
    if after_change is None:
        return on_change

    def both():
        """state를 보낸 뒤 시험 갈고리."""
        on_change()
        after_change()
    return both


def send(core, msg):
    """instantActions를 MQTT 토픽으로 받은 것처럼 넣는다."""
    assert core.on_mqtt_message(core.topics.topic('instantActions'), json.dumps(msg).encode())


def join(core):
    """띄운 스레드가 모두 끝날 때까지."""
    for t in core.threads:
        t.join(WAIT_S)
        assert not t.is_alive()


def instant_state(state, action_id):
    """state의 instantActionStates에서 actionId 하나."""
    return next(s for s in state['instantActionStates'] if s['actionId'] == action_id)


def error_types(state):
    """state errors의 errorType 목록."""
    return [e['errorType'] for e in state['errors']]


# ── 받기·토픽 ─────────────────────────────────────────────────────────

def test_instant_actions_topic_is_routed_and_unknown_topic_is_not():
    """…/instantActions는 instant action 받기로, 모르는 토픽은 False(바꾸기 전 코드에는 받는 곳이 없음)."""
    bus, world = Bus(), World()
    core = make_core(bus, world)

    assert core.topics.topic('instantActions') == 'vda5050/v3/eyetoarm/amr_1/instantActions'
    send(core, instant(act('s1', 'stopCharging')))
    assert not core.on_mqtt_message('vda5050/v3/eyetoarm/amr_2/instantActions', b'{}')
    assert instant_state(bus.states()[-1], 's1')['actionStatus'] == 'FINISHED'


def test_state_starts_with_empty_instant_action_states():
    """아무것도 받지 않았으면 instantActionStates는 빈 목록(필수 필드)."""
    bus = Bus()
    core = make_core(bus, World())
    core.publish_state()
    assert bus.states()[-1]['instantActionStates'] == []


# ── stopCharging ─────────────────────────────────────────────────────

def test_stop_charging_calls_battery_service_and_finishes():
    """stopCharging → battery/stop_charging 호출, RUNNING 다음 FINISHED를 각각 state로 보낸다."""
    bus, world = Bus(), World()
    core = make_core(bus, world)

    send(core, instant(act('s1', 'stopCharging')))

    assert world.calls == [('act', 'battery/stop_charging')]
    seen = [instant_state(s, 's1')['actionStatus'] for s in bus.states() if s['instantActionStates']]
    assert seen == ['RUNNING', 'FINISHED']
    last = instant_state(bus.states()[-1], 's1')
    assert last['actionType'] == 'stopCharging' and last['actionResult'] == '충전 멈춤'


# E(central_agent) vda.build_stop_charging가 만드는 메시지 그대로(vda.py 127~136행, core.py 232~235행 토픽).
# E 함수를 import하지 않고 같은 JSON을 시험 데이터로 둔다(actionId는 E 형식 'stopCharging/<번호>').
E_STOP_CHARGING = (b'{"headerId": 3, "timestamp": "1970-01-01T00:00:00.000Z", "version": "3.0.0", '
                   b'"manufacturer": "eyetoarm", "serialNumber": "amr_1", "actions": [{"actionId": "stopCharging/1", '
                   b'"actionType": "stopCharging", "blockingType": "NONE"}]}')


def test_stop_charging_message_from_e_is_accepted():
    """E가 보내는 stopCharging 메시지를 E 토픽(…/amr_1/instantActions)으로 받아 서비스를 부르고 FINISHED."""
    bus, world = Bus(), World()
    core = make_core(bus, world)

    assert core.on_mqtt_message('vda5050/v3/eyetoarm/amr_1/instantActions', E_STOP_CHARGING)

    assert world.calls == [('act', 'battery/stop_charging')]
    st = bus.states()[-1]
    assert instant_state(st, 'stopCharging/1')['actionStatus'] == 'FINISHED'
    assert st['errors'] == []


def test_stop_charging_failure_reports_failed_and_error():
    """서비스가 실패하면 FAILED, 결과 설명, actionId를 참조한 오류(VDA: 충전 문제는 오류로도)."""
    bus, world = Bus(), World(charge_ok=False)
    core = make_core(bus, world)

    send(core, instant(act('s1', 'stopCharging')))

    last = bus.states()[-1]
    assert instant_state(last, 's1')['actionStatus'] == 'FAILED'
    assert instant_state(last, 's1')['actionResult'] == '충전기 응답 없음'
    err = last['errors'][-1]
    assert err['errorType'] == vm.ACTION_FAILED and err['errorLevel'] == 'WARNING'
    assert err['errorReferences'] == [{'referenceKey': 'actionId', 'referenceValue': 's1'}]


def test_stop_charging_service_exception_is_failed_not_lost():
    """서비스 함수가 예외를 내도 FAILED로 남는다(RUNNING에 멈추지 않음)."""
    bus = Bus()
    world = World()
    world.run_action = lambda s, a, p: (_ for _ in ()).throw(RuntimeError('끊김'))
    core = make_core(bus, world)

    send(core, instant(act('s1', 'stopCharging')))
    assert instant_state(bus.states()[-1], 's1')['actionStatus'] == 'FAILED'


def test_stop_charging_runs_while_order_is_running():
    """order 실행 중에도 stopCharging은 따로 실행된다(blockingType NONE)."""
    bus, world = Bus(), World(hold_action='pick')
    core = make_core(bus, world, threaded=True)

    assert core.on_order_payload(json.dumps(order()))
    assert world.entered.wait(WAIT_S)
    send(core, instant(act('s1', 'stopCharging')))
    for t in core.threads[1:]:
        t.join(WAIT_S)
    assert instant_state(core.build_state(), 's1')['actionStatus'] == 'FINISHED'
    assert core.runner.active

    world.release.set()
    join(core)
    assert core.runner.result == 'SUCCEEDED'


# ── cancelOrder ──────────────────────────────────────────────────────

def test_cancel_while_driving_cancels_nav_and_fails_waiting_actions():
    """주행 중 cancelOrder: Nav2 목표 취소, 남은 action FAILED, node·edge 비움, orderId 유지, cancelOrder FINISHED."""
    bus, world = Bus(), World(hold_nav=True)
    core = make_core(bus, world, threaded=True)
    assert core.on_order_payload(json.dumps(order()))
    assert world.entered.wait(WAIT_S)            # 첫 node로 달리는 중
    send(core, instant(act('c1', 'cancelOrder')))
    join(core)

    assert ('cancel_nav',) in world.calls
    assert [c for c in world.calls if c[0] == 'act'] == []
    st = bus.states()[-1]
    assert core.runner.result == 'CANCELLED' and not core.runner.active
    assert st['orderId'] == 'job-1' and st['orderUpdateId'] == 0 and st['lastNodeId'] == ''
    assert st['nodeStates'] == [] and st['edgeStates'] == [] and st['driving'] is False
    assert [(a['actionStatus'], a['actionResult']) for a in st['actionStates']] == [('FAILED', CANCELLED_RESULT)] * 2
    assert vm.NODE_UNREACHABLE not in error_types(st)     # 취소로 멈춘 주행은 실패 오류가 아님
    assert instant_state(st, 'c1')['actionStatus'] == 'FINISHED'
    assert world.released_locks == []                      # 위치를 모르므로 잠금은 쥔 채(#523)


def test_cancel_reports_running_until_order_stops():
    """cancelOrder는 움직임·동작이 멈출 때까지 RUNNING으로 보이고, 그 뒤 FINISHED(VDA 6.1.3)."""
    bus, world = Bus(), World(hold_action='pick')
    core = make_core(bus, world, threaded=True)

    assert core.on_order_payload(json.dumps(order()))
    assert world.entered.wait(WAIT_S)
    send(core, instant(act('c1', 'cancelOrder')))

    mid = core.build_state()
    assert instant_state(mid, 'c1')['actionStatus'] == 'RUNNING'
    assert [a['actionStatus'] for a in mid['actionStates']] == ['RUNNING', 'FAILED']   # 들기는 끝까지, drop은 취소
    assert mid['nodeStates'] == [] and mid['edgeStates'] == []

    world.release.set()
    join(core)
    st = bus.states()[-1]
    assert instant_state(st, 'c1')['actionStatus'] == 'FINISHED'
    assert [a['actionStatus'] for a in st['actionStates']] == ['FINISHED', 'FAILED']
    assert st['actionStates'][0]['actionResult'] == 'pick 결과'      # 들기 단계 결과를 그대로 보고
    assert [c[1] for c in world.calls if c[0] == 'nav'] == ['A']       # 다음 node로 가지 않음
    assert st['lastNodeId'] == 'A'


def test_cancel_result_names_cancelled_order_even_if_new_order_arrives_first():
    """취소한 order가 끝난 뒤 cancelOrder FINISHED를 쓰기 전에 새 order를 받아도 결과는 취소한 orderId다(#551)."""
    accepted = []
    armed = threading.Event()
    holder = {}

    def accept_new_order():
        """취소를 건 뒤, order가 멈추고 첫 state를 보낸 직후(취소 완료 알림 바로 전) 새 order job-2를 받게 한다.
        아직 실행 중이면 거부되고 다음 state에서 다시 해 본다."""
        if accepted or not armed.is_set():
            return
        accepted.append('trying')
        if not holder['core'].runner.receive(order(orderId='job-2')):
            accepted.clear()

    bus, world = Bus(), World(hold_action='pick')
    core = holder['core'] = make_core(bus, world, threaded=True, after_change=accept_new_order)
    assert core.on_order_payload(json.dumps(order()))
    assert world.entered.wait(WAIT_S)
    send(core, instant(act('c1', 'cancelOrder')))
    armed.set()

    world.release.set()
    join(core)
    st = bus.states()[-1]
    assert accepted == ['trying'] and st['orderId'] == 'job-2'
    assert instant_state(st, 'c1')['actionStatus'] == 'FINISHED'
    assert instant_state(st, 'c1')['actionResult'] == 'job-1 취소됨'


def test_cancel_during_action_that_then_fails_reports_its_failure():
    """취소 중 돌던 들기가 실패하면 그 action은 FAILED(결과 그대로)와 ACTION_FAILED 오류, order는 CANCELLED."""
    bus, world = Bus(), World(hold_action='pick', action_ok=False)
    core = make_core(bus, world, threaded=True)

    assert core.on_order_payload(json.dumps(order()))
    assert world.entered.wait(WAIT_S)
    send(core, instant(act('c1', 'cancelOrder')))
    world.release.set()
    join(core)

    st = bus.states()[-1]
    assert core.runner.result == 'CANCELLED'
    assert st['actionStates'][0] == {'actionId': 'a1', 'actionType': 'pick', 'actionStatus': 'FAILED',
                                     'actionResult': 'pick 결과'}
    assert vm.ACTION_FAILED in error_types(st)
    assert instant_state(st, 'c1')['actionStatus'] == 'FINISHED'


def test_cancel_before_run_starts_runs_nothing():
    """order를 받고 실행 스레드가 돌기 전에 취소가 오면 아무것도 실행하지 않는다."""
    bus, world = Bus(), World()
    pending = []
    core = make_core(bus, world)
    core._start = pending.append                  # order 실행을 붙잡아 둠
    core.instant._start = lambda fn: fn()

    assert core.on_order_payload(json.dumps(order()))
    send(core, instant(act('c1', 'cancelOrder', orderId='job-1')))
    assert instant_state(core.build_state(), 'c1')['actionStatus'] == 'RUNNING'
    pending[0]()

    assert world.calls == [('cancel_nav',)]
    assert core.runner.result == 'CANCELLED'
    assert instant_state(bus.states()[-1], 'c1')['actionStatus'] == 'FINISHED'


@pytest.mark.parametrize('params,why', [({}, '실행 중 order 없음'), ({'orderId': 'other'}, '다름')])
def test_cancel_without_matching_order_fails_with_no_order_to_cancel(params, why):
    """쉬는 중이거나 orderId가 다르면 cancelOrder FAILED + NO_ORDER_TO_CANCEL(WARNING, actionId 참조)."""
    bus, world = Bus(), World(hold_action='pick')
    core = make_core(bus, world, threaded=True)
    if params:
        assert core.on_order_payload(json.dumps(order()))
        assert world.entered.wait(WAIT_S)

    send(core, instant(act('c1', 'cancelOrder', **params)))

    st = core.build_state()
    assert instant_state(st, 'c1')['actionStatus'] == 'FAILED' and why in instant_state(st, 'c1')['actionResult']
    err = st['errors'][-1]
    assert (err['errorType'], err['errorLevel']) == (vm.NO_ORDER_TO_CANCEL, 'WARNING')
    assert err['errorReferences'] == [{'referenceKey': 'actionId', 'referenceValue': 'c1'}]
    assert ('cancel_nav',) not in world.calls
    world.release.set()
    join(core)


def test_second_cancel_fails_and_order_after_cancel_rules():
    """두 번째 cancelOrder는 FAILED. 취소한 orderId의 갱신은 ORDER_UPDATE_FOLLOWING_CANCEL, 새 orderId는 받음."""
    bus, world = Bus(), World(hold_action='pick')
    core = make_core(bus, world, threaded=True)

    assert core.on_order_payload(json.dumps(order()))
    assert world.entered.wait(WAIT_S)
    send(core, instant(act('c1', 'cancelOrder'), act('c2', 'cancelOrder')))
    assert instant_state(core.build_state(), 'c2')['actionStatus'] == 'FAILED'
    world.release.set()
    join(core)

    assert not core.on_order_payload(json.dumps(order(orderUpdateId=1)))
    assert core.build_state()['errors'][-1]['errorType'] == vm.ORDER_UPDATE_FOLLOWING_CANCEL

    world.hold_action = None
    assert core.on_order_payload(json.dumps(order(orderId='job-2')))
    join(core)
    st = bus.states()[-1]
    assert core.runner.result == 'SUCCEEDED' and st['orderId'] == 'job-2'
    assert vm.NO_ORDER_TO_CANCEL not in error_types(st)          # 「새 order를 받을 때까지」
    assert {s['actionId'] for s in st['instantActionStates']} == {'c1', 'c2'}   # instant 상태는 남음


# ── 거부 ─────────────────────────────────────────────────────────────

@pytest.mark.parametrize('bad', [
    act('x1', 'startPause'),                                   # VDA 필수 동작이지만 이번 범위 밖(A 결정 가)
    act('x1', 'pick'),                                         # order 동작 이름도 instant로는 안 받음
    {'actionId': 'x1', 'actionType': 'stopCharging', 'blockingType': 'HARD'},   # 스키마: NONE만
    {'actionId': 'x1', 'actionType': 'stopCharging', 'blockingType': 'NONE', 'actionParameters': [{'k': 1}]},
])
def test_unsupported_or_malformed_action_rejected(bad):
    """지원하지 않거나 형이 틀린 instant action → FAILED 상태 + INVALID_INSTANT_ACTION(WARNING, actionId 참조)."""
    bus, world = Bus(), World()
    core = make_core(bus, world)

    send(core, instant(bad))

    st = bus.states()[-1]
    assert instant_state(st, 'x1')['actionStatus'] == 'FAILED'
    err = st['errors'][-1]
    assert (err['errorType'], err['errorLevel']) == (vm.INVALID_INSTANT_ACTION, 'WARNING')
    assert err['errorReferences'] == [{'referenceKey': 'actionId', 'referenceValue': 'x1'}]
    assert world.calls == []


def test_action_without_id_rejected_without_state():
    """actionId가 없으면 상태는 남길 수 없고 오류만(참조 topic)."""
    bus = Bus()
    core = make_core(bus, World())
    send(core, instant({'actionType': 'stopCharging', 'blockingType': 'NONE'}))
    st = bus.states()[-1]
    assert st['instantActionStates'] == []
    assert st['errors'][-1]['errorType'] == vm.INVALID_INSTANT_ACTION


def test_duplicate_action_id_rejected():
    """이미 받은 actionId를 다시 받으면 실행하지 않고 INVALID_INSTANT_ACTION(상태 하나만 유지)."""
    bus, world = Bus(), World()
    core = make_core(bus, world)
    send(core, instant(act('s1', 'stopCharging')))
    send(core, instant(act('s1', 'stopCharging'), header_id=1))

    st = bus.states()[-1]
    assert len(st['instantActionStates']) == 1 and world.calls == [('act', 'battery/stop_charging')]
    assert st['errors'][-1]['errorType'] == vm.INVALID_INSTANT_ACTION


@pytest.mark.parametrize('payload', [b'{not json', json.dumps({'actions': []}).encode(),
                                     json.dumps(dict(instant(), actions='x')).encode()])
def test_malformed_message_rejected_as_a_whole(payload):
    """JSON이 아니거나 머리·actions가 틀린 메시지는 아무것도 실행하지 않고 VALIDATION_FAILURE(참조 topic)."""
    bus, world = Bus(), World()
    core = make_core(bus, world)
    assert core.on_mqtt_message(core.topics.topic('instantActions'), payload)
    st = bus.states()[-1]
    assert st['instantActionStates'] == [] and world.calls == []
    assert st['errors'][-1]['errorType'] == vm.VALIDATION_FAILURE
    assert {'referenceKey': 'topic', 'referenceValue': 'instantActions'} in st['errors'][-1]['errorReferences']


@pytest.mark.parametrize('payload, kind', [(b'{not json', 'JSONDecodeError'), (b'\x80abc', 'UnicodeDecodeError')])
def test_unparsable_instant_actions_reports_parse_error(payload, kind):
    """JSON으로 못 읽는 instantActions는 VALIDATION_FAILURE이고 설명에 원래 해석 예외가 남는다(「필수 필드 없음」이 아님, #551)."""
    bus, world = Bus(), World()
    core = make_core(bus, world)
    assert core.on_mqtt_message(core.topics.topic('instantActions'), payload)

    st = bus.states()[-1]
    err = st['errors'][-1]
    assert err['errorType'] == vm.VALIDATION_FAILURE and err['errorLevel'] == 'WARNING'
    assert 'JSON 해석 실패' in err['errorDescription'] and kind in err['errorDescription']
    assert '필수 필드' not in err['errorDescription']
    assert {'referenceKey': 'topic', 'referenceValue': 'instantActions'} in err['errorReferences']
    assert st['instantActionStates'] == [] and world.calls == []


def test_invalid_instant_error_lasts_until_next_accepted_instant_action():
    """INVALID_INSTANT_ACTION은 새 order에도 남고, 다음 instant action을 받으면 빠진다(VDA 표 9 보고 기간)."""
    bus, world = Bus(), World()
    core = make_core(bus, world)
    send(core, instant(act('x1', 'startPause')))

    assert core.on_order_payload(json.dumps(order()))
    assert vm.INVALID_INSTANT_ACTION in error_types(bus.states()[-1])

    send(core, instant(act('s1', 'stopCharging'), header_id=1))
    assert vm.INVALID_INSTANT_ACTION not in error_types(bus.states()[-1])


def test_instant_states_are_bounded_dropping_oldest_finished():
    """상태 목록은 상한까지만: 끝난 것부터 오래된 순으로 버린다."""
    bus = Bus()
    core = make_core(bus, World())
    for i in range(MAX_INSTANT_STATES + 5):
        send(core, instant(act(f's{i}', 'stopCharging'), header_id=i))
    ids = [s['actionId'] for s in core.build_state()['instantActionStates']]
    assert len(ids) == MAX_INSTANT_STATES and ids[0] == 's5' and ids[-1] == f's{MAX_INSTANT_STATES + 4}'


def test_action_id_dropped_from_states_is_still_a_duplicate():
    """상태 목록 상한(100)을 넘겨 101개를 처리해 첫 actionId가 목록에서 빠져도, 다시 오면 중복으로 거른다(#551)."""
    bus, world = Bus(), World()
    core = make_core(bus, world)
    for i in range(MAX_INSTANT_STATES + 1):
        send(core, instant(act(f's{i}', 'stopCharging'), header_id=i))
    assert 's0' not in [s['actionId'] for s in core.build_state()['instantActionStates']]
    calls = len(world.calls)

    send(core, instant(act('s0', 'stopCharging'), header_id=MAX_INSTANT_STATES + 1))
    st = bus.states()[-1]
    assert len(world.calls) == calls                                   # 다시 실행하지 않음
    assert st['errors'][-1]['errorType'] == vm.INVALID_INSTANT_ACTION
    assert '이미 받음' in st['errors'][-1]['errorDescription']
    assert 's0' not in [s['actionId'] for s in st['instantActionStates']]


def test_seen_action_ids_are_bounded():
    """받은 actionId 기억은 상한(상태 상한보다 큼)까지만: 넘으면 가장 오래된 id부터 잊어 다시 받는다."""
    assert MAX_SEEN_ACTION_IDS > MAX_INSTANT_STATES
    bus, world = Bus(), World()
    core = make_core(bus, world)
    for i in range(MAX_SEEN_ACTION_IDS + 1):
        send(core, instant(act(f's{i}', 'stopCharging'), header_id=i))
    calls = len(world.calls)

    send(core, instant(act('s0', 'stopCharging'), header_id=MAX_SEEN_ACTION_IDS + 1))
    assert len(world.calls) == calls + 1                               # 잊은 id는 새로 받음
    send(core, instant(act('s2', 'stopCharging'), header_id=MAX_SEEN_ACTION_IDS + 2))
    assert len(world.calls) == calls + 1                               # 아직 기억하는 id는 중복


# ── 공식 스키마 ──────────────────────────────────────────────────────

@pytest.mark.skipif(not SCHEMA_DIR, reason='EYETOARM_VDA_SCHEMA_DIR 없음(공식 스키마 사본 경로)')
def test_messages_match_official_schema():
    """시험 instantActions와 instantActionStates가 찬 state가 VDA 공식 스키마를 통과한다."""
    jsonschema = pytest.importorskip('jsonschema')

    def load(name):
        """스키마 파일 하나."""
        with open(os.path.join(SCHEMA_DIR, name + '.schema'), encoding='utf-8') as f:
            return json.load(f)

    bus, world = Bus(), World(charge_ok=False)
    core = make_core(bus, world)
    msg = instant(act('s1', 'stopCharging'), act('c1', 'cancelOrder', orderId='job-9'), act('x1', 'startPause'))
    jsonschema.validate(msg, load('instantActions'))
    jsonschema.validate(json.loads(E_STOP_CHARGING), load('instantActions'))     # E가 보내는 메시지도 스키마 통과
    send(core, msg)

    st = bus.states()[-1]
    assert [s['actionStatus'] for s in st['instantActionStates']] == ['FAILED', 'FAILED', 'FAILED']
    jsonschema.validate(st, load('state'))
    with pytest.raises(jsonschema.ValidationError):
        jsonschema.validate(dict(msg, actions=[dict(act('y', 'stopCharging'), blockingType='HARD')]),
                            load('instantActions'))
