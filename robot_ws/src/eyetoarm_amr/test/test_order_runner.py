"""order 받기·순서 실행·성공/실패 판정 시험(주행·동작은 가짜)."""
import copy

from eyetoarm_amr import vda_messages as vm
from eyetoarm_amr.order_runner import NavTarget, OrderRunner, Outcome, Ports

from test_vda_messages import order

ACTION_MAP = {'pick': 'lift/pick', 'drop': 'lift/drop', 'startCharging': 'battery/start_charging',
              'stopCharging': 'battery/stop_charging'}


class Fake:
    """주행·동작 가짜: 부른 차례를 기록하고 정해 둔 결과를 돌려준다."""

    def __init__(self, nav_fail=(), action_fail=()):
        """실패시킬 node·actionType을 정한다."""
        self.calls = []
        self.nav_fail = set(nav_fail)
        self.action_fail = set(action_fail)
        self.snapshots = []

    def navigate(self, node_id, target):
        """주행 기록, 정한 node면 실패."""
        self.calls.append(('nav', node_id, target))
        return Outcome(node_id not in self.nav_fail, 'nav')

    def run_action(self, service, action_type, params):
        """동작 기록, 정한 actionType이면 실패."""
        self.calls.append(('act', service, params))
        return Outcome(action_type not in self.action_fail, f'{action_type} 결과')


def make(fake, **kw):
    """가짜를 쓴 OrderRunner. on_change마다 사본을 남긴다."""
    runner = None

    def on_change():
        """상태 사본 기록."""
        if runner is not None:
            fake.snapshots.append(runner.snapshot())

    runner = OrderRunner(Ports(fake.navigate, fake.run_action), ACTION_MAP,
                         {'T': NavTarget(9.0, 8.0, 0.0, 'map')}, on_change, **kw)
    return runner


def test_order_runs_nodes_edges_actions_in_order():
    """node 주행 → node action → edge → 다음 node 주행 → action 차례로 실행하고 성공한다."""
    fake = Fake()
    r = make(fake)

    assert r.receive(order())
    assert r.run() == 'SUCCEEDED'

    kinds = [(c[0], c[1]) for c in fake.calls]
    assert kinds == [('nav', 'A'), ('act', 'lift/pick'), ('nav', 'B'), ('act', 'lift/drop')]
    snap = r.snapshot()
    assert [a['actionStatus'] for a in snap['actionStates']] == ['FINISHED', 'FINISHED']
    assert snap['lastNodeId'] == 'B' and snap['lastNodeSequenceId'] == 2
    assert snap['nodeStates'] == [] and snap['edgeStates'] == [] and not r.active


def test_state_tracks_driving_and_remaining_nodes():
    """주행 중 driving=true, 도착하면 지나온 node·edge가 상태 목록에서 빠진다."""
    fake = Fake()
    r = make(fake)
    r.receive(order())
    r.run()

    assert any(s['driving'] for s in fake.snapshots)
    after_a = next(s for s in fake.snapshots if s['lastNodeId'] == 'A')
    assert [n['nodeId'] for n in after_a['nodeStates']] == ['B']
    assert [e['edgeId'] for e in after_a['edgeStates']] == ['e1']


def test_node_without_position_uses_table():
    """nodePosition이 없는 node는 설정 표 좌표로 주행한다."""
    fake = Fake()
    r = make(fake)
    msg = order()
    msg['nodes'][1]['nodeId'] = 'T'
    del msg['nodes'][1]['nodePosition']

    assert r.receive(msg) and r.run() == 'SUCCEEDED'
    assert fake.calls[2] == ('nav', 'T', NavTarget(9.0, 8.0, 0.0, 'map'))


def test_unknown_node_rejected_no_route():
    """좌표를 모르는 node가 있으면 NO_ROUTE_TO_TARGET으로 거부한다."""
    r = make(Fake())
    msg = order()
    del msg['nodes'][1]['nodePosition']

    assert not r.receive(msg)
    assert r.snapshot()['errors'][-1]['errorType'] == vm.NO_ROUTE_TO_TARGET


def test_action_failure_fails_order_and_rest():
    """pick 실패 → 그 action FAILED, 남은 action도 FAILED, 오류 추가, 주행 중단."""
    fake = Fake(action_fail={'pick'})
    r = make(fake)
    r.receive(order())

    assert r.run() == 'FAILED'
    snap = r.snapshot()
    assert [a['actionStatus'] for a in snap['actionStates']] == ['FAILED', 'FAILED']
    assert snap['actionStates'][0]['actionResult'] == 'pick 결과'
    assert snap['errors'][-1]['errorType'] == vm.ACTION_FAILED
    assert [c[1] for c in fake.calls if c[0] == 'nav'] == ['A']


def test_navigation_failure_marks_actions_failed():
    """주행 실패 → NODE_UNREACHABLE 오류, 실행 못 한 action은 FAILED(E 판정이 실패로 잡도록)."""
    fake = Fake(nav_fail={'A'})
    r = make(fake)
    r.receive(order())

    assert r.run() == 'FAILED'
    snap = r.snapshot()
    assert snap['errors'][-1]['errorType'] == vm.NODE_UNREACHABLE
    assert snap['errors'][-1]['errorLevel'] == 'CRITICAL'
    assert all(a['actionStatus'] == 'FAILED' for a in snap['actionStates'])


def test_navigation_exception_is_failure_not_crash():
    """주행 함수가 예외를 내도 실행 스레드가 죽지 않고 실패로 끝난다."""
    fake = Fake()

    def boom(node_id, target):
        """늘 예외."""
        raise RuntimeError('nav down')

    fake.navigate = boom
    r = make(fake)
    r.receive(order())

    assert r.run() == 'FAILED'
    assert 'nav down' in r.snapshot()['errors'][-1]['errorDescription']


def test_retry_with_new_order_id_accepted_after_failure():
    """실패 뒤 새 orderId로 재시도하면 받고, 이전 오류는 지운다."""
    fake = Fake(action_fail={'pick'})
    r = make(fake)
    r.receive(order())
    r.run()

    fake.action_fail.clear()
    assert r.receive(order(orderId='job-1-retry1'))
    assert r.snapshot()['errors'] == []
    assert r.run() == 'SUCCEEDED'


def test_same_order_resent_is_duplicate():
    """같은 orderId·orderUpdateId를 다시 받으면 SAME_ORDER_UPDATE_ID."""
    r = make(Fake())
    r.receive(order())
    r.run()

    assert not r.receive(order())
    assert r.snapshot()['errors'][-1]['errorType'] == vm.SAME_ORDER_UPDATE_ID


def test_order_update_not_supported():
    """같은 orderId에 더 큰 orderUpdateId(갱신)는 이번 범위에서 거부한다."""
    r = make(Fake())
    r.receive(order())
    r.run()

    assert not r.receive(order(orderUpdateId=1))
    assert r.snapshot()['errors'][-1]['errorType'] == vm.VALIDATION_FAILURE


def test_other_order_active_rejected():
    """실행 중에 다른 orderId가 오면 OTHER_ORDER_ACTIVE, 실행 중인 order는 그대로."""
    r = make(Fake())
    r.receive(order())

    assert not r.receive(order(orderId='job-2'))
    snap = r.snapshot()
    assert snap['orderId'] == 'job-1' and snap['errors'][-1]['errorType'] == vm.OTHER_ORDER_ACTIVE


def test_unknown_action_type_rejected():
    """설정에 없는 actionType은 INVALID_ORDER_ACTION."""
    r = make(Fake())
    msg = order()
    msg['nodes'][0]['actions'][0]['actionType'] = 'lift'

    assert not r.receive(msg)
    assert r.snapshot()['errors'][-1]['errorType'] == vm.INVALID_ORDER_ACTION


def test_only_released_part_runs():
    """released=false인 node·edge부터는 실행하지 않는다(상태 목록에는 남음)."""
    fake = Fake()
    r = make(fake)
    msg = order()
    msg['edges'][0]['released'] = False
    msg['nodes'][1]['released'] = False

    assert r.receive(msg) and r.run() == 'SUCCEEDED'
    assert [c[1] for c in fake.calls] == ['A', 'lift/pick']
    assert [n['nodeId'] for n in r.snapshot()['nodeStates']] == ['B']


def test_action_parameters_passed():
    """actionParameters는 key → value 사전으로 동작에 넘긴다."""
    fake = Fake()
    r = make(fake)
    msg = order()
    msg['nodes'][0]['actions'][0]['actionParameters'] = [{'key': 'loadId', 'value': 'pallet_1'}]

    r.receive(msg)
    r.run()
    assert fake.calls[1][2] == {'loadId': 'pallet_1'}


def test_first_node_not_driven_when_disabled():
    """drive_to_first_node=False면 첫 node는 주행 없이 도착 처리한다."""
    fake = Fake()
    r = make(fake, drive_to_first_node=False)
    r.receive(order())
    r.run()
    assert [c[1] for c in fake.calls if c[0] == 'nav'] == ['B']


def test_zone_lock_refusal_fails_order():
    """교대 구역 잠금을 못 얻으면 그 node로 가지 않고 실패한다(끼울 자리 동작 확인)."""

    class Refuse:
        """B에서 잠금을 거절하는 가짜."""

        def acquire(self, node_id):
            """B만 거절."""
            return node_id != 'B'

        def release(self, node_id):
            """할 일 없음."""
            pass

    fake = Fake()
    r = OrderRunner(Ports(fake.navigate, fake.run_action, Refuse()), ACTION_MAP, {})
    r.receive(order())

    assert r.run() == 'FAILED'
    assert [c[1] for c in fake.calls if c[0] == 'nav'] == ['A']


def test_bad_order_does_not_disturb_running_state():
    """잘못된 order는 errors만 더하고 실행 중 상태를 바꾸지 않는다."""
    r = make(Fake())
    r.receive(order())
    before = copy.deepcopy(r.snapshot())

    assert not r.receive({'nodes': 'x'})
    after = r.snapshot()
    assert after['actionStates'] == before['actionStates'] and r.active
    assert after['errors'][-1]['errorType'] == vm.VALIDATION_FAILURE


def with_load(msg, load_id='pallet_bolt_a'):
    """pick·drop action에 loadId 매개변수를 넣는다."""
    for node in msg['nodes']:
        for act in node['actions']:
            act['actionParameters'] = [{'key': 'loadId', 'value': load_id}]
    return msg


TEMPLATE_MAP = {'pick': 'lift/{loadId}/pick', 'drop': 'lift/{loadId}/drop'}


def test_load_id_selects_pallet_service():
    """action_map의 {loadId}를 VDA 매개변수 loadId로 채워 파레트별 서비스를 부른다."""
    fake = Fake()
    r = OrderRunner(Ports(fake.navigate, fake.run_action), TEMPLATE_MAP, {})

    assert r.receive(with_load(order())) and r.run() == 'SUCCEEDED'
    assert [c[1] for c in fake.calls if c[0] == 'act'] == ['lift/pallet_bolt_a/pick', 'lift/pallet_bolt_a/drop']


def test_missing_load_id_rejected_at_receive():
    """{loadId}가 필요한 동작에 loadId가 없으면 order를 받지 않는다(INVALID_ORDER_ACTION)."""
    r = OrderRunner(Ports(Fake().navigate, Fake().run_action), TEMPLATE_MAP, {})

    assert not r.receive(order())
    assert r.snapshot()['errors'][-1]['errorType'] == vm.INVALID_ORDER_ACTION


def test_bad_load_id_rejected():
    """서비스 이름을 바꿀 수 있는 loadId('/' 포함 등)는 거부한다."""
    r = OrderRunner(Ports(Fake().navigate, Fake().run_action), TEMPLATE_MAP, {})

    assert not r.receive(with_load(order(), 'a/../b'))
    assert r.snapshot()['errors'][-1]['errorType'] == vm.INVALID_ORDER_ACTION
