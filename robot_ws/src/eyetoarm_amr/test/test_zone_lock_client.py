"""교대 구역 잠금 클라이언트 시험(#523, A 로봇 실행 상세설계 §6.3). 가짜 ZoneLock 서비스·주행으로 OrderRunner와 함께 돌린다.

마지막 두 시험은 rclpy로 연결부 노드를 실제로 띄워, `zone_lock_enabled`를 켜도 시작하고(바꾸기 전 코드는 시작 실패)
진짜 ROS 서비스 호출로 잠금을 받는지 본다.
"""
import os
import threading
import time
import uuid

import pytest

from eyetoarm_amr import vda_messages as vm
from eyetoarm_amr.order_runner import NoZoneLock, OrderRunner, Outcome, Ports
from eyetoarm_amr.settings import parse_settings, parse_zone_table
from eyetoarm_amr.zone_lock_client import LockReply, ZoneLockCallError, ZoneLockClient, ZoneLockTiming

from test_vda_messages import order

ACTION_MAP = {'pick': 'lift/pick', 'drop': 'lift/drop', 'startCharging': 'battery/start_charging',
              'stopCharging': 'battery/stop_charging'}
FAST = ZoneLockTiming(retry_interval_s=0.001, max_wait_s=0.05, renew_margin_s=5.0, renew_check_s=0.01)
SEC = 1_000_000_000


class FakeService:
    """가짜 ZoneLock 서비스: ACQUIRE마다 정해 둔 응답을 차례로 주고(다 쓰면 받음), 부른 내용을 모두 기록한다."""

    def __init__(self, log, script=(), lease_ns=20 * SEC, now=lambda: 0):
        """script: ACQUIRE(새 요청) 응답 차례. 'GRANT' 또는 거절 사유, 예외 객체면 그것을 낸다."""
        self.log = log
        self.script = list(script)
        self.lease_ns = lease_ns
        self.now = now
        self.renew_reply = None           # 갱신 응답을 바꿀 때(거절 사유)
        self.release_reason = ''          # 반납을 거절할 때
        self.seq = 0

    def __call__(self, zone_id, action, lease_id, requester, serial):
        """요청 하나 처리."""
        self.log.append(('srv', action, zone_id, lease_id, requester, serial))

        # 1) 반납
        if action == 'RELEASE':
            return LockReply(not self.release_reason, holder='NONE', reason=self.release_reason)

        # 2) 갱신(같은 lease_id로 ACQUIRE)
        if lease_id:
            if self.renew_reply:
                return LockReply(False, holder='AMR', reason=self.renew_reply)
            return LockReply(True, lease_id, self.now() + self.lease_ns, 'AMR')

        # 3) 새 요청
        step = self.script.pop(0) if self.script else 'GRANT'
        if isinstance(step, Exception):
            raise step
        if step != 'GRANT':
            return LockReply(False, holder='ARM', reason=step)
        self.seq += 1
        return LockReply(True, f'L{self.seq}', self.now() + self.lease_ns, 'AMR')


class World:
    """가짜 서비스·주행·동작을 한 기록(log)에 모아 차례를 본다."""

    def __init__(self, zones, script=(), nav_fail=(), timing=FAST):
        """zones: nodeId → zone_id."""
        self.log = []
        self.now_ns = 0
        self.service = FakeService(self.log, script, now=lambda: self.now_ns)
        self.client = ZoneLockClient(self.service, lambda: self.now_ns, zones, 'amr1', timing)
        self.nav_fail = set(nav_fail)

    def navigate(self, node_id, target):
        """주행 기록."""
        self.log.append(('nav', node_id))
        return Outcome(node_id not in self.nav_fail, 'nav')

    def run_action(self, service, action_type, params):
        """동작 기록."""
        self.log.append(('act', service))
        return Outcome(True, 'ok')

    def runner(self, lock=None):
        """이 세계를 쓰는 OrderRunner."""
        return OrderRunner(Ports(self.navigate, self.run_action, lock or self.client), ACTION_MAP, {})

    def steps(self):
        """기록을 (종류, 이름) 짧은 꼴로."""
        return [(e[0], e[1]) if e[0] != 'srv' else ('srv', f'{e[1]} {e[2]}') for e in self.log]


def run_order(world, msg=None):
    """order 하나를 받아 끝까지 실행하고 결과·state 사본을 돌려준다."""
    runner = world.runner()
    assert runner.receive(msg or order())
    return runner.run(), runner.snapshot()


def two_zone_order():
    """A(구역) → B(구역) → C(구역 밖) 세 node order."""
    msg = order(orderId='job-3')
    msg['nodes'].append({'nodeId': 'C', 'sequenceId': 4, 'released': True,
                         'nodePosition': {'x': 5.0, 'y': 2.0, 'mapId': 'map'}, 'actions': []})
    msg['edges'].append({'edgeId': 'e2', 'sequenceId': 3, 'released': True, 'actions': []})
    return msg


# ── 받음·기다림 ─────────────────────────────────────────────────────

def test_granted_lock_lets_the_robot_drive_in():
    """구역 node B: ACQUIRE를 받은 뒤에야 B로 주행하고 order가 성공한다. 요청자는 AMR·serial."""
    w = World({'B': 'HANDOVER'})

    result, _ = run_order(w)

    assert result == 'SUCCEEDED'
    assert w.steps() == [('nav', 'A'), ('act', 'lift/pick'), ('srv', 'ACQUIRE HANDOVER'), ('nav', 'B'),
                         ('act', 'lift/drop')]
    assert w.log[2][3:] == ('', 'AMR', 'amr1')


def test_queued_then_granted_waits_in_front_of_the_node():
    """QUEUED·HELD_BY_OTHER 뒤 받으면 그동안 주행하지 않고 다시 물은 뒤 들어간다."""
    w = World({'B': 'HANDOVER'}, script=['QUEUED', 'HELD_BY_OTHER', 'GRANT'])

    result, _ = run_order(w)

    assert result == 'SUCCEEDED'
    assert [s for s in w.steps() if s[0] != 'act'] == [('nav', 'A')] + [('srv', 'ACQUIRE HANDOVER')] * 3 + [('nav', 'B')]


def test_held_by_other_past_the_wait_limit_fails_the_node():
    """상한(max_wait_s)을 넘도록 HELD_BY_OTHER면 B로 가지 않고 order가 실패하며 사유가 errors에 남는다."""
    w = World({'B': 'HANDOVER'}, script=['HELD_BY_OTHER'] * 10_000)

    started = time.monotonic()
    result, snap = run_order(w)

    assert result == 'FAILED' and time.monotonic() - started < 2.0
    assert ('nav', 'B') not in w.steps()
    error = snap['errors'][-1]
    assert error['errorType'] == vm.NODE_UNREACHABLE and 'WAIT_TIMEOUT' in error['errorDescription']
    assert snap['actionStates'][1]['actionStatus'] == 'FAILED'


@pytest.mark.parametrize('step, reason', [
    ('UNKNOWN_ZONE', 'UNKNOWN_ZONE'),
    ('LEASE_MISMATCH', 'LEASE_MISMATCH'),
    ('AGENT_OFF', 'AGENT_OFF'),
    (ZoneLockCallError('SERVICE_UNAVAILABLE', '/central_agent/zone_lock 없음'), 'SERVICE_UNAVAILABLE'),
    (ZoneLockCallError('TIMEOUT', '응답 없음'), 'TIMEOUT'),
])
def test_error_reasons_fail_the_node_without_driving_in(step, reason):
    """다시 물을 수 없는 사유·서비스 없음·시간 초과는 바로 그 node 이동 실패(조용히 들어가지 않음)."""
    w = World({'B': 'HANDOVER'}, script=[step])

    result, snap = run_order(w)

    assert result == 'FAILED'
    assert ('nav', 'B') not in w.steps()
    assert reason in snap['errors'][-1]['errorDescription']
    assert reason in w.client.last_failure


# ── 반납 ────────────────────────────────────────────────────────────

def test_release_after_arriving_outside_the_zone():
    """A(구역) → B(밖): B에 도착한 뒤에 A의 구역을 반납한다(떠나기 전에 반납하지 않음)."""
    w = World({'A': 'HANDOVER'})

    result, _ = run_order(w)

    assert result == 'SUCCEEDED'
    assert [s for s in w.steps() if s[0] != 'act'] == [('srv', 'ACQUIRE HANDOVER'), ('nav', 'A'), ('nav', 'B'),
                                                       ('srv', 'RELEASE HANDOVER')]
    assert [e[:4] for e in w.log if e[1] == 'RELEASE'] == [('srv', 'RELEASE', 'HANDOVER', 'L1')]
    assert w.client.held() == {}


def test_same_zone_nodes_keep_one_lease_until_leaving():
    """A·B가 같은 구역이면 ACQUIRE 한 번, B 도착 때 반납하지 않고 밖(C)에 도착한 뒤 한 번 반납한다."""
    w = World({'A': 'HANDOVER', 'B': 'HANDOVER'})

    result, _ = run_order(w, two_zone_order())

    assert result == 'SUCCEEDED'
    assert [s for s in w.steps() if s[0] != 'act'] == [
        ('srv', 'ACQUIRE HANDOVER'), ('nav', 'A'), ('nav', 'B'), ('nav', 'C'), ('srv', 'RELEASE HANDOVER')]


def test_lease_kept_across_orders_until_the_next_order_leaves():
    """order가 구역 node B에서 끝나면 임대를 쥔 채 두고, 다음 order가 밖 node에 도착하면 반납한다."""
    w = World({'B': 'HANDOVER'})
    runner = w.runner()
    assert runner.receive(order()) and runner.run() == 'SUCCEEDED'
    assert set(w.client.held()) == {'HANDOVER'}

    nxt = order(orderId='job-2')
    nxt['nodes'] = [{'nodeId': 'C', 'sequenceId': 0, 'released': True,
                     'nodePosition': {'x': 5.0, 'y': 2.0, 'mapId': 'map'}, 'actions': []}]
    nxt['edges'] = []
    assert runner.receive(nxt) and runner.run() == 'SUCCEEDED'

    assert w.steps()[-2:] == [('nav', 'C'), ('srv', 'RELEASE HANDOVER')]
    assert w.client.held() == {}


def test_drive_failure_inside_the_zone_keeps_the_lease():
    """구역 node B로 가다 주행이 실패하면 로봇이 구역 안일 수 있으므로 반납하지 않는다."""
    w = World({'B': 'HANDOVER'}, nav_fail={'B'})

    result, _ = run_order(w)

    assert result == 'FAILED'
    assert ('srv', 'RELEASE HANDOVER') not in w.steps()
    assert set(w.client.held()) == {'HANDOVER'}


def test_release_refused_is_recorded_not_raised():
    """반납이 거절되면 예외 없이 실패 사유를 남기고, 그 임대는 더 갱신하지 않는다."""
    w = World({'A': 'HANDOVER'})
    w.service.release_reason = 'LEASE_MISMATCH'

    result, _ = run_order(w)

    assert result == 'SUCCEEDED'
    assert 'RELEASE LEASE_MISMATCH' in w.client.last_failure
    assert w.client.held() == {}


# ── 임대 갱신 ───────────────────────────────────────────────────────

def test_renewal_goes_out_before_the_lease_ends():
    """임대 끝(20 s)의 여유(5 s) 안에 들어오면 같은 lease_id로 ACQUIRE해 갱신한다. 그 전에는 부르지 않는다."""
    w = World({'B': 'HANDOVER'})
    assert w.client.acquire('B')
    assert w.client.held() == {'HANDOVER': ('L1', 20 * SEC)}

    w.now_ns = 14 * SEC
    w.client.renew_due()
    assert [e for e in w.log if e[3]] == []

    w.now_ns = 15 * SEC + 1
    w.client.renew_due()
    assert w.log[-1][:4] == ('srv', 'ACQUIRE', 'HANDOVER', 'L1')
    assert w.client.held() == {'HANDOVER': ('L1', 35 * SEC + 1)}


def test_renewal_thread_renews_while_holding():
    """갱신 스레드가 돌면 실행 스레드가 아무것도 하지 않아도 임대 끝 전에 갱신이 나간다."""
    w = World({'B': 'HANDOVER'})
    assert w.client.acquire('B')
    w.now_ns = 16 * SEC
    w.client.start()
    try:
        deadline = time.monotonic() + 2.0
        while w.client.held()['HANDOVER'][1] == 20 * SEC and time.monotonic() < deadline:
            time.sleep(0.01)
    finally:
        w.client.close()

    assert w.client.held()['HANDOVER'][1] == 36 * SEC


def test_renewal_lease_mismatch_drops_the_lease():
    """갱신이 LEASE_MISMATCH면 임대를 잃은 것으로 보고 표에서 빼고 사유를 남긴다. 다음 acquire는 새로 요청한다."""
    w = World({'B': 'HANDOVER'})
    assert w.client.acquire('B')
    w.service.renew_reply = 'LEASE_MISMATCH'
    w.now_ns = 16 * SEC

    w.client.renew_due()

    assert w.client.held() == {} and 'RENEW LEASE_MISMATCH' in w.client.last_failure
    assert w.client.acquire('B') and w.log[-1][:4] == ('srv', 'ACQUIRE', 'HANDOVER', '')


def test_renewal_timeout_keeps_trying():
    """갱신이 AGENT_OFF 등으로 거절돼도 LEASE_MISMATCH가 아니면 임대를 쥔 채 다음 주기에 다시 갱신한다."""
    w = World({'B': 'HANDOVER'})
    assert w.client.acquire('B')
    w.service.renew_reply = 'AGENT_OFF'
    w.now_ns = 16 * SEC

    w.client.renew_due()
    assert set(w.client.held()) == {'HANDOVER'} and 'RENEW AGENT_OFF' in w.client.last_failure

    w.service.renew_reply = None
    w.client.renew_due()
    assert w.client.held()['HANDOVER'][1] == 36 * SEC


# ── 꺼짐·설정 ───────────────────────────────────────────────────────

def test_disabled_lock_changes_nothing():
    """꺼짐(NoZoneLock)이면 잠금 호출 없이 예전과 같은 차례로 주행·동작한다."""
    w = World({'B': 'HANDOVER'})

    runner = w.runner(NoZoneLock())
    assert runner.receive(order())
    result = runner.run()

    assert result == 'SUCCEEDED'
    assert w.steps() == [('nav', 'A'), ('act', 'lift/pick'), ('nav', 'B'), ('act', 'lift/drop')]


def test_zone_table_holds_node_lists_and_per_slot_zones():
    """표 형식 하나로 「구역 하나에 node 여럿」과 「자리마다 구역 하나」를 모두 담는다."""
    assert parse_zone_table({'zones': {'HANDOVER': ['S1', 'S2']}}) == {'S1': 'HANDOVER', 'S2': 'HANDOVER'}
    assert parse_zone_table({'zones': {'Z_S1': ['S1'], 'Z_S2': ['S2']}}) == {'S1': 'Z_S1', 'S2': 'Z_S2'}
    assert parse_settings({}, 'map').zone_of_node == {}
    assert parse_settings({'zone_lock': {'zones': {'H': ['A']}}}, 'map').zone_of_node == {'A': 'H'}


@pytest.mark.parametrize('section', [
    {'zones': {'H': ['A'], 'K': ['A']}},     # node 하나가 두 구역
    {'zones': {'H': []}},                    # 빈 목록
    {'zones': {'H': ['']}},                  # 빈 nodeId
    {'zones': ['H']},                        # 사전이 아님
    {'zones': {'': ['A']}},                  # 빈 zone_id
])
def test_bad_zone_table_is_rejected(section):
    """잘못된 교대 구역 표는 ValueError(조용히 무시하지 않음)."""
    with pytest.raises(ValueError):
        parse_zone_table(section)


@pytest.mark.parametrize('kw', [{'retry_interval_s': 0.0}, {'max_wait_s': -1.0}, {'renew_margin_s': float('nan')},
                                {'renew_check_s': True}])
def test_bad_timing_is_rejected(kw):
    """0 이하·NaN·bool 시간 값은 거부한다."""
    with pytest.raises(ValueError):
        ZoneLockTiming(**kw)


# ── 연결부 노드(rclpy) ───────────────────────────────────────────────

@pytest.fixture
def ros_node_factory(tmp_path):
    """연결부 노드를 매개변수와 함께 만들고, 가짜 E ZoneLock 서비스 노드와 실행기를 다른 스레드에서 돌린다."""
    rclpy = pytest.importorskip('rclpy')
    from rclpy.executors import MultiThreadedExecutor
    from eyetoarm_interfaces.srv import ZoneLock

    config = tmp_path / 'vda.yaml'
    config.write_text('zone_lock:\n  zones:\n    HANDOVER: [B]\n', encoding='utf-8')
    service_name = f'/zone_lock_test_{os.getpid()}_{uuid.uuid4().hex[:8]}'
    made = []

    def make(enabled, with_service=True, refuse_release=False):
        """노드 하나(와 가짜 서비스) 만들기. refuse_release면 가짜 E가 RELEASE를 거절한다."""
        args = ['--ros-args', '-p', f'zone_lock_enabled:={"true" if enabled else "false"}',
                '-p', f'config_file:={config}', '-p', f'zone_lock_service:={service_name}',
                '-p', 'mqtt_port:=1', '-p', 'nav_server_wait_s:=0.5', '-p', 'zone_lock_call_timeout_s:=1.0']
        rclpy.init(args=args)
        from eyetoarm_amr.vda_connector_node import VdaConnectorNode
        executor = MultiThreadedExecutor()
        node = VdaConnectorNode()
        executor.add_node(node)
        requests = []
        if with_service:
            server = rclpy.create_node(f'fake_central_agent_{uuid.uuid4().hex[:8]}')

            def handle(request, response):
                """가짜 E: 언제나 준다."""
                requests.append((request.zone_id, request.action, request.requester, request.serial))
                if refuse_release and request.action == 'RELEASE':
                    response.granted, response.holder, response.reason = False, 'AMR', 'LEASE_MISMATCH'
                    return response
                response.granted, response.lease_id, response.lease_until_ns, response.holder = True, 'L9', 99, 'AMR'
                return response

            server.create_service(ZoneLock, service_name, handle)
            executor.add_node(server)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        made.append((node, executor))
        return node, requests

    yield make

    for node, executor in made:
        node.shutdown_connection()
        executor.shutdown()
        node.destroy_node()
    rclpy.try_shutdown()


def test_enabled_node_starts_and_gets_the_lock_over_ros(ros_node_factory):
    """zone_lock_enabled를 켜도 노드가 시작하고(바꾸기 전 코드는 RuntimeError), 진짜 서비스로 잠금을 받는다."""
    node, requests = ros_node_factory(True)

    assert isinstance(node._zone_lock, ZoneLockClient)
    assert node._zone_lock.acquire('B')
    assert requests == [('HANDOVER', 'ACQUIRE', 'AMR', 'amr_1')]       # 노드 기본 serial_number(12/2 확정)
    assert node._zone_lock.held() == {'HANDOVER': ('L9', 99)}


def test_enabled_node_without_service_fails_the_node(ros_node_factory):
    """켰는데 E 서비스가 없으면 그 node는 SERVICE_UNAVAILABLE로 실패한다."""
    node, _ = ros_node_factory(True, with_service=False)

    assert not node._zone_lock.acquire('B')
    assert 'SERVICE_UNAVAILABLE' in node._zone_lock.last_failure


def test_disabled_node_keeps_no_zone_lock(ros_node_factory):
    """기본(꺼짐)이면 설정 표가 있어도 NoZoneLock이고 서비스를 부르지 않는다."""
    node, requests = ros_node_factory(False)

    assert isinstance(node._zone_lock, NoZoneLock)
    assert node._zone_lock.acquire('B') and requests == []


def test_node_logs_info_then_error_from_the_zone_lock_without_crashing(ros_node_factory):
    """받음(info) 뒤 반납 거절(error)을 진짜 노드 로거로 남겨도 예외가 없다(#524 r1: 한 호출 자리에서 심각도가 바뀌면 rclpy ValueError)."""
    node, requests = ros_node_factory(True, refuse_release=True)

    assert node._zone_lock.acquire('B')          # 받음 → info
    assert node._zone_lock.acquire('C')          # 구역 밖 node로 감(실제 순서: 다음 node 잠금 → 도착 → 앞 node 반납)
    node._zone_lock.release('B')                 # 반납 거절 → error(바꾸기 전 코드는 여기서 ValueError)

    assert [r[1] for r in requests] == ['ACQUIRE', 'RELEASE']
    assert 'LEASE_MISMATCH' in node._zone_lock.last_failure
