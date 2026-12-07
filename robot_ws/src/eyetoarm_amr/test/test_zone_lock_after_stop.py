"""취소·주행 실패 뒤 교대 구역 잠금 반납 시험(#590, A 로봇 실행 상세설계 §6.3·§9.9 「알려진 문제」).

규칙: 취소·실패 **직후**에는 쥔 잠금을 그대로 둔다(로봇이 구역 안일 수 있음, #523). 그 뒤 로봇이 다른 node에
실제로 주행해 도착하면, 그 node의 구역이 아닌 쥔 잠금은 도착 못 한 목표 node의 구역까지 모두 반납한다.
가짜 ZoneLock 서비스·주행은 test_zone_lock_client의 World를 쓴다.
"""
from eyetoarm_amr.order_runner import NoZoneLock, OrderRunner, Outcome, Ports

from test_vda_messages import order
from test_zone_lock_client import ACTION_MAP, SEC, World

ZONES = {'A': 'ZA', 'B': 'ZB', 'B2': 'ZB'}


class StopWorld(World):
    """B로 가는 주행에서 취소하거나(stop='cancel') 실패하는(stop='fail') 세계. 한 번만 멈춘다."""

    def __init__(self, stop, zones=None, script=()):
        """stop: 'cancel' 또는 'fail'."""
        super().__init__(zones or ZONES, script=script)
        self.stop = stop
        self.stopped = False
        self.runner_ref = None

    def navigate(self, node_id, target):
        """B로 처음 갈 때 멈춤: 취소면 runner.cancel을 걸고 실패를 돌려준다(Nav2 목표 취소됨과 같은 모양)."""
        if node_id == 'B' and not self.stopped:
            self.stopped = True
            self.log.append(('nav', node_id))
            if self.stop == 'cancel':
                assert self.runner_ref.cancel(None, lambda _cancelled_id: None) == ''
                return Outcome(False, 'Nav2 목표 취소됨')
            return Outcome(False, 'Nav2 상태 6')
        return super().navigate(node_id, target)

    def runner(self, lock=None, **kw):
        """이 세계를 쓰는 OrderRunner(취소를 걸 수 있게 기억)."""
        self.runner_ref = OrderRunner(Ports(self.navigate, self.run_action, lock or self.client), ACTION_MAP, {},
                                      **kw)
        return self.runner_ref


def one_node_order(order_id, *node_ids):
    """주어진 node들을 차례로 가는 action 없는 order."""
    msg = order(orderId=order_id)
    msg['nodes'] = [{'nodeId': n, 'sequenceId': 2 * i, 'released': True,
                     'nodePosition': {'x': float(i), 'y': 0.0, 'mapId': 'map'}, 'actions': []}
                    for i, n in enumerate(node_ids)]
    msg['edges'] = [{'edgeId': f'e{i}', 'sequenceId': 2 * i + 1, 'released': True, 'actions': []}
                    for i in range(len(node_ids) - 1)]
    return msg


def stopped_on_the_way_to_b(stop):
    """A(구역 ZA)에서 B(구역 ZB)로 가다 멈춘 세계와 runner. 멈춘 직후의 결과를 확인한다."""
    w = StopWorld(stop)
    runner = w.runner()
    assert runner.receive(order())
    assert runner.run() == ('CANCELLED' if stop == 'cancel' else 'FAILED')
    return w, runner


def srv_steps(w):
    """잠금 서비스 새 요청·반납만(갱신 제외) 차례대로."""
    return [f'{e[1]} {e[2]}' for e in w.log if e[0] == 'srv' and not (e[1] == 'ACQUIRE' and e[3])]


def renew_calls_after(w, start):
    """start 이후 기록에서 갱신(같은 lease_id로 ACQUIRE) 호출만."""
    return [e[2] for e in w.log[start:] if e[0] == 'srv' and e[1] == 'ACQUIRE' and e[3]]


# ── ①② 다른 곳에 도착하면 반납 ─────────────────────────────────────

def test_cancel_then_arrival_outside_releases_target_zone_and_stops_renewing():
    """① ZB로 가다 취소 → 새 order로 구역 밖 C에 도착하면 ZA·ZB 모두 반납되고 더는 갱신하지 않는다."""
    w, runner = stopped_on_the_way_to_b('cancel')

    assert runner.receive(one_node_order('job-2', 'C')) and runner.run() == 'SUCCEEDED'

    assert w.client.held() == {}
    assert srv_steps(w) == ['ACQUIRE ZA', 'ACQUIRE ZB', 'RELEASE ZA', 'RELEASE ZB']
    start = len(w.log)
    w.now_ns = 100 * SEC
    w.client.renew_due()
    assert renew_calls_after(w, start) == []


def test_drive_failure_then_arrival_outside_releases_target_zone():
    """② ZB로 가다 주행 실패(NODE_UNREACHABLE) → 새 order로 C에 도착하면 ZB까지 반납한다."""
    w, runner = stopped_on_the_way_to_b('fail')

    assert runner.receive(one_node_order('job-2', 'C')) and runner.run() == 'SUCCEEDED'

    assert w.client.held() == {}
    assert srv_steps(w) == ['ACQUIRE ZA', 'ACQUIRE ZB', 'RELEASE ZA', 'RELEASE ZB']


def test_cancel_while_waiting_for_the_lock_then_arrival_outside_releases_it():
    """잠금을 기다리는 중(QUEUED) 취소 → 받은 뒤 출발하지 않음 → 다른 곳 도착 때 그 잠금도 반납한다."""
    w = World(ZONES, script=['GRANT', 'QUEUED', 'GRANT'])
    runner = w.runner()
    original = w.service.__call__

    def cancel_on_queue(zone_id, action, lease_id, requester, serial):
        """ZB 첫 요청(QUEUED)에서 취소를 건다."""
        reply = original(zone_id, action, lease_id, requester, serial)
        if zone_id == 'ZB' and reply.reason == 'QUEUED':
            assert runner.cancel(None, lambda _cancelled_id: None) == ''
        return reply

    w.client._call = cancel_on_queue
    assert runner.receive(order()) and runner.run() == 'CANCELLED'
    assert ('nav', 'B') not in w.steps() and set(w.client.held()) == {'ZA', 'ZB'}

    assert runner.receive(one_node_order('job-2', 'C')) and runner.run() == 'SUCCEEDED'
    assert w.client.held() == {}


def test_before_drive_failure_takes_no_new_lock():
    """주행 전 준비(before_drive)가 실패하면 잠금을 얻기 전이라 새로 쥔 것이 없고, 다른 곳 도착 때 ZA를 반납한다."""
    w = World(ZONES)
    fail_at_b = lambda node_id: {'errorType': 'NODE_UNREACHABLE', 'errorLevel': 'CRITICAL'} if node_id == 'B' else None
    runner = OrderRunner(Ports(w.navigate, w.run_action, w.client, before_drive=fail_at_b), ACTION_MAP, {})
    assert runner.receive(order()) and runner.run() == 'FAILED'
    assert set(w.client.held()) == {'ZA'}

    runner._ports.before_drive = lambda _node_id: None
    assert runner.receive(one_node_order('job-2', 'C')) and runner.run() == 'SUCCEEDED'
    assert w.client.held() == {} and srv_steps(w) == ['ACQUIRE ZA', 'RELEASE ZA']


# ── ③ 같은 구역으로 다시 ────────────────────────────────────────────

def test_cancel_then_same_zone_again_keeps_lease_without_new_request():
    """③ 취소 뒤 같은 구역(B2)으로 가면 ZB를 다시 요청하지 않고 쥔 채, 도착 때 ZA만 반납, 밖 C 도착 때 ZB 반납."""
    w, runner = stopped_on_the_way_to_b('cancel')

    assert runner.receive(one_node_order('job-2', 'B2')) and runner.run() == 'SUCCEEDED'
    assert set(w.client.held()) == {'ZB'}
    assert srv_steps(w) == ['ACQUIRE ZA', 'ACQUIRE ZB', 'RELEASE ZA']

    assert runner.receive(one_node_order('job-3', 'C')) and runner.run() == 'SUCCEEDED'
    assert w.client.held() == {}
    assert srv_steps(w) == ['ACQUIRE ZA', 'ACQUIRE ZB', 'RELEASE ZA', 'RELEASE ZB']


def test_cancel_then_same_target_node_again_keeps_lease():
    """③ 취소 뒤 같은 목표 node B로 다시 가면 요청 없이 들어가고 도착 직후 ZB를 반납하지 않는다."""
    w, runner = stopped_on_the_way_to_b('cancel')

    assert runner.receive(one_node_order('job-2', 'B')) and runner.run() == 'SUCCEEDED'

    assert set(w.client.held()) == {'ZB'}
    assert srv_steps(w) == ['ACQUIRE ZA', 'ACQUIRE ZB', 'RELEASE ZA']


def test_cancel_then_back_to_start_node_releases_target_zone_only():
    """취소 뒤 출발했던 A로 돌아오면(마지막 도착 node와 같음) ZA는 쥔 채, 가려던 ZB만 반납한다."""
    w, runner = stopped_on_the_way_to_b('cancel')

    assert runner.receive(one_node_order('job-2', 'A')) and runner.run() == 'SUCCEEDED'

    assert set(w.client.held()) == {'ZA'}
    assert srv_steps(w) == ['ACQUIRE ZA', 'ACQUIRE ZB', 'RELEASE ZB']


# ── ④ 직후에는 쥔 채 ────────────────────────────────────────────────

def test_right_after_cancel_or_failure_locks_are_kept():
    """④ 취소·주행 실패 직후(다른 곳 도착 전)에는 ZA·ZB 모두 쥔 채 두고 갱신도 이어진다(#523)."""
    for stop in ('cancel', 'fail'):
        w, _ = stopped_on_the_way_to_b(stop)

        assert set(w.client.held()) == {'ZA', 'ZB'}
        assert [s for s in srv_steps(w) if s.startswith('RELEASE')] == []
        start = len(w.log)
        w.now_ns = 16 * SEC
        w.client.renew_due()
        assert sorted(renew_calls_after(w, start)) == ['ZA', 'ZB']


def test_first_node_not_driven_waits_for_the_next_driven_arrival():
    """첫 node를 주행하지 않는 설정이면 그 node 도착으로는 반납하지 않고, 다음에 주행해 도착한 node에서 반납한다."""
    w = StopWorld('cancel')
    runner = w.runner(drive_to_first_node=False)
    assert runner.receive(order()) and runner.run() == 'CANCELLED'
    assert set(w.client.held()) == {'ZB'}             # 첫 node A는 주행하지 않아 ZA를 얻지 않음

    assert runner.receive(one_node_order('job-2', 'C', 'D')) and runner.run() == 'SUCCEEDED'

    assert w.client.held() == {}
    assert srv_steps(w) == ['ACQUIRE ZB', 'RELEASE ZB']
    assert w.steps().index(('srv', 'RELEASE ZB')) > w.steps().index(('nav', 'D'))


# ── ⑤ 꺼짐 ──────────────────────────────────────────────────────────

def test_disabled_lock_same_steps_after_cancel():
    """⑤ 잠금 꺼짐(NoZoneLock)이면 취소 뒤 새 order도 잠금 호출 없이 예전과 같은 차례로 주행한다."""
    w = StopWorld('cancel')
    runner = w.runner(NoZoneLock())
    assert runner.receive(order()) and runner.run() == 'CANCELLED'
    assert runner.receive(one_node_order('job-2', 'C')) and runner.run() == 'SUCCEEDED'

    assert w.steps() == [('nav', 'A'), ('act', 'lift/pick'), ('nav', 'B'), ('nav', 'C')]
