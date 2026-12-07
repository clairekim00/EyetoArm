"""교대 구역 잠금 호출이 예상 밖 예외를 낼 때 시험(#595, A 로봇 실행 상세설계 §6.3).

`ZoneLockCallError`(서비스 없음·시간 초과)가 아닌 예외(예: rclpy 내부 오류)도 실행 스레드를 끊지 않고:
- 얻기 예외 → 그 구역에 들어가지 않고 order 실패(`NODE_UNREACHABLE`), 다음 order를 받음.
- 반납 예외 → 잠금은 쥔 것으로 남기고(갱신 계속) 다음 주행 도착 때 다시 반납, `state` errors에 경고.
- 갱신 예외 → 그 구역 임대는 쥔 채 다음 주기에 다시, 다른 구역 갱신은 계속.
모두 기록(log)·`last_failure`에 예외 종류와 구역이 남는다.
"""
import pytest

from eyetoarm_amr import vda_messages as vm
from eyetoarm_amr.order_runner import OrderRunner, Ports
from eyetoarm_amr.zone_lock_client import ZoneLockCallError, ZoneLockClient

from test_vda_messages import order
from test_zone_lock_after_stop import one_node_order, srv_steps
from test_zone_lock_client import ACTION_MAP, FAST, SEC, World

ZONES = {'A': 'ZA', 'B': 'ZB'}


class BoomWorld(World):
    """정해 둔 (action, zone) 호출에서 예외를 내는 가짜 서비스, 기록을 남기는 잠금 클라이언트."""

    def __init__(self, zones=None):
        """boom: {(action, zone): 낼 예외} — 한 번 내고 지움(다음 호출은 정상)."""
        zones = zones or ZONES
        super().__init__(zones)
        self.boom = {}
        self.records = []
        real = self.service

        def call(zone_id, action, lease_id, requester, serial):
            """갱신은 action 'RENEW'로 구분해 예외를 고른다."""
            key = ('RENEW' if action == 'ACQUIRE' and lease_id else action, zone_id)
            if key in self.boom:
                self.log.append(('srv', action, zone_id, lease_id, 'boom'))
                raise self.boom.pop(key)
            return real(zone_id, action, lease_id, requester, serial)

        self.client = ZoneLockClient(call, lambda: self.now_ns, zones, 'amr1', FAST,
                                     log=lambda level, text: self.records.append((level, text)))


def errors(runner):
    """지금 errors의 (errorType, errorLevel, 설명)."""
    return [(e['errorType'], e['errorLevel'], e['errorDescription']) for e in runner.snapshot()['errors']]


# ── 반납 예외 ───────────────────────────────────────────────────────

def test_release_exception_does_not_stop_the_order_and_keeps_the_lease():
    """A(ZA)→B(밖) 도착 뒤 ZA 반납이 RuntimeError: order는 끝나고(실행 중 아님) ZA는 쥔 채, 경고 오류·기록이 남는다."""
    w = BoomWorld({'A': 'ZA'})
    w.boom[('RELEASE', 'ZA')] = RuntimeError('rclpy 내부 오류')
    runner = w.runner()

    assert runner.receive(order())
    assert runner.run() == 'SUCCEEDED'

    assert not runner.active
    assert set(w.client.held()) == {'ZA'}
    err = errors(runner)[-1]
    assert err[:2] == (vm.ZONE_LOCK_RELEASE_FAILED, 'WARNING') and 'RuntimeError' in err[2] and 'A' in err[2]
    assert any(level == 'error' and 'RuntimeError' in text and 'ZA' in text for level, text in w.records)
    assert 'RuntimeError' in w.client.last_failure


def test_release_failed_by_exception_is_retried_on_the_next_driven_arrival():
    """반납이 예외로 실패한 ZA는 다음 order를 받아 밖 C에 주행해 도착하면 다시 반납된다(갱신도 그동안 이어짐)."""
    w = BoomWorld({'A': 'ZA'})
    w.boom[('RELEASE', 'ZA')] = RuntimeError('한 번만')
    runner = w.runner()
    assert runner.receive(order()) and runner.run() == 'SUCCEEDED'

    start = len(w.log)
    w.now_ns = 16 * SEC
    w.client.renew_due()
    assert [e[2] for e in w.log[start:] if e[1] == 'ACQUIRE' and e[3]] == ['ZA']   # 쥔 것으로 남아 갱신

    assert runner.receive(one_node_order('job-2', 'C')) and runner.run() == 'SUCCEEDED'
    assert w.client.held() == {}
    assert srv_steps(w)[-1] == 'RELEASE ZA'
    assert vm.ZONE_LOCK_RELEASE_FAILED not in [e[0] for e in errors(runner)]      # 새 order를 받으면 경고 끝


def test_release_call_error_path_is_unchanged():
    """기존 ZoneLockCallError(TIMEOUT) 반납 실패는 예전처럼 표에서 빼고(다시 반납 안 함) 사유만 남긴다."""
    w = BoomWorld({'A': 'ZA'})
    w.boom[('RELEASE', 'ZA')] = ZoneLockCallError('TIMEOUT', '응답 없음')
    runner = w.runner()

    assert runner.receive(order()) and runner.run() == 'SUCCEEDED'

    assert w.client.held() == {}
    assert 'RELEASE TIMEOUT' in w.client.last_failure
    assert vm.ZONE_LOCK_RELEASE_FAILED not in [e[0] for e in errors(runner)]


def test_keyboard_interrupt_from_release_is_not_caught():
    """잠금 호출에서 KeyboardInterrupt는 잡지 않고 그대로 올라간다(except Exception 범위)."""
    w = BoomWorld({'A': 'ZA'})
    w.boom[('RELEASE', 'ZA')] = KeyboardInterrupt()
    runner = w.runner()
    assert runner.receive(order())

    with pytest.raises(KeyboardInterrupt):
        runner.run()


# ── 얻기 예외 ───────────────────────────────────────────────────────

def test_acquire_exception_fails_the_node_without_entering_and_next_order_is_accepted():
    """B(ZB) 얻기가 RuntimeError: B로 가지 않고 order 실패(NODE_UNREACHABLE, 예외 종류 포함), 다음 order는 받아 실행한다."""
    w = BoomWorld({'B': 'ZB'})
    w.boom[('ACQUIRE', 'ZB')] = RuntimeError('rclpy 내부 오류')
    runner = w.runner()

    assert runner.receive(order())
    assert runner.run() == 'FAILED'

    assert ('nav', 'B') not in w.steps()
    assert 'ZB' not in w.client.held()
    err = errors(runner)[-1]
    assert err[:2] == (vm.NODE_UNREACHABLE, 'CRITICAL') and 'RuntimeError' in err[2]
    assert any(level == 'error' and 'RuntimeError' in text and 'ZB' in text for level, text in w.records)

    assert runner.receive(order(orderId='job-2')) and runner.run() == 'SUCCEEDED'
    assert set(w.client.held()) == {'ZB'}


# ── 갱신 예외 ───────────────────────────────────────────────────────

def test_renew_exception_keeps_that_lease_and_still_renews_other_zones():
    """ZA 갱신이 RuntimeError여도 같은 주기에 ZB 갱신은 나가고, ZA는 쥔 채 다음 주기에 갱신된다."""
    w = BoomWorld()
    assert w.client.acquire('A') and w.client.acquire('B')
    w.boom[('RENEW', 'ZA')] = RuntimeError('rclpy 내부 오류')
    w.now_ns = 16 * SEC

    w.client.renew_due()

    held = w.client.held()
    assert set(held) == {'ZA', 'ZB'}
    assert held['ZB'][1] == 36 * SEC and held['ZA'][1] == 20 * SEC
    assert 'RENEW RuntimeError' in w.client.last_failure and 'ZA' in w.client.last_failure
    assert any(level == 'error' and 'RuntimeError' in text and 'ZA' in text for level, text in w.records)

    w.client.renew_due()
    assert w.client.held()['ZA'][1] == 36 * SEC


# ── 꺼짐 ────────────────────────────────────────────────────────────

def test_disabled_lock_runs_without_lock_calls():
    """잠금 꺼짐(기본 NoZoneLock)이면 잠금 호출 없이 예전과 같이 끝난다."""
    w = World({'A': 'ZA'})
    runner = OrderRunner(Ports(w.navigate, w.run_action), ACTION_MAP, {})

    assert runner.receive(order()) and runner.run() == 'SUCCEEDED'
    assert [s for s in w.steps() if s[0] == 'srv'] == []
