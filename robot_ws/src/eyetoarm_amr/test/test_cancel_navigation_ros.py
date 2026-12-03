"""연결부 노드의 cancelOrder → Nav2 목표 취소 시험: 가짜 navigate_to_pose 서버(취소될 때까지 안 끝남). rclpy 필요."""
import json
import os
import threading
import time
import uuid

import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('nav2_msgs.action')

from nav2_msgs.action import NavigateToPose  # noqa: E402
from rclpy.action import ActionServer, CancelResponse  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402

from eyetoarm_amr.order_runner import NavTarget  # noqa: E402

from test_instant_actions import act, instant, order  # noqa: E402

WAIT_S = 10.0


class FakeNav2:
    """가짜 Nav2: 목표를 받으면 취소 요청이 올 때까지 붙잡고, 오면 canceled로 끝낸다."""

    def __init__(self, node, name):
        """액션 서버 하나."""
        self.goals = 0
        self.got_goal = threading.Event()
        self.canceled = threading.Event()
        self._server = ActionServer(node, NavigateToPose, name, self._execute, callback_group=ReentrantCallbackGroup(),
                                    cancel_callback=lambda _g: CancelResponse.ACCEPT)

    def _execute(self, handle):
        """취소될 때까지 기다린다(상한 WAIT_S, 넘으면 abort)."""
        self.goals += 1
        self.got_goal.set()
        deadline = time.monotonic() + WAIT_S
        while not handle.is_cancel_requested and time.monotonic() < deadline:
            time.sleep(0.01)
        if handle.is_cancel_requested:
            self.canceled.set()
            handle.canceled()
        else:
            handle.abort()
        return NavigateToPose.Result()


@pytest.fixture
def node_and_nav():
    """연결부 노드(MQTT는 닿지 않는 포트)와 가짜 Nav2 서버를 다른 스레드의 실행기에서 돌린다."""
    action = f'/nav_cancel_test_{os.getpid()}_{uuid.uuid4().hex[:8]}'
    rclpy.init(args=['--ros-args', '-p', f'nav_action:={action}', '-p', 'mqtt_port:=1',
                     '-p', 'nav_server_wait_s:=2.0'])
    from eyetoarm_amr.vda_connector_node import VdaConnectorNode
    node = VdaConnectorNode()
    server_node = rclpy.create_node(f'fake_nav2_{uuid.uuid4().hex[:8]}')
    nav = FakeNav2(server_node, action)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.add_node(server_node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    yield node, nav

    node.shutdown_connection()
    executor.shutdown()
    node.destroy_node()
    server_node.destroy_node()
    rclpy.try_shutdown()


def wait_until(pred, timeout=WAIT_S):
    """조건이 참이 될 때까지(상한 timeout)."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(0.02)
    return False


def instant_status(core, action_id):
    """지금 state에서 instant action 하나의 상태."""
    return next(s['actionStatus'] for s in core.build_state()['instantActionStates'] if s['actionId'] == action_id)


def test_cancel_order_cancels_the_running_nav2_goal(node_and_nav):
    """주행 중 cancelOrder → 노드가 달리는 Nav2 목표를 취소, order CANCELLED, cancelOrder FINISHED."""
    node, nav = node_and_nav
    core = node._core

    assert core.on_order_payload(json.dumps(order()))
    assert nav.got_goal.wait(WAIT_S)
    core.on_instant_actions_payload(json.dumps(instant(act('c1', 'cancelOrder'))))

    assert nav.canceled.wait(WAIT_S)
    assert wait_until(lambda: not core.runner.active)
    assert core.runner.result == 'CANCELLED'
    assert wait_until(lambda: instant_status(core, 'c1') == 'FINISHED')
    assert nav.goals == 1


def test_cancel_before_goal_is_sent_sends_nothing(node_and_nav):
    """취소가 주행 시작 전에 왔으면 Nav2에 목표를 보내지 않는다."""
    node, nav = node_and_nav
    core = node._core
    pending = []
    core._start = pending.append                     # order 실행을 붙잡아 둠

    assert core.on_order_payload(json.dumps(order()))
    assert core.runner.cancel(None, lambda _cancelled_id: None) == ''
    outcome = node._navigate('A', NavTarget(1.0, 2.0, 0.0, 'map'))

    assert not outcome.ok and 'cancelOrder' in outcome.detail
    assert nav.goals == 0
    pending[0]()
    assert core.runner.result == 'CANCELLED'


def test_cancel_between_goal_accept_and_handle_kept_is_not_lost(node_and_nav):
    """목표가 받아들여진 뒤 노드가 목표를 기억하기 전에 취소가 와도(그때는 취소할 목표가 없음) 결국 취소한다."""
    node, nav = node_and_nav
    core = node._core
    original = node._nav.send_goal_async

    def send_then_cancel(goal):
        """목표 전송 응답을 기다린 뒤, 노드가 목표를 기억하기 전에 cancelOrder를 넣는다."""
        future = original(goal)
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        assert done.wait(WAIT_S)
        core.on_instant_actions_payload(json.dumps(instant(act('c1', 'cancelOrder'))))
        return future

    node._nav.send_goal_async = send_then_cancel
    assert core.on_order_payload(json.dumps(order()))

    assert nav.canceled.wait(WAIT_S)
    assert wait_until(lambda: not core.runner.active)
    assert core.runner.result == 'CANCELLED'
    assert wait_until(lambda: instant_status(core, 'c1') == 'FINISHED')
