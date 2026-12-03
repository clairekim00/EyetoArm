"""연결부 노드 BA-04·BA-05 시험: 가짜 navigate_to_pose·dock_robot·undock_robot 액션 서버와 들기 서비스, 가짜 MQTT 발행.

dock_id = pick이 붙은 nodeId, undock 재시도 1회, 두 번 실패면 파레트 밑 → 새 order 거부·instantActions는 받음 →
~/clear_under_pallet(std_srvs/Trigger) 뒤 order 받음. rclpy 필요.
"""
import json
import threading
import time
import uuid

import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('nav2_msgs.action')

from nav2_msgs.action import DockRobot, NavigateToPose, UndockRobot  # noqa: E402
from rclpy.action import ActionServer  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

from eyetoarm_amr import vda_messages as vm  # noqa: E402
from eyetoarm_amr.docking import UNDER_PALLET  # noqa: E402

from test_docking import P, move_pallet_order  # noqa: E402
from test_instant_actions import Bus, act, instant  # noqa: E402

WAIT_S = 10.0


class FakeRobotServers:
    """가짜 Nav2(바로 도착)·도킹(늘 성공, dock_id 기록)·빠져나오기(undock_ok 목록 차례로)·들기 서비스(늘 성공)."""

    def __init__(self, node, prefix, undock_ok):
        """액션 이름은 prefix로 시험마다 다르게."""
        group = ReentrantCallbackGroup()
        self.dock_ids = []
        self.undocks = 0
        self.undock_ok = list(undock_ok)
        self.lift_calls = []
        self._servers = [
            ActionServer(node, NavigateToPose, f'{prefix}/nav', self._nav, callback_group=group),
            ActionServer(node, DockRobot, f'{prefix}/dock', self._dock, callback_group=group),
            ActionServer(node, UndockRobot, f'{prefix}/undock', self._undock, callback_group=group),
        ]
        for kind in ('pick', 'drop'):
            name = f'{prefix}/lift/{P}/{kind}'
            self._servers.append(node.create_service(Trigger, name, self._lift(name), callback_group=group))

    def _nav(self, handle):
        """주행: 바로 도착."""
        handle.succeed()
        return NavigateToPose.Result()

    def _dock(self, handle):
        """도킹: dock_id 기록, 성공."""
        self.dock_ids.append(handle.request.dock_id)
        handle.succeed()
        res = DockRobot.Result()
        res.success = True
        return res

    def _undock(self, handle):
        """빠져나오기: 목록 차례대로 성공·실패(다 쓰면 마지막 값)."""
        ok = self.undock_ok.pop(0) if len(self.undock_ok) > 1 else self.undock_ok[0]
        self.undocks += 1
        res = UndockRobot.Result()
        res.success = ok
        if ok:
            handle.succeed()
        else:
            res.error_code = UndockRobot.Result.FAILED_TO_CONTROL
            res.error_msg = 'TF extrapolation into the future'
            handle.abort()
        return res

    def _lift(self, name):
        """들기 서비스(성공) 콜백."""
        def call(_req, res):
            """부른 것 기록."""
            self.lift_calls.append(name)
            res.success, res.message = True, 'ok'
            return res
        return call


@pytest.fixture
def stack(tmp_path):
    """dock_mode nav2 연결부 노드(MQTT는 닿지 않는 포트, 발행은 가짜로 바꿈)와 가짜 서버를 다른 스레드의 실행기에서."""
    made = {}

    def make(undock_ok):
        """undock_ok 목록으로 노드와 서버를 띄운다."""
        prefix = f'/up_{uuid.uuid4().hex[:8]}'
        cfg = tmp_path / 'connector.yaml'
        cfg.write_text(json.dumps({'action_map': {'pick': f'{prefix}/lift/{{loadId}}/pick',
                                                  'drop': f'{prefix}/lift/{{loadId}}/drop'}}))
        node_name = f'vda_up_{uuid.uuid4().hex[:8]}'
        rclpy.init(args=['--ros-args', '-r', f'__node:={node_name}', '-p', f'config_file:={cfg}',
                         '-p', 'mqtt_port:=1', '-p', 'nav_server_wait_s:=3.0', '-p', 'dock_mode:=nav2',
                         '-p', f'nav_action:={prefix}/nav', '-p', f'dock_action:={prefix}/dock',
                         '-p', f'undock_action:={prefix}/undock', '-p', f'dock_topic:={prefix}/dock_state'])
        from eyetoarm_amr.vda_connector_node import VdaConnectorNode
        node = VdaConnectorNode()
        bus = Bus()
        node._core._publish = bus.publish                # 가짜 MQTT 발행
        server_node = rclpy.create_node(f'fake_robot_{uuid.uuid4().hex[:8]}')
        servers = FakeRobotServers(server_node, prefix, undock_ok)
        executor = MultiThreadedExecutor()
        executor.add_node(node)
        executor.add_node(server_node)
        threading.Thread(target=executor.spin, daemon=True).start()
        made.update(node=node, server_node=server_node, executor=executor)
        return node, servers, bus, f'/{node_name}/clear_under_pallet'

    yield make

    if made:
        made['node'].shutdown_connection()
        made['executor'].shutdown()
        made['node'].destroy_node()
        made['server_node'].destroy_node()
    rclpy.try_shutdown()


def wait_until(pred, timeout=WAIT_S):
    """조건이 참이 될 때까지(상한 timeout)."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(0.02)
    return False


def pallet_order(order_id):
    """CELL_1에서 pick, B에서 drop."""
    msg = move_pallet_order(order_id)
    msg['nodes'][0]['nodeId'] = 'CELL_1'
    return msg


def run_order(core, order_id):
    """order를 MQTT로 받은 것처럼 넣고 끝날 때까지 기다린다. 받았는지를 돌려준다."""
    accepted = core.on_mqtt_message(core.topics.topic('order'), json.dumps(pallet_order(order_id)))
    assert accepted                                      # order 토픽으로 나뉨
    assert wait_until(lambda: not core.runner.active)
    return core.runner.snapshot()['orderId'] == order_id


def call_clear(node, service):
    """풀기 서비스를 부른다(노드가 띄운 실행기 위에서)."""
    client = node.create_client(Trigger, service)
    assert client.wait_for_service(timeout_sec=WAIT_S)
    future = client.call_async(Trigger.Request())
    assert wait_until(future.done)
    return future.result()


def test_dock_id_is_node_id_and_undock_retry_succeeds(stack):
    """dock_robot에 dock_id = nodeId(CELL_1), undock 한 번 실패 → 재시도 성공 → order SUCCEEDED, 파레트 밑 아님."""
    node, servers, _, _ = stack([False, True])
    core = node._core

    assert run_order(core, 'o1')
    assert core.runner.result == 'SUCCEEDED'
    assert servers.dock_ids == ['CELL_1']
    assert servers.undocks == 2
    assert not core.under_pallet.active


def test_undock_fails_twice_blocks_orders_until_clear_service(stack):
    """undock 두 번 실패 → drop FAILED·FATAL → 새 order 거부·cancelOrder는 받음 → 풀기 서비스 → order 받음."""
    node, servers, bus, clear = stack([False, False, True])
    core = node._core

    # 1) 두 번 실패: drop FAILED, 세 번째는 부르지 않음, 보낸 state에 FATAL
    assert run_order(core, 'o1')
    assert core.runner.result == 'FAILED'
    assert servers.undocks == 2
    drop = core.runner.snapshot()['actionStates'][1]
    assert drop['actionStatus'] == 'FAILED' and 'error_code=905' in drop['actionResult']
    assert (UNDER_PALLET, 'FATAL') in [(e['errorType'], e['errorLevel']) for e in bus.states()[-1]['errors']]

    # 2) 새 order 거부(움직임 없음), instant action은 받음
    lifts = len(servers.lift_calls)
    assert not core.on_order_payload(json.dumps(pallet_order('o2')))
    assert core.runner.snapshot()['errors'][-1]['errorType'] == vm.MOBILE_ROBOT_NOT_AVAILABLE
    core.on_mqtt_message(core.topics.topic('instantActions'), json.dumps(instant(act('c1', 'cancelOrder'))))
    (c1,) = [s for s in bus.states()[-1]['instantActionStates'] if s['actionId'] == 'c1']
    assert c1['actionStatus'] == 'FAILED'                 # 실행 중 order 없음(NO_ORDER_TO_CANCEL)로 처리됨
    assert len(servers.lift_calls) == lifts and servers.dock_ids == ['CELL_1']

    # 3) 사람이 확인하고 풀기 → FATAL 빠진 state, 같은 order를 받아 끝까지
    res = call_clear(node, clear)
    assert res.success
    assert UNDER_PALLET not in [e['errorType'] for e in bus.states()[-1]['errors']]
    assert run_order(core, 'o2')
    assert core.runner.result == 'SUCCEEDED'
    assert servers.dock_ids == ['CELL_1', 'CELL_1']

    # 4) 다시 부르면 바꾼 것 없음
    assert not call_clear(node, clear).success


def test_connector_reads_lift_attached_state_including_unknown(stack):
    """연결부가 들기 노드 lift/load_state를 DockPorts.attached 값으로 읽는다: 붙음 True·붙지 않음 False,
    떼기 확인 못 한 「모름」(attached null)·해석 실패는 None(#551 r2)."""
    from std_msgs.msg import String

    from test_lift_sequence import FakeGazebo

    node, _, _, _ = stack([True])
    assert node._get_attached() is None                  # 아직 못 받음

    # 1) 들기 순서가 실제로 내는 JSON 세 가지(붙음·붙지 않음·모름)
    attached = FakeGazebo()
    attached.seq.pick(P)
    detached = FakeGazebo()
    unknown = FakeGazebo(attach_ok=False, detach_ok=False)
    unknown.seq.pick(P)
    cases = [(attached, True), (detached, False), (unknown, None)]

    for gazebo, want in cases:
        node._on_load(String(data=gazebo.seq.load_state_json()))
        assert node._get_attached() is want

    # 2) 해석 실패는 모름
    node._on_load(String(data=attached.seq.load_state_json()))
    node._on_load(String(data='[1, 2]'))
    assert node._get_attached() is None
