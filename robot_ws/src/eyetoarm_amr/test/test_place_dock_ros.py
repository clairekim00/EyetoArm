"""연결부 노드 BA-08 시험(#568): 셀 자리 drop 앞 내려놓기 도킹. 가짜 navigate_to_pose·dock_robot·undock_robot 액션 서버와
들기 서비스, 가짜 MQTT 발행으로 목표 필드와 실패 처리(A 결정 2026-12-03 「나」)를 본다. rclpy 필요.

- dock_robot 목표: use_dock_id false, dock_pose(frame map, 자리 x·y·θ), dock_type place_dock, navigate_to_staging_pose false.
- 그 뒤 undock_robot 목표의 dock_type = place_dock. 표에 없는 자리 drop 뒤 undock은 빈 값.
- 내려놓기 도킹 두 번 실패(사이에 물러남): 들기 drop 안 부름, state에 PLACE_DOCK_FAILED(FATAL), 새 order 거부,
  ~/clear_under_pallet 뒤 받음.
"""
import json
import math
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
from eyetoarm_amr.docking import PLACE_DOCK_FAILED  # noqa: E402

from test_docking import P, move_pallet_order  # noqa: E402
from test_instant_actions import Bus  # noqa: E402

WAIT_S = 10.0
CELL_2 = (0.16, 0.50, -1.5708)          # D layout.yaml v0 CELL_2 자리 자세(x 0.16, BD-05·#588)


class FakeServers:
    """가짜 Nav2(바로 도착)·도킹(목표 기록, 내려놓기 도킹은 place_ok 목록 차례로)·빠져나오기(늘 성공)·들기 서비스(늘 성공)."""

    def __init__(self, node, prefix, place_ok):
        """액션 이름은 prefix로 시험마다 다르게."""
        group = ReentrantCallbackGroup()
        self.dock_goals = []
        self.undock_goals = []
        self.lift_calls = []
        self.place_ok = list(place_ok)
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
        """도킹: 목표 기록. dock_id 방식(pick)은 늘 성공, 자세 방식(내려놓기)은 place_ok 차례로."""
        goal = handle.request
        self.dock_goals.append(goal)
        ok = True
        if not goal.use_dock_id:
            ok = self.place_ok.pop(0) if len(self.place_ok) > 1 else self.place_ok[0]
        res = DockRobot.Result()
        res.success = ok
        if ok:
            handle.succeed()
        else:
            res.error_code = DockRobot.Result.FAILED_TO_CONTROL
            res.error_msg = 'Timed out approaching dock'
            handle.abort()
        return res

    def _undock(self, handle):
        """빠져나오기: 목표 기록, 성공."""
        self.undock_goals.append(handle.request)
        handle.succeed()
        res = UndockRobot.Result()
        res.success = True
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
    """dock_mode nav2 연결부 노드(설정 파일에 CELL_2 내려놓기 자세)와 가짜 서버를 다른 스레드의 실행기에서."""
    made = {}

    def make(place_ok):
        """place_ok 목록으로 노드와 서버를 띄운다."""
        prefix = f'/pd_{uuid.uuid4().hex[:8]}'
        cfg = tmp_path / 'connector.yaml'
        x, y, theta = CELL_2
        cfg.write_text(json.dumps({
            'action_map': {'pick': f'{prefix}/lift/{{loadId}}/pick', 'drop': f'{prefix}/lift/{{loadId}}/drop'},
            'place_dock': {'dock_type': 'place_dock',
                           'poses': {'CELL_2': {'x': x, 'y': y, 'theta': theta, 'frame': 'map'}}},
        }))
        node_name = f'vda_pd_{uuid.uuid4().hex[:8]}'
        rclpy.init(args=['--ros-args', '-r', f'__node:={node_name}', '-p', f'config_file:={cfg}',
                         '-p', 'mqtt_port:=1', '-p', 'nav_server_wait_s:=3.0', '-p', 'dock_mode:=nav2',
                         '-p', f'nav_action:={prefix}/nav', '-p', f'dock_action:={prefix}/dock',
                         '-p', f'undock_action:={prefix}/undock', '-p', f'dock_topic:={prefix}/dock_state'])
        from eyetoarm_amr.vda_connector_node import VdaConnectorNode
        node = VdaConnectorNode()
        bus = Bus()
        node._core._publish = bus.publish                # 가짜 MQTT 발행
        server_node = rclpy.create_node(f'fake_pd_{uuid.uuid4().hex[:8]}')
        servers = FakeServers(server_node, prefix, place_ok)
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


def order(order_id, drop_node='CELL_2'):
    """SHIP_1에서 pick, drop_node에서 drop."""
    msg = move_pallet_order(order_id)
    msg['nodes'][0]['nodeId'] = 'SHIP_1'
    msg['nodes'][1]['nodeId'] = drop_node
    return msg


def run(core, msg):
    """order를 MQTT로 받은 것처럼 넣고 끝날 때까지 기다린다. 받았는지를 돌려준다."""
    assert core.on_mqtt_message(core.topics.topic('order'), json.dumps(msg))
    assert wait_until(lambda: not core.runner.active)
    return core.runner.snapshot()['orderId'] == msg['orderId']


def call_clear(node, service):
    """풀기 서비스를 부른다."""
    client = node.create_client(Trigger, service)
    assert client.wait_for_service(timeout_sec=WAIT_S)
    future = client.call_async(Trigger.Request())
    assert wait_until(future.done)
    return future.result()


def assert_place_goal(goal):
    """내려놓기 dock_robot 목표 필드가 BA-08대로인지."""
    assert not goal.use_dock_id and goal.dock_id == ''
    assert goal.dock_type == 'place_dock' and not goal.navigate_to_staging_pose
    assert goal.dock_pose.header.frame_id == 'map'
    p, q = goal.dock_pose.pose.position, goal.dock_pose.pose.orientation
    assert (p.x, p.y) == CELL_2[:2]
    assert math.isclose(2.0 * math.atan2(q.z, q.w), CELL_2[2], abs_tol=1e-9)


def test_cell_drop_sends_place_dock_goal_and_typed_undock(stack):
    """셀 drop: pick 도킹(dock_id) → 내려놓기 도킹(자세·place_dock) → 들기 drop → undock(dock_type place_dock)."""
    node, servers, _, _ = stack([True])
    core = node._core

    assert run(core, order('o1'))
    assert core.runner.result == 'SUCCEEDED'
    pick_goal, place_goal = servers.dock_goals
    assert pick_goal.use_dock_id and pick_goal.dock_id == 'SHIP_1'
    assert_place_goal(place_goal)
    assert [g.dock_type for g in servers.undock_goals] == ['place_dock']
    assert [c.rsplit('/', 1)[1] for c in servers.lift_calls] == ['pick', 'drop']


def test_drop_outside_table_sends_plain_undock(stack):
    """표에 없는 자리(SHIP_2) drop: 내려놓기 도킹 없음, undock 목표 dock_type은 빈 값(지금 그대로)."""
    node, servers, _, _ = stack([True])
    core = node._core

    assert run(core, order('o1', drop_node='SHIP_2'))
    assert core.runner.result == 'SUCCEEDED'
    assert all(g.use_dock_id for g in servers.dock_goals)
    assert [g.dock_type for g in servers.undock_goals] == ['']


def test_first_place_dock_failure_backs_off_and_retries(stack):
    """첫 내려놓기 도킹 실패 → undock(place_dock)로 물러남 → 다시 도킹 성공 → drop → undock(place_dock)."""
    node, servers, _, _ = stack([False, True])
    core = node._core

    assert run(core, order('o1'))
    assert core.runner.result == 'SUCCEEDED'
    assert len(servers.dock_goals) == 3
    for goal in servers.dock_goals[1:]:
        assert_place_goal(goal)
    assert [g.dock_type for g in servers.undock_goals] == ['place_dock', 'place_dock']
    assert not core.under_pallet.active


def test_place_dock_fails_twice_stops_holding_until_clear(stack):
    """두 번 실패: 들기 drop 안 부름·drop FAILED·state에 PLACE_DOCK_FAILED(FATAL) → 새 order 거부 → 풀기 서비스 → 받음."""
    node, servers, bus, clear = stack([False, False, True])
    core = node._core

    # 1) 멈춤: 물러나기 한 번, 들기 drop 없음
    assert run(core, order('o1'))
    assert core.runner.result == 'FAILED'
    assert len(servers.dock_goals) == 3
    assert [g.dock_type for g in servers.undock_goals] == ['place_dock']
    assert [c.rsplit('/', 1)[1] for c in servers.lift_calls] == ['pick']
    drop = core.runner.snapshot()['actionStates'][1]
    assert drop['actionStatus'] == 'FAILED' and '파레트 든 채' in drop['actionResult']
    errors = bus.states()[-1]['errors']
    assert (PLACE_DOCK_FAILED, 'FATAL') in [(e['errorType'], e['errorLevel']) for e in errors]

    # 2) 새 order 거부(움직임 없음)
    goals = len(servers.dock_goals)
    assert not core.on_order_payload(json.dumps(order('o2')))
    assert core.runner.snapshot()['errors'][-1]['errorType'] == vm.MOBILE_ROBOT_NOT_AVAILABLE
    assert len(servers.dock_goals) == goals

    # 3) 사람이 확인하고 풀기 → FATAL 빠짐, 다음 order는 끝까지(세 번째 내려놓기 도킹은 성공)
    assert call_clear(node, clear).success
    assert PLACE_DOCK_FAILED not in [e['errorType'] for e in bus.states()[-1]['errors']]
    assert run(core, order('o2'))
    assert core.runner.result == 'SUCCEEDED'
