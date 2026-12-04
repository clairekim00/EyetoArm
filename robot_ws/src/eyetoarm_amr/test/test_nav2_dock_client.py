"""Nav2 도킹 액션 클라이언트 시험: 가짜 dock_robot·undock_robot 서버(성공·실패·시간 초과·서버 없음). rclpy 필요."""
import itertools
import math
import threading
import time

import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('nav2_msgs.action')

from nav2_msgs.action import DockRobot, UndockRobot  # noqa: E402
from rclpy.action import ActionServer, CancelResponse  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402

from eyetoarm_amr.docking import PlacePose  # noqa: E402
from eyetoarm_amr.nav2_dock_client import Nav2DockClient, describe_result  # noqa: E402

_ns = itertools.count()


class FakeDockServer:
    """가짜 도킹 서버. mode: 'ok' | 'fail'(success false·error_code) | 'hang'(취소될 때까지 안 끝남)."""

    def __init__(self, node, mode='ok'):
        """두 액션 서버를 만든다."""
        self.mode = mode
        self.goals = []
        self.canceled = threading.Event()
        group = ReentrantCallbackGroup()
        self._dock = ActionServer(node, DockRobot, 'dock_robot', self._execute_dock, callback_group=group,
                                  cancel_callback=lambda _g: CancelResponse.ACCEPT)
        self._undock = ActionServer(node, UndockRobot, 'undock_robot', self._execute_undock, callback_group=group,
                                    cancel_callback=lambda _g: CancelResponse.ACCEPT)

    def _finish(self, handle, result, code):
        """mode에 따라 성공·실패·취소로 끝낸다."""
        if self.mode == 'hang':
            while not handle.is_cancel_requested:
                time.sleep(0.01)
            self.canceled.set()
            handle.canceled()
            return result
        if self.mode == 'fail':
            result.success, result.error_code, result.error_msg = False, code, '가짜 실패'
            handle.abort()
            return result
        handle.succeed()
        return result

    def _execute_dock(self, handle):
        """dock_robot: 받은 목표를 남기고 끝낸다."""
        self.goals.append(handle.request)
        return self._finish(handle, DockRobot.Result(), DockRobot.Result.FAILED_TO_DETECT_DOCK)

    def _execute_undock(self, handle):
        """undock_robot."""
        self.goals.append(handle.request)
        return self._finish(handle, UndockRobot.Result(), UndockRobot.Result.FAILED_TO_CONTROL)


@pytest.fixture
def ros():
    """rclpy와 실행기(다른 스레드)를 띄우고, 시험마다 새 이름공간을 준다."""
    rclpy.init()
    ex = MultiThreadedExecutor()
    thread = threading.Thread(target=ex.spin, daemon=True)
    thread.start()
    nodes = []
    namespace = f'/dock_test_{next(_ns)}_{time.monotonic_ns() % 100000}'

    def make(name):
        """그 시험 이름공간의 노드(실행기에 더함)."""
        node = rclpy.create_node(name, namespace=namespace)
        ex.add_node(node)
        nodes.append(node)
        return node

    yield make
    ex.shutdown()
    for n in nodes:
        n.destroy_node()
    rclpy.try_shutdown()


def make_client(make, mode, timeout=3.0, with_server=True):
    """같은 이름공간에 서버 노드와 클라이언트를 만든다."""
    client_node = make('connector')
    server = FakeDockServer(make('dock_server'), mode) if with_server else None
    client = Nav2DockClient(client_node, 'dock_robot', 'undock_robot', 2.0, timeout, timeout,
                            ReentrantCallbackGroup())
    return client, server


def test_dock_success_sends_dock_id_without_staging(ros):
    """성공: use_dock_id true, dock_id, navigate_to_staging_pose false로 보내고 성공을 돌려준다."""
    client, server = make_client(ros, 'ok')
    out = client.dock('pallet_bolt_a')

    assert out.ok, out.detail
    goal = server.goals[0]
    assert goal.use_dock_id and goal.dock_id == 'pallet_bolt_a' and not goal.navigate_to_staging_pose


def test_dock_failure_reports_error_code(ros):
    """실패: success false면 실패이고 설명에 error_code(904)와 서버 메시지."""
    client, _ = make_client(ros, 'fail')
    out = client.dock('pallet_bolt_a')
    assert not out.ok and 'error_code=904' in out.detail and '가짜 실패' in out.detail


def test_dock_timeout_cancels_goal(ros):
    """시간 초과: 실패로 돌려주고 서버에 취소를 요청한다."""
    client, server = make_client(ros, 'hang', timeout=0.5)
    out = client.dock('pallet_bolt_a')
    assert not out.ok and '시간 초과' in out.detail
    assert server.canceled.wait(3.0)


def test_undock_success_and_failure(ros):
    """undock_robot: 성공이면 성공, 실패면 error_code(905)."""
    client, server = make_client(ros, 'ok')
    assert client.undock().ok

    server.mode = 'fail'
    out = client.undock()
    assert not out.ok and 'error_code=905' in out.detail


def test_dock_at_sends_place_pose_without_dock_id(ros):
    """내려놓기 도킹(BA-08): use_dock_id false, dock_pose(frame map·자리 x·y·θ), dock_type place_dock, 준비 자세로 안 감."""
    client, server = make_client(ros, 'ok')
    out = client.dock_at(PlacePose(0.19, -0.50, 1.5708), 'place_dock')

    assert out.ok, out.detail
    goal = server.goals[0]
    assert not goal.use_dock_id and goal.dock_id == ''
    assert goal.dock_type == 'place_dock' and not goal.navigate_to_staging_pose
    pose = goal.dock_pose
    assert pose.header.frame_id == 'map'
    assert (pose.pose.position.x, pose.pose.position.y) == (0.19, -0.50)
    q = pose.pose.orientation
    assert math.isclose(2.0 * math.atan2(q.z, q.w), 1.5708, abs_tol=1e-9) and q.x == 0.0 and q.y == 0.0


def test_dock_at_failure_reports_error_code(ros):
    """내려놓기 도킹 실패: 설명에 error_code(904)와 도킹 종류."""
    client, _ = make_client(ros, 'fail')
    out = client.dock_at(PlacePose(0.19, 0.50, -1.5708), 'place_dock')
    assert not out.ok and 'error_code=904' in out.detail and 'place_dock' in out.detail


def test_undock_as_fills_dock_type_and_plain_undock_leaves_it_empty(ros):
    """undock_as는 dock_type을 채우고(BA-08), 기존 undock은 빈 값 그대로."""
    client, server = make_client(ros, 'ok')
    assert client.undock_as('place_dock').ok
    assert client.undock().ok

    assert [g.dock_type for g in server.goals] == ['place_dock', '']


def test_no_server_fails(ros):
    """서버가 없으면 기다린 뒤 실패(도킹했다고 보지 않음)."""
    client, _ = make_client(ros, 'ok', with_server=False)
    out = client.dock('pallet_bolt_a')
    assert not out.ok and '서버 없음' in out.detail


def test_describe_result_requires_succeeded_and_success():
    """상태 SUCCEEDED(4)여도 success false면 실패, 둘 다 맞아야 성공."""
    assert describe_result('dock_robot', 4, True, 0, '').ok
    assert not describe_result('dock_robot', 4, False, 905, '').ok
    assert not describe_result('dock_robot', 6, True, 0, '').ok
