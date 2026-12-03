"""도킹(#522)과 교대 구역 잠금(#523)을 함께 켠 순서 시험(#524). 가짜 ZoneLock 서비스·주행·도킹 액션·들기 서비스."""
from eyetoarm_amr.docking import DockConfig, with_docking
from eyetoarm_amr.order_runner import OrderRunner, Ports
from eyetoarm_amr.settings import DEFAULT_ACTION_MAP
from eyetoarm_amr.zone_lock_client import ZoneLockClient

from test_docking import P, Robot
from test_zone_lock_client import FAST, FakeService


def move_order(pick_node, drop_node, extra_nodes=()):
    """pick_node에서 pick, drop_node에서 drop, 그 뒤 extra_nodes(동작 없음)로 가는 order(x는 차례대로 1 m씩)."""
    names = [pick_node, drop_node, *extra_nodes]
    acts = {pick_node: ('pick', f'{pick_node}-pick'), drop_node: ('drop', f'{drop_node}-drop')}
    nodes, edges = [], []
    for i, name in enumerate(names):
        actions = []
        if name in acts:
            typ, aid = acts[name]
            actions = [{'actionId': aid, 'actionType': typ, 'blockingType': 'HARD',
                        'actionParameters': [{'key': 'loadId', 'value': P}]}]
        nodes.append({'nodeId': name, 'sequenceId': 2 * i, 'released': True,
                      'nodePosition': {'x': float(i + 1), 'y': 0.0, 'theta': 0.0, 'mapId': 'map'},
                      'actions': actions})
        if i:
            edges.append({'edgeId': f'e{i}', 'sequenceId': 2 * i - 1, 'released': True, 'actions': []})
    return {'headerId': 0, 'timestamp': '2026-12-01T00:00:00.000Z', 'version': '3.0.0',
            'manufacturer': 'EyetoArm', 'serialNumber': 'amr1', 'orderId': 'o-dz', 'orderUpdateId': 0,
            'nodes': nodes, 'edges': edges}


def run(zones, msg, robot=None):
    """도킹 nav2 + 잠금 켬으로 order 하나를 돌리고 (결과, 짧은 기록, 클라이언트)를 돌려준다."""
    robot = robot or Robot()
    service = FakeService(robot.log)
    client = ZoneLockClient(service, lambda: 0, zones, 'amr1', FAST)
    ports = Ports(navigate=robot.navigate, run_action=with_docking(robot.run_action, DockConfig('nav2'), robot.ports()),
                  zone_lock=client)
    runner = OrderRunner(ports, DEFAULT_ACTION_MAP, {})
    robot.runner = runner                                  # dock_id = 지금 action의 nodeId(BA-04)
    assert runner.receive(msg)
    result = runner.run()
    steps = [('srv', f'{e[1]} {e[2]}') if e[0] == 'srv' and len(e) > 2 else e for e in robot.log]   # 잠금 서비스 기록만 줄임
    return result, steps, client


def test_drop_in_zone_then_undock_then_release_outside():
    """구역 node B에 내려놓기: 잠금 얻음 → B 도착 → drop → 신호 풂 → undock → 구역 밖 C 도착 뒤 반납."""
    result, steps, client = run({'B': 'HANDOVER'}, move_order('A', 'B', ['C']))

    assert result == 'SUCCEEDED'
    assert steps == [('nav', 'A'), ('dock', 'A'), ('dock_state', P), ('srv', f'lift/{P}/pick'),
                     ('srv', 'ACQUIRE HANDOVER'), ('nav', 'B'), ('srv', f'lift/{P}/drop'), ('dock_state', ''),
                     ('undock',), ('nav', 'C'), ('srv', 'RELEASE HANDOVER')]
    assert client.held() == {}


def test_pick_in_zone_then_release_after_arriving_outside():
    """구역 node A에서 집기: 잠금 얻음 → A 도착 → dock → pick → 구역 밖 B 도착 뒤 반납 → drop → undock."""
    result, steps, client = run({'A': 'HANDOVER'}, move_order('A', 'B'))

    assert result == 'SUCCEEDED'
    assert steps == [('srv', 'ACQUIRE HANDOVER'), ('nav', 'A'), ('dock', 'A'), ('dock_state', P),
                     ('srv', f'lift/{P}/pick'), ('nav', 'B'), ('srv', 'RELEASE HANDOVER'),
                     ('srv', f'lift/{P}/drop'), ('dock_state', ''), ('undock',)]
    assert client.held() == {}


def test_dock_failure_in_zone_keeps_lease():
    """구역 안 dock_robot 실패: pick FAILED로 order가 끝나도 로봇이 구역 안이라 잠금은 쥔 채 둔다."""
    result, steps, client = run({'A': 'HANDOVER'}, move_order('A', 'B'), Robot(dock_ok=False))

    assert result == 'FAILED'
    assert steps == [('srv', 'ACQUIRE HANDOVER'), ('nav', 'A'), ('dock', 'A')]
    assert list(client.held()) == ['HANDOVER']
