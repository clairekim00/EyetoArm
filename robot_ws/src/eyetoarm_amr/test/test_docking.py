"""pick 앞 dock_robot·drop 뒤 undock_robot 끼우기(docking.py) 시험: 순서, 실패 처리, none 방식 무변경, 잘못된 설정 거부."""
import pytest

from eyetoarm_amr import vda_messages as vm
from eyetoarm_amr.docking import DockConfig, DockPorts, check_lift_dock_mode, with_docking
from eyetoarm_amr.order_runner import NavTarget, OrderRunner, Outcome, Ports
from eyetoarm_amr.settings import DEFAULT_ACTION_MAP, parse_settings

P = 'pallet_bolt_a'


class Robot:
    """주행·동작·도킹을 한 줄 기록으로 남기는 가짜(각 결과는 설정)."""

    def __init__(self, dock_ok=True, undock_ok=True, pick_ok=True, drop_ok=True):
        """결과를 정한다."""
        self.log = []
        self.dock_ok, self.undock_ok, self.pick_ok, self.drop_ok = dock_ok, undock_ok, pick_ok, drop_ok

    def navigate(self, node_id, target):
        """주행 기록."""
        self.log.append(('nav', node_id))
        return Outcome(True, f'{node_id} 도착')

    def run_action(self, service, action_type, params):
        """들기·충전 서비스 기록."""
        self.log.append(('srv', service))
        ok = {'pick': self.pick_ok, 'drop': self.drop_ok}.get(action_type, True)
        return Outcome(ok, '서비스 성공' if ok else '서비스 실패')

    def dock(self, dock_id):
        """dock_robot 기록."""
        self.log.append(('dock', dock_id))
        return Outcome(True, 'dock 성공') if self.dock_ok else Outcome(False, 'dock_robot 실패: error_code=904')

    def undock(self):
        """undock_robot 기록."""
        self.log.append(('undock',))
        return Outcome(True, 'undock 성공') if self.undock_ok else Outcome(False, 'undock_robot 실패: error_code=905')

    def announce(self, pallet):
        """도킹 신호 기록."""
        self.log.append(('dock_state', pallet))

    def ports(self):
        """DockPorts."""
        return DockPorts(dock=self.dock, undock=self.undock, announce=self.announce)


def move_pallet_order(order_id='o1'):
    """A에서 pick, B에서 drop(loadId = 파레트)인 order."""
    def node(nid, seq, x, act, typ):
        """action 하나 있는 node."""
        return {'nodeId': nid, 'sequenceId': seq, 'released': True,
                'nodePosition': {'x': x, 'y': 0.0, 'theta': 0.0, 'mapId': 'map'},
                'actions': [{'actionId': act, 'actionType': typ, 'blockingType': 'HARD',
                             'actionParameters': [{'key': 'loadId', 'value': P}]}]}
    return {'headerId': 0, 'timestamp': '2026-12-01T00:00:00.000Z', 'version': '3.0.0',
            'manufacturer': 'EyetoArm', 'serialNumber': 'amr1', 'orderId': order_id, 'orderUpdateId': 0,
            'nodes': [node('A', 0, 1.0, 'a-pick', 'pick'), node('B', 2, 2.0, 'b-drop', 'drop')],
            'edges': [{'edgeId': 'e', 'sequenceId': 1, 'released': True, 'actions': []}]}


def run_order(robot, cfg):
    """OrderRunner에 도킹을 끼워 order 하나를 끝까지 돌린다."""
    ports = Ports(navigate=robot.navigate, run_action=with_docking(robot.run_action, cfg, robot.ports()))
    runner = OrderRunner(ports, DEFAULT_ACTION_MAP, {})
    assert runner.receive(move_pallet_order())
    return runner.run(), runner.snapshot()


NAV2 = DockConfig('nav2')


def test_nav2_order_sequence():
    """nav2: 주행 → dock → 도킹 신호 → pick → 주행 → drop → 신호 풂 → undock 순서."""
    robot = Robot()
    result, snap = run_order(robot, NAV2)

    assert result == 'SUCCEEDED'
    assert robot.log == [('nav', 'A'), ('dock', P), ('dock_state', P), ('srv', f'lift/{P}/pick'),
                         ('nav', 'B'), ('srv', f'lift/{P}/drop'), ('dock_state', ''), ('undock',)]
    assert [a['actionStatus'] for a in snap['actionStates']] == ['FINISHED', 'FINISHED']


def test_none_mode_is_unchanged():
    """none(기본): run_action을 그대로 돌려주고 도킹 호출이 없다."""
    robot = Robot()
    assert with_docking(robot.run_action, DockConfig(), None) == robot.run_action

    result, _ = run_order(robot, DockConfig())
    assert result == 'SUCCEEDED'
    assert robot.log == [('nav', 'A'), ('srv', f'lift/{P}/pick'), ('nav', 'B'), ('srv', f'lift/{P}/drop')]


def test_dock_failure_fails_pick_before_attach():
    """dock_robot 실패: 붙이기(pick 서비스) 없이 pick 동작 FAILED, 오류 ACTION_FAILED에 error_code."""
    robot = Robot(dock_ok=False)
    result, snap = run_order(robot, NAV2)

    assert result == 'FAILED'
    assert robot.log == [('nav', 'A'), ('dock', P)]
    pick, drop = snap['actionStates']
    assert pick['actionStatus'] == 'FAILED' and 'error_code=904' in pick['actionResult']
    assert drop['actionStatus'] == 'FAILED'
    err = snap['errors'][-1]
    assert err['errorType'] == vm.ACTION_FAILED and 'error_code=904' in err['errorDescription']
    assert '붙이기 전' in err['errorDescription']


def test_undock_failure_fails_drop_with_reason():
    """undock_robot 실패: 내림·뗌은 끝났지만 drop 동작 FAILED, 이유에 사용자 확인과 error_code."""
    robot = Robot(undock_ok=False)
    result, snap = run_order(robot, NAV2)

    assert result == 'FAILED'
    assert robot.log[-3:] == [('srv', f'lift/{P}/drop'), ('dock_state', ''), ('undock',)]
    drop = snap['actionStates'][1]
    assert drop['actionStatus'] == 'FAILED'
    assert '사용자 확인' in drop['actionResult'] and 'error_code=905' in drop['actionResult']


def test_drop_failure_does_not_undock():
    """들기 drop이 실패하면 도킹을 풀지 않고(파레트가 붙어 있을 수 있음) 그 실패를 그대로 보고."""
    robot = Robot(drop_ok=False)
    result, snap = run_order(robot, NAV2)

    assert result == 'FAILED'
    assert robot.log[-1] == ('srv', f'lift/{P}/drop')
    assert snap['actionStates'][1]['actionResult'] == '서비스 실패'


def test_dock_ids_table_maps_load_id():
    """dock_ids 표가 있으면 그 dock_id로 도킹하고, 도킹 신호는 파레트 이름."""
    robot = Robot()
    run_order(robot, DockConfig('nav2', {P: 'bay_bolt_a'}))
    assert robot.log[1:3] == [('dock', 'bay_bolt_a'), ('dock_state', P)]


def test_other_actions_pass_through():
    """pick·drop 밖 동작(충전)은 도킹 없이 그대로."""
    robot = Robot()
    run = with_docking(robot.run_action, NAV2, robot.ports())
    assert run('battery/start_charging', 'startCharging', {}).ok
    assert robot.log == [('srv', 'battery/start_charging')]


def test_pick_without_load_id_does_not_dock():
    """loadId가 없으면 도킹도 붙이기도 하지 않고 실패."""
    robot = Robot()
    run = with_docking(robot.run_action, NAV2, robot.ports())
    out = run('lift/x/pick', 'pick', {})
    assert not out.ok and robot.log == []


@pytest.mark.parametrize('kwargs', [{'mode': 'auto'}, {'mode': 'nav2', 'dock_ids': {'bad/name': 'd'}},
                                    {'mode': 'nav2', 'dock_ids': {P: ' '}}])
def test_bad_dock_config_rejected(kwargs):
    """모르는 방식, 잘못된 loadId, 빈 dock_id는 설정 오류."""
    with pytest.raises(ValueError):
        DockConfig(**kwargs)


def test_nav2_without_ports_rejected():
    """nav2인데 도킹 함수가 없으면 설정 오류(조용히 도킹 없이 돌지 않음)."""
    with pytest.raises(ValueError):
        with_docking(Robot().run_action, NAV2, None)


@pytest.mark.parametrize('mode,check,ok', [('none', 'distance', True), ('none', 'topic', True),
                                           ('nav2', 'topic', True), ('nav2', 'distance', False),
                                           ('bogus', 'topic', False)])
def test_lift_dock_mode_check(mode, check, ok):
    """들기 노드: nav2면 dock_check topic만 허용, 모르는 방식은 거부."""
    if ok:
        check_lift_dock_mode(mode, check)
    else:
        with pytest.raises(ValueError):
            check_lift_dock_mode(mode, check)


def test_settings_dock_ids():
    """설정 파일 dock_ids를 읽고, 형이 틀리면 거부."""
    assert parse_settings({'dock_ids': {P: 'bay_a'}}, 'map').dock_ids == {P: 'bay_a'}
    assert parse_settings({}, 'map').dock_ids == {}
    with pytest.raises(ValueError):
        parse_settings({'dock_ids': [P]}, 'map')


def test_node_table_still_used():
    """도킹을 끼워도 nodePosition 없는 node는 설정 표 좌표로 주행한다(기존 동작 유지)."""
    robot = Robot()
    ports = Ports(navigate=robot.navigate, run_action=with_docking(robot.run_action, NAV2, robot.ports()))
    runner = OrderRunner(ports, DEFAULT_ACTION_MAP, {'A': NavTarget(1.0, 0.0, 0.0, 'map'),
                                                     'B': NavTarget(2.0, 0.0, 0.0, 'map')})
    msg = move_pallet_order()
    for n in msg['nodes']:
        del n['nodePosition']
    assert runner.receive(msg)
    assert runner.run() == 'SUCCEEDED'
