"""pick 앞 dock_robot·drop 뒤 undock_robot 끼우기(docking.py) 시험: 순서, 실패 처리, none 방식 무변경, 잘못된 설정 거부.

BA-04(dock_id = pick이 붙은 nodeId, 표는 덮어쓰기)·BA-05(undock 재시도 1회, 두 번 실패면 파레트 밑 → 새 order 거부) 포함.
#551(A 결정 2026-12-02 「나」): 도킹 뒤 pick 실패는 붙음 상태로 가름(붙지 않음 → 빠져나와 붙이기 전 실패, 붙음·모름 →
파레트 밑), drop 실패는 파레트 밑.
"""
import pytest

from eyetoarm_amr import vda_messages as vm
from eyetoarm_amr.docking import UNDER_PALLET, DockConfig, DockPorts, UnderPallet, check_lift_dock_mode, with_docking
from eyetoarm_amr.order_runner import NavTarget, OrderRunner, Outcome, Ports
from eyetoarm_amr.settings import DEFAULT_ACTION_MAP, parse_settings

P = 'pallet_bolt_a'


class Robot:
    """주행·동작·도킹을 한 줄 기록으로 남기는 가짜(각 결과는 설정)."""

    def __init__(self, dock_ok=True, undock_ok=True, pick_ok=True, drop_ok=True, attached=None):
        """결과를 정한다. undock_ok는 참·거짓 하나(늘 같음) 또는 부를 때마다의 목록(다 쓰면 마지막 값).
        attached: 들기 노드가 알린 붙음 상태(True·False, None = 모름)."""
        self.log = []
        self.attached = attached
        self.dock_ok, self.pick_ok, self.drop_ok = dock_ok, pick_ok, drop_ok
        self.undock_results = list(undock_ok) if isinstance(undock_ok, (list, tuple)) else [undock_ok]
        self.runner = None                 # node_id를 읽을 OrderRunner(만든 뒤 넣음)
        self.under_pallet = UnderPallet()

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
        ok = self.undock_results.pop(0) if len(self.undock_results) > 1 else self.undock_results[0]
        return Outcome(True, 'undock 성공') if ok else Outcome(False, 'undock_robot 실패: error_code=905')

    def node_id(self):
        """지금 action이 붙은 node(OrderRunner가 없으면 '')."""
        return self.runner.action_node_id if self.runner is not None else ''

    def announce(self, pallet):
        """도킹 신호 기록."""
        self.log.append(('dock_state', pallet))

    def ports(self):
        """DockPorts."""
        return DockPorts(dock=self.dock, undock=self.undock, announce=self.announce, node_id=self.node_id,
                         under_pallet=self.under_pallet, attached=lambda: self.attached)

    def make_runner(self, cfg, node_table=None):
        """도킹을 끼운 OrderRunner(파레트 밑이면 새 order 거부)."""
        ports = Ports(navigate=self.navigate, run_action=with_docking(self.run_action, cfg, self.ports()),
                      order_block=self.under_pallet.order_block)
        self.runner = OrderRunner(ports, DEFAULT_ACTION_MAP, node_table or {})
        return self.runner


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
    runner = robot.make_runner(cfg)
    assert runner.receive(move_pallet_order())
    return runner.run(), runner.snapshot()


NAV2 = DockConfig('nav2')


def test_nav2_order_sequence():
    """nav2: 주행 → dock → 도킹 신호 → pick → 주행 → drop → 신호 풂 → undock 순서."""
    robot = Robot()
    result, snap = run_order(robot, NAV2)

    assert result == 'SUCCEEDED'
    assert robot.log == [('nav', 'A'), ('dock', 'A'), ('dock_state', P), ('srv', f'lift/{P}/pick'),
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
    assert robot.log == [('nav', 'A'), ('dock', 'A')]
    pick, drop = snap['actionStates']
    assert pick['actionStatus'] == 'FAILED' and 'error_code=904' in pick['actionResult']
    assert drop['actionStatus'] == 'FAILED'
    err = snap['errors'][-1]
    assert err['errorType'] == vm.ACTION_FAILED and 'error_code=904' in err['errorDescription']
    assert '붙이기 전' in err['errorDescription']


def test_undock_failure_fails_drop_with_reason():
    """undock_robot 두 번(처음 + 재시도) 실패: 내림·뗌은 끝났지만 drop 동작 FAILED, 이유에 사용자 확인과 error_code."""
    robot = Robot(undock_ok=False)
    result, snap = run_order(robot, NAV2)

    assert result == 'FAILED'
    assert robot.log[-4:] == [('srv', f'lift/{P}/drop'), ('dock_state', ''), ('undock',), ('undock',)]
    drop = snap['actionStates'][1]
    assert drop['actionStatus'] == 'FAILED'
    assert '사용자 확인' in drop['actionResult'] and 'error_code=905' in drop['actionResult']


def test_drop_failure_does_not_undock():
    """들기 drop이 실패하면 도킹을 풀지 않고(파레트가 붙어 있을 수 있음) 그 실패 설명을 담아 보고."""
    robot = Robot(drop_ok=False)
    result, snap = run_order(robot, NAV2)

    assert result == 'FAILED'
    assert robot.log[-1] == ('srv', f'lift/{P}/drop')
    result_text = snap['actionStates'][1]['actionResult']
    assert '서비스 실패' in result_text and '움직이지 않음' in result_text


def test_dock_ids_table_overrides_node_id():
    """dock_ids 표(nodeId → dock_id)에 그 node가 있으면 그 이름으로 도킹하고, 도킹 신호는 파레트 이름(BA-04)."""
    robot = Robot()
    run_order(robot, DockConfig('nav2', {'A': 'bay_bolt_a'}))
    assert robot.log[1:3] == [('dock', 'bay_bolt_a'), ('dock_state', P)]


def test_dock_id_is_node_id_not_pallet_name():
    """표가 비면 dock_id = pick이 붙은 nodeId(D vda_node_id), 파레트 이름(loadId)이 아님(BA-04)."""
    robot = Robot()
    runner = robot.make_runner(NAV2)
    msg = move_pallet_order()
    msg['nodes'][0]['nodeId'] = 'CELL_1'
    assert runner.receive(msg)

    assert runner.run() == 'SUCCEEDED'
    assert ('dock', 'CELL_1') in robot.log
    assert ('dock', P) not in robot.log
    assert ('dock_state', P) in robot.log                # 붙일 파레트는 여전히 loadId


def test_dock_ids_table_keyed_by_pallet_is_not_used():
    """표 열쇠는 nodeId: 파레트 이름 열쇠는 맞지 않아 nodeId 그대로 쓴다(지난 표 형식이 조용히 먹히지 않음)."""
    robot = Robot()
    run_order(robot, DockConfig('nav2', {P: 'bay_bolt_a'}))
    assert robot.log[1] == ('dock', 'A')


def test_pick_on_edge_does_not_dock():
    """edge에 붙은 pick은 도킹할 자리를 몰라 도킹·붙이기 없이 실패."""
    robot = Robot()
    runner = robot.make_runner(NAV2)
    msg = move_pallet_order()
    pick = msg['nodes'][0]['actions'].pop()
    msg['edges'][0]['actions'] = [pick]
    assert runner.receive(msg)

    assert runner.run() == 'FAILED'
    assert not any(e[0] == 'dock' for e in robot.log)
    st = next(a for a in runner.snapshot()['actionStates'] if a['actionId'] == 'a-pick')
    assert st['actionStatus'] == 'FAILED' and 'nodeId' in st['actionResult']


def test_action_node_id_cleared_after_actions():
    """action_node_id는 node action 동안만 그 node, 끝나면 ''."""
    robot = Robot()
    seen = []
    original = robot.run_action
    robot.run_action = lambda s, a, p: (seen.append(robot.node_id()), original(s, a, p))[1]
    runner = robot.make_runner(NAV2)
    assert runner.receive(move_pallet_order())

    assert runner.run() == 'SUCCEEDED'
    assert seen == ['A', 'B']
    assert runner.action_node_id == ''


# ── BA-05: 빠져나오기 실패 뒤 ─────────────────────────────────────────
def test_undock_retried_once_then_succeeds():
    """undock 한 번 실패 → 한 번 더 부름 → 성공이면 drop FINISHED, 파레트 밑 아님."""
    robot = Robot(undock_ok=[False, True])
    result, snap = run_order(robot, NAV2)

    assert result == 'SUCCEEDED'
    assert robot.log[-3:] == [('dock_state', ''), ('undock',), ('undock',)]
    drop = snap['actionStates'][1]
    assert drop['actionStatus'] == 'FINISHED' and '재시도' in drop['actionResult']
    assert not robot.under_pallet.active


def test_undock_fails_twice_marks_under_pallet():
    """undock 두 번 실패 → drop FAILED, 세 번째는 부르지 않음, 파레트 밑 FATAL(참조 nodeId·loadId)."""
    robot = Robot(undock_ok=False)
    result, snap = run_order(robot, NAV2)

    assert result == 'FAILED'
    assert robot.log.count(('undock',)) == 2
    assert snap['actionStates'][1]['actionStatus'] == 'FAILED'
    assert robot.under_pallet.active
    (err,) = robot.under_pallet.errors()
    assert err['errorType'] == UNDER_PALLET and err['errorLevel'] == 'FATAL'
    refs = {r['referenceKey']: r['referenceValue'] for r in err['errorReferences']}
    assert refs == {'nodeId': 'B', 'loadId': P}
    assert 'clear_under_pallet' in err['errorHint']


def test_under_pallet_rejects_new_order_until_cleared():
    """파레트 밑이면 새 order를 MOBILE_ROBOT_NOT_AVAILABLE(WARNING, 참조 orderId)로 거부, 풀면 받는다."""
    robot = Robot(undock_ok=False)
    run_order(robot, NAV2)
    runner = robot.runner
    moves = len(robot.log)

    assert not runner.receive(move_pallet_order('o2'))
    err = runner.snapshot()['errors'][-1]
    assert err['errorType'] == vm.MOBILE_ROBOT_NOT_AVAILABLE and err['errorLevel'] == 'WARNING'
    assert err['errorReferences'] == [{'referenceKey': 'orderId', 'referenceValue': 'o2'}]
    assert len(robot.log) == moves                       # 거부된 order는 아무것도 움직이지 않음

    assert robot.under_pallet.clear()
    assert runner.receive(move_pallet_order('o3'))


def test_under_pallet_also_blocks_update_of_same_order():
    """파레트 밑이면 같은 orderId 갱신도 다른 이유보다 먼저 MOBILE_ROBOT_NOT_AVAILABLE로 거부."""
    robot = Robot(undock_ok=False)
    run_order(robot, NAV2)
    msg = move_pallet_order()
    msg['orderUpdateId'] = 1

    assert not robot.runner.receive(msg)
    assert robot.runner.snapshot()['errors'][-1]['errorType'] == vm.MOBILE_ROBOT_NOT_AVAILABLE


def test_undock_exception_counts_as_failure_and_marks_under_pallet():
    """undock 함수가 예외를 내도 실패로 세어 재시도하고, 두 번이면 파레트 밑으로 표시(예외로 표시를 건너뛰지 않음)."""
    robot = Robot()
    calls = []

    def broken():
        """늘 예외."""
        calls.append(1)
        raise RuntimeError('액션 클라이언트 끊김')

    robot.undock = broken
    result, snap = run_order(robot, NAV2)

    assert result == 'FAILED' and len(calls) == 2
    assert robot.under_pallet.active
    assert 'RuntimeError' in snap['actionStates'][1]['actionResult']


def test_drop_failure_marks_under_pallet():
    """들기 drop이 실패하면 움직이지 않고 파레트 밑 표시(참조 nodeId·loadId), 새 order는 거부(#551, A 결정 「나」)."""
    robot = Robot(drop_ok=False)
    run_order(robot, NAV2)

    assert robot.under_pallet.active
    assert ('undock',) not in robot.log and ('dock_state', '') not in robot.log
    (err,) = robot.under_pallet.errors()
    assert {r['referenceKey']: r['referenceValue'] for r in err['errorReferences']} == {'nodeId': 'B', 'loadId': P}
    assert not robot.runner.receive(move_pallet_order('o2'))
    assert robot.runner.snapshot()['errors'][-1]['errorType'] == vm.MOBILE_ROBOT_NOT_AVAILABLE


def test_pick_failure_before_attach_undocks_and_reports_before_attach():
    """도킹 뒤 pick이 붙이기 전에 실패(들기 노드 붙음 false): 도킹 신호 풂 → undock → pick 실패(「붙이기 전」),
    파레트 밑 표시 없음, 새 order는 받는다(#551)."""
    robot = Robot(pick_ok=False, attached=False)
    result, snap = run_order(robot, NAV2)

    assert result == 'FAILED'
    assert robot.log == [('nav', 'A'), ('dock', 'A'), ('dock_state', P), ('srv', f'lift/{P}/pick'),
                         ('dock_state', ''), ('undock',)]
    pick = snap['actionStates'][0]
    assert pick['actionStatus'] == 'FAILED' and '붙이기 전' in pick['actionResult']
    assert '서비스 실패' in pick['actionResult']
    assert not robot.under_pallet.active
    assert robot.runner.receive(move_pallet_order('o2'))


def test_pick_failure_before_attach_retries_undock_once():
    """붙이기 전 pick 실패 뒤 undock이 한 번 실패하면 한 번 더 부르고, 성공하면 파레트 밑 표시 없음."""
    robot = Robot(pick_ok=False, attached=False, undock_ok=[False, True])
    result, snap = run_order(robot, NAV2)

    assert result == 'FAILED' and robot.log.count(('undock',)) == 2
    assert '붙이기 전' in snap['actionStates'][0]['actionResult']
    assert not robot.under_pallet.active


def test_pick_failure_before_attach_undock_fails_twice_marks_under_pallet():
    """붙이기 전 pick 실패 뒤 undock 두 번 실패: 파레트 밑 표시(참조 nodeId A·loadId), 새 order 거부."""
    robot = Robot(pick_ok=False, attached=False, undock_ok=False)
    result, snap = run_order(robot, NAV2)

    assert result == 'FAILED' and robot.log.count(('undock',)) == 2
    assert robot.under_pallet.active
    (err,) = robot.under_pallet.errors()
    assert {r['referenceKey']: r['referenceValue'] for r in err['errorReferences']} == {'nodeId': 'A', 'loadId': P}
    assert 'error_code=905' in snap['actionStates'][0]['actionResult']
    assert not robot.runner.receive(move_pallet_order('o2'))


@pytest.mark.parametrize('attached', [True, None])
def test_pick_failure_attached_or_unknown_stays_and_marks_under_pallet(attached):
    """도킹 뒤 pick 실패, 붙었거나 붙음 여부 모름: 움직이지 않음(undock·신호 풂 없음), 파레트 밑 표시(참조 nodeId·loadId),
    새 order는 MOBILE_ROBOT_NOT_AVAILABLE(#551)."""
    robot = Robot(pick_ok=False, attached=attached)
    result, snap = run_order(robot, NAV2)

    assert result == 'FAILED'
    assert robot.log == [('nav', 'A'), ('dock', 'A'), ('dock_state', P), ('srv', f'lift/{P}/pick')]
    assert '붙이기 전' not in snap['actionStates'][0]['actionResult']
    assert robot.under_pallet.active
    (err,) = robot.under_pallet.errors()
    assert {r['referenceKey']: r['referenceValue'] for r in err['errorReferences']} == {'nodeId': 'A', 'loadId': P}

    assert not robot.runner.receive(move_pallet_order('o2'))
    err = robot.runner.snapshot()['errors'][-1]
    assert err['errorType'] == vm.MOBILE_ROBOT_NOT_AVAILABLE


def test_attached_read_failure_counts_as_unknown():
    """붙음 상태 읽기가 예외를 내거나 bool이 아니면 「모름」으로 보고 움직이지 않는다."""
    for value in (RuntimeError('끊김'), 'yes'):
        robot = Robot(pick_ok=False)

        def read(value=value):
            """예외면 던지고 아니면 그 값."""
            if isinstance(value, Exception):
                raise value
            return value
        robot.ports = (lambda r=robot, f=read: DockPorts(dock=r.dock, undock=r.undock, announce=r.announce,
                                                          node_id=r.node_id, under_pallet=r.under_pallet,
                                                          attached=f))
        run_order(robot, NAV2)
        assert robot.under_pallet.active and ('undock',) not in robot.log


def test_dock_ports_without_attached_is_unknown():
    """DockPorts에 붙음 함수를 넣지 않으면 늘 모름(None)."""
    up = UnderPallet()
    ports = DockPorts(dock=lambda d: Outcome(True, ''), undock=lambda: Outcome(True, ''), announce=lambda p: None,
                      node_id=lambda: 'A', under_pallet=up)
    assert ports.attached() is None


def test_pick_service_exception_handled_like_failure():
    """들기 pick 서비스가 예외를 내도 실패로 보고 붙음 상태에 따라 처리한다(붙지 않음 → 빠져나옴)."""
    robot = Robot(attached=False)

    def boom(service, action_type, params):
        """pick이면 예외."""
        robot.log.append(('srv', service))
        if action_type == 'pick':
            raise RuntimeError('서비스 끊김')
        return Outcome(True, '서비스 성공')
    robot.run_action = boom
    result, snap = run_order(robot, NAV2)

    assert result == 'FAILED' and robot.log[-1] == ('undock',)
    assert 'RuntimeError' in snap['actionStates'][0]['actionResult']


def test_under_pallet_clear_reports_whether_it_was_set():
    """clear는 켜져 있었을 때만 True, order_block은 꺼지면 ''."""
    up = UnderPallet()
    assert not up.clear() and up.order_block() == '' and up.errors() == []
    up.mark('시험', [('nodeId', 'B')])
    assert up.active and up.order_block()
    assert up.clear() and not up.active and up.order_block() == ''


def test_other_actions_pass_through():
    """pick·drop·startCharging 밖 동작(충전 멈춤)은 도킹 없이 그대로(startCharging 도킹은 test_charger_docking, #558)."""
    robot = Robot()
    run = with_docking(robot.run_action, NAV2, robot.ports())
    assert run('battery/stop_charging', 'stopCharging', {}).ok
    assert robot.log == [('srv', 'battery/stop_charging')]


def test_pick_without_load_id_does_not_dock():
    """loadId가 없으면 도킹도 붙이기도 하지 않고 실패."""
    robot = Robot()
    run = with_docking(robot.run_action, NAV2, robot.ports())
    out = run('lift/x/pick', 'pick', {})
    assert not out.ok and robot.log == []


@pytest.mark.parametrize('kwargs', [{'mode': 'auto'}, {'mode': 'nav2', 'dock_ids': {' A': 'd'}},
                                    {'mode': 'nav2', 'dock_ids': {P: ' '}}])
def test_bad_dock_config_rejected(kwargs):
    """모르는 방식, 공백 있는 nodeId, 빈 dock_id는 설정 오류."""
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
    """설정 파일 dock_ids(nodeId → dock_id)를 읽고, 형이 틀리면 거부."""
    assert parse_settings({'dock_ids': {'CELL_1': 'bay_a'}}, 'map').dock_ids == {'CELL_1': 'bay_a'}
    assert parse_settings({}, 'map').dock_ids == {}
    with pytest.raises(ValueError):
        parse_settings({'dock_ids': [P]}, 'map')


def test_node_table_still_used():
    """도킹을 끼워도 nodePosition 없는 node는 설정 표 좌표로 주행한다(기존 동작 유지)."""
    robot = Robot()
    runner = robot.make_runner(NAV2, {'A': NavTarget(1.0, 0.0, 0.0, 'map'), 'B': NavTarget(2.0, 0.0, 0.0, 'map')})
    msg = move_pallet_order()
    for n in msg['nodes']:
        del n['nodePosition']
    assert runner.receive(msg)
    assert runner.run() == 'SUCCEEDED'
