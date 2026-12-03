"""BA-05 「파레트 밑에 있음」 연결부 시험: state errors의 FATAL, 새 order 거부, instantActions는 받음, 풀기 뒤 order 받음.

MQTT 발행·주행·도킹·들기 서비스는 가짜다(ROS 없음). ROS 노드 시험은 test_under_pallet_ros.py.
"""
import json
import os

import pytest

from eyetoarm_amr import vda_messages as vm
from eyetoarm_amr.connector_core import ConnectorCore, Sources, TopicConfig
from eyetoarm_amr.docking import UNDER_PALLET, DockConfig, UnderPallet, with_docking
from eyetoarm_amr.order_runner import OrderRunner, Ports
from eyetoarm_amr.settings import DEFAULT_ACTION_MAP

from test_docking import P, Robot, move_pallet_order
from test_instant_actions import Bus, act, instant

SCHEMA_DIR = os.environ.get('EYETOARM_VDA_SCHEMA_DIR', '')


def make_core(robot, bus):
    """도킹 nav2를 끼운 연결부(order 실행·서비스 호출은 그 자리에서 바로)."""
    ports = Ports(robot.navigate, with_docking(robot.run_action, DockConfig('nav2'), robot.ports()),
                  order_block=robot.under_pallet.order_block)

    def factory(on_change):
        """OrderRunner를 만들고 가짜 로봇이 nodeId를 읽게 한다."""
        robot.runner = OrderRunner(ports, DEFAULT_ACTION_MAP, {}, on_change)
        return robot.runner

    return ConnectorCore(TopicConfig(), vm.BaseInfo('3.0.0', 'eyetoarm', 'amr_1'), factory, bus.publish,
                         Sources(), wall_clock=lambda: 0.0, start_thread=lambda fn: fn(),
                         run_action=robot.run_action, stop_charging_service=DEFAULT_ACTION_MAP['stopCharging'],
                         under_pallet=robot.under_pallet)


def stuck_core():
    """undock이 늘 실패하는 로봇으로 order 하나를 돌려 파레트 밑이 된 연결부."""
    robot, bus = Robot(undock_ok=False), Bus()
    core = make_core(robot, bus)
    assert core.on_order_payload(json.dumps(move_pallet_order('o1')))
    assert core.runner.result == 'FAILED' and robot.under_pallet.active
    return core, robot, bus


def error_types(state):
    """state errors의 (errorType, errorLevel) 목록."""
    return [(e['errorType'], e['errorLevel']) for e in state['errors']]


def test_state_shows_fatal_while_under_pallet():
    """파레트 밑이 되면 보낸 state errors에 UNDER_PALLET FATAL이 실리고(drop 실패 CRITICAL과 함께), 풀면 빠진다."""
    core, _, bus = stuck_core()

    last = bus.states()[-1]
    assert (UNDER_PALLET, 'FATAL') in error_types(last)
    assert (vm.ACTION_FAILED, 'CRITICAL') in error_types(last)

    ok, _ = core.clear_under_pallet()
    assert ok
    assert (UNDER_PALLET, 'FATAL') not in error_types(bus.states()[-1])       # 풀면 state를 바로 보냄


def test_fatal_stays_visible_after_many_rejections():
    """거부 오류가 많이 쌓여(보관 상한 20) order 오류가 밀려나도 FATAL은 따로 실려 늘 보인다."""
    core, _, _ = stuck_core()
    for i in range(30):
        assert not core.on_order_payload(json.dumps(move_pallet_order(f'r{i}')))

    types = error_types(core.build_state())
    assert types.count((UNDER_PALLET, 'FATAL')) == 1
    assert types.count((vm.MOBILE_ROBOT_NOT_AVAILABLE, 'WARNING')) == 20


def test_new_order_rejected_then_accepted_after_clear():
    """파레트 밑: 새 order 거부(MOBILE_ROBOT_NOT_AVAILABLE, 로봇 움직임 없음) → 풀기 → 같은 order를 받아 실행."""
    core, robot, _ = stuck_core()
    moves = len(robot.log)

    assert not core.on_order_payload(json.dumps(move_pallet_order('o2')))
    assert len(robot.log) == moves
    assert core.runner.snapshot()['orderId'] == 'o1'

    robot.undock_results = [True]
    assert core.clear_under_pallet() == (True, '파레트 밑 상태 풂: 새 order를 받음')
    assert core.on_order_payload(json.dumps(move_pallet_order('o2')))
    assert core.runner.result == 'SUCCEEDED'
    assert (vm.MOBILE_ROBOT_NOT_AVAILABLE, 'WARNING') not in error_types(core.build_state())   # 새 order를 받으면 거부 오류 끝


def test_clear_when_not_under_pallet_changes_nothing():
    """파레트 밑이 아니면 풀기는 False와 이유, state도 보내지 않음."""
    bus = Bus()
    core = make_core(Robot(), bus)
    sent = len(bus.sent)

    ok, why = core.clear_under_pallet()
    assert not ok and '아님' in why
    assert len(bus.sent) == sent


def test_instant_actions_still_accepted_under_pallet():
    """파레트 밑에서도 instantActions는 받는다: stopCharging FINISHED, cancelOrder는 취소할 order 없음으로 처리."""
    core, robot, _ = stuck_core()

    core.on_instant_actions_payload(json.dumps(instant(act('s1', 'stopCharging'), act('c1', 'cancelOrder'))))

    states = {s['actionId']: s for s in core.build_state()['instantActionStates']}
    assert states['s1']['actionStatus'] == 'FINISHED'
    assert ('srv', DEFAULT_ACTION_MAP['stopCharging']) in robot.log
    assert states['c1']['actionStatus'] == 'FAILED'                      # 실행 중 order 없음(6.1.3.2)
    types = error_types(core.build_state())
    assert (vm.NO_ORDER_TO_CANCEL, 'WARNING') in types
    assert (vm.INVALID_INSTANT_ACTION, 'WARNING') not in types           # 거부가 아니라 받아서 처리함
    assert robot.under_pallet.active                                     # instant action으로는 풀리지 않음


def test_default_core_has_no_under_pallet_error():
    """도킹 없이 만든 연결부(기본 UnderPallet)는 errors에 아무것도 더하지 않는다(dock_mode none 무변경)."""
    core = make_core(Robot(), Bus())
    assert isinstance(core.under_pallet, UnderPallet)
    assert core.build_state()['errors'] == []


@pytest.mark.skipif(not SCHEMA_DIR, reason='EYETOARM_VDA_SCHEMA_DIR 없음(공식 스키마 사본 경로)')
def test_under_pallet_state_matches_official_schema():
    """FATAL(errorHint·errorReferences 포함)과 MOBILE_ROBOT_NOT_AVAILABLE이 실린 state가 공식 state 스키마를 통과."""
    jsonschema = pytest.importorskip('jsonschema')
    core, _, _ = stuck_core()
    assert not core.on_order_payload(json.dumps(move_pallet_order('o2')))

    with open(os.path.join(SCHEMA_DIR, 'state.schema'), encoding='utf-8') as f:
        jsonschema.validate(core.build_state(), json.load(f))


def test_none_mode_never_blocks():
    """dock_mode none: undock을 부르지 않으니 파레트 밑이 되지 않고, 다음 order도 받는다(지금 동작 그대로)."""
    robot, bus = Robot(undock_ok=False), Bus()
    ports = Ports(robot.navigate, with_docking(robot.run_action, DockConfig(), None),
                  order_block=robot.under_pallet.order_block)
    core = ConnectorCore(TopicConfig(), vm.BaseInfo('3.0.0', 'eyetoarm', 'amr_1'),
                         lambda on_change: OrderRunner(ports, DEFAULT_ACTION_MAP, {}, on_change), bus.publish,
                         Sources(), wall_clock=lambda: 0.0, start_thread=lambda fn: fn(),
                         under_pallet=robot.under_pallet)

    assert core.on_order_payload(json.dumps(move_pallet_order('o1')))
    assert core.runner.result == 'SUCCEEDED'
    assert robot.log == [('nav', 'A'), ('srv', f'lift/{P}/pick'), ('nav', 'B'), ('srv', f'lift/{P}/drop')]
    assert core.on_order_payload(json.dumps(move_pallet_order('o2')))
