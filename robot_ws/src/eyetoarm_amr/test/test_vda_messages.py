"""VDA 5050 3.0.0 메시지 검사·생성 시험(스키마 필수 필드·열거값)."""
import json
import os

import pytest

from eyetoarm_amr import vda_messages as vm

SCHEMA_DIR = os.environ.get('EYETOARM_VDA_SCHEMA_DIR', '')
BASE = vm.BaseInfo('3.0.0', 'EyetoArm', 'amr1')


def order(**over):
    """시험용 MOVE_PALLET order(출발 node pick → edge → 도착 node drop)."""
    msg = {
        'headerId': 1, 'timestamp': '2026-12-01T00:00:00.000Z', 'version': '3.0.0',
        'manufacturer': 'EyetoArm', 'serialNumber': 'amr1', 'orderId': 'job-1', 'orderUpdateId': 0,
        'nodes': [
            {'nodeId': 'A', 'sequenceId': 0, 'released': True,
             'nodePosition': {'x': 1.0, 'y': 2.0, 'theta': 0.0, 'mapId': 'map'},
             'actions': [{'actionId': 'a1', 'actionType': 'pick', 'blockingType': 'HARD'}]},
            {'nodeId': 'B', 'sequenceId': 2, 'released': True,
             'nodePosition': {'x': 3.0, 'y': 2.0, 'mapId': 'map'},
             'actions': [{'actionId': 'a2', 'actionType': 'drop', 'blockingType': 'HARD'}]},
        ],
        'edges': [{'edgeId': 'e1', 'sequenceId': 1, 'released': True, 'actions': []}],
    }
    msg.update(over)
    return msg


def test_valid_order_passes():
    """필수 필드를 갖춘 order는 통과한다."""
    vm.validate_order(order())


def test_single_node_order_with_empty_edges_passes():
    """node 하나·edges 빈 목록도 유효한 order다(계획서 §2.8.1)."""
    msg = order()
    msg['nodes'] = msg['nodes'][:1]
    msg['edges'] = []
    vm.validate_order(msg)


@pytest.mark.parametrize('field', vm.ORDER_REQUIRED)
def test_missing_top_level_field_rejected(field):
    """최상위 필수 필드가 하나라도 없으면 VALIDATION_FAILURE."""
    msg = order()
    del msg[field]
    with pytest.raises(vm.OrderValidationError) as exc:
        vm.validate_order(msg)
    assert exc.value.error_type == vm.VALIDATION_FAILURE


@pytest.mark.parametrize('path', [('nodes', 0, 'released'), ('nodes', 1, 'actions'),
                                  ('edges', 0, 'sequenceId'), ('nodes', 0, 'actions', 0, 'blockingType')])
def test_missing_nested_field_rejected(path):
    """node·edge·action 필수 필드가 없으면 거부한다."""
    msg = order()
    target = msg
    for key in path[:-1]:
        target = target[key]
    del target[path[-1]]
    with pytest.raises(vm.OrderValidationError):
        vm.validate_order(msg)


def test_bad_blocking_type_rejected():
    """blockingType은 NONE·SOFT·SINGLE·HARD만."""
    msg = order()
    msg['nodes'][0]['actions'][0]['blockingType'] = 'BLOCK'
    with pytest.raises(vm.OrderValidationError):
        vm.validate_order(msg)


def test_bool_is_not_integer():
    """JSON true를 정수 필드(orderUpdateId)로 받지 않는다."""
    with pytest.raises(vm.OrderValidationError):
        vm.validate_order(order(orderUpdateId=True))


def test_non_finite_position_rejected():
    """nodePosition에 무한대·NaN이 오면 거부한다."""
    msg = order()
    msg['nodes'][1]['nodePosition']['x'] = float('inf')
    with pytest.raises(vm.OrderValidationError):
        vm.validate_order(msg)


def test_node_edge_must_alternate():
    """node와 edge가 번갈아 오지 않으면(edge로 끝남) 거부한다."""
    msg = order()
    msg['edges'].append({'edgeId': 'e2', 'sequenceId': 3, 'released': True, 'actions': []})
    with pytest.raises(vm.OrderValidationError):
        vm.validate_order(msg)


def test_duplicate_sequence_rejected():
    """sequenceId가 겹치면 거부한다."""
    msg = order()
    msg['edges'][0]['sequenceId'] = 2
    with pytest.raises(vm.OrderValidationError):
        vm.validate_order(msg)


def test_validation_error_carries_order_reference():
    """거부 오류에 orderId·orderUpdateId 참조가 붙는다(VDA 표 9)."""
    with pytest.raises(vm.OrderValidationError) as exc:
        vm.validate_order(order(nodes=[]))
    assert ('orderId', 'job-1') in exc.value.references


def test_header_counter_per_topic():
    """headerId는 토픽마다 0부터 1씩 는다."""
    hc = vm.HeaderCounter()
    assert [hc.next('state'), hc.next('state'), hc.next('connection'), hc.next('state')] == [0, 1, 0, 2]


def test_timestamp_format():
    """timestamp는 ISO8601 UTC 밀리초 Z."""
    assert vm.iso_timestamp(0.123) == '1970-01-01T00:00:00.123Z'


def snapshot():
    """state 만들기용 order 사본."""
    return {'orderId': 'job-1', 'orderUpdateId': 0, 'lastNodeId': 'A', 'lastNodeSequenceId': 0,
            'nodeStates': [], 'edgeStates': [], 'actionStates': [], 'errors': [], 'driving': False}


def test_state_has_all_required_fields():
    """state에 스키마 필수 필드 18개가 모두 있고 하위 필수도 채운다."""
    st = vm.build_state(5, 'T', BASE, snapshot(), loads=[{'loadId': 'pallet_1'}],
                        power=vm.power_supply(0.5, True), position=None)
    required = ('headerId', 'timestamp', 'version', 'manufacturer', 'serialNumber', 'orderId', 'orderUpdateId',
                'lastNodeId', 'lastNodeSequenceId', 'nodeStates', 'edgeStates', 'driving', 'actionStates',
                'instantActionStates', 'powerSupply', 'operatingMode', 'errors', 'safetyState')
    assert all(k in st for k in required)
    assert st['powerSupply'] == {'stateOfCharge': 50.0, 'charging': True}
    assert st['safetyState'] == {'activeEmergencyStop': 'NONE', 'fieldViolation': False}
    assert st['loads'] == [{'loadId': 'pallet_1'}]
    assert 'mobileRobotPosition' not in st


def test_power_supply_clamped_and_nan_safe():
    """stateOfCharge = percentage × 100, 0~100으로 자르고 NaN은 0."""
    assert vm.power_supply(1.2, False)['stateOfCharge'] == 100.0
    assert vm.power_supply(float('nan'), False)['stateOfCharge'] == 0.0


def test_position_theta_wrapped():
    """mobileRobotPosition.theta를 −π~π로 맞춘다."""
    pos = vm.mobile_robot_position(1.0, 2.0, 4.0, 'map', True)
    assert -3.14159265359 <= pos['theta'] <= 3.14159265359 and pos['localized'] is True


def test_connection_uses_3_0_enum():
    """connectionState는 3.0.0 값(CONNECTION_BROKEN)만, 2.x 표기 CONNECTIONBROKEN은 거부."""
    assert vm.build_connection(0, 'T', BASE, 'CONNECTION_BROKEN')['connectionState'] == 'CONNECTION_BROKEN'
    with pytest.raises(ValueError):
        vm.build_connection(0, 'T', BASE, 'CONNECTIONBROKEN')


def test_error_level_checked():
    """errorLevel은 열거값만."""
    with pytest.raises(ValueError):
        vm.make_error('X', 'ERROR', 'd')


@pytest.mark.skipif(not SCHEMA_DIR, reason='EYETOARM_VDA_SCHEMA_DIR 없음(공식 스키마 사본 경로)')
def test_built_messages_match_official_schema():
    """만든 state·connection과 시험 order가 VDA 공식 JSON 스키마를 통과한다(jsonschema 있을 때)."""
    jsonschema = pytest.importorskip('jsonschema')

    def load(name):
        with open(os.path.join(SCHEMA_DIR, name + '.schema'), encoding='utf-8') as f:
            return json.load(f)

    st = vm.build_state(0, '2026-12-01T00:00:00.000Z', BASE, snapshot(), loads=[{'loadId': 'p'}],
                        power=vm.power_supply(0.5, False),
                        position=vm.mobile_robot_position(0.0, 0.0, 0.0, 'map', True))
    jsonschema.validate(st, load('state'))
    jsonschema.validate(vm.build_connection(0, '2026-12-01T00:00:00.000Z', BASE, 'ONLINE'), load('connection'))
    jsonschema.validate(order(), load('order'))
