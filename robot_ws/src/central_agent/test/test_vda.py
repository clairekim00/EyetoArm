"""Task → VDA order 시험 (작업계획 12/5 vda.py 중 order 만들기, EA-04 loadId)."""

import sys
from pathlib import Path

import pytest

from central_agent.config import ConfigError, load_config
from central_agent.model import Task, TaskKind
from central_agent.registry import build_world
from central_agent.vda import OrderBuildError, OrderHeader, build_order, iso_timestamp

CONFIG_DIR = Path(__file__).resolve().parent.parent / 'config'
HEADER = OrderHeader(manufacturer='eyetoarm', serial_number='amr_1')
TS = iso_timestamp(1796187600.5)

# 로봇 쪽 연결부(담당자 A, eyetoarm_amr)의 순수 함수로 교차 검사. 소스 트리에 있을 때만.
_AMR_SRC = Path(__file__).resolve().parents[2] / 'eyetoarm_amr'
if _AMR_SRC.is_dir():
    sys.path.insert(0, str(_AMR_SRC))
amr_vm = pytest.importorskip('eyetoarm_amr.vda_messages')
amr_runner = pytest.importorskip('eyetoarm_amr.order_runner')
AMR_ACTION_MAP = {'pick': 'lift/{loadId}/pick', 'drop': 'lift/{loadId}/drop',
                  'startCharging': 'battery/start_charging'}


@pytest.fixture
def world():
    return build_world(load_config(CONFIG_DIR))


def move(pallet_id='P1', frm='CELL_BOLT_A', to='DRAIN'):
    return Task('T3', TaskKind.MOVE_PALLET, 1, 0, pallet_id=pallet_id, from_slot=frm, to_slot=to,
                robot='amr_1', order_id='T3#1', attempts=1)


def params(action):
    return {p['key']: p['value'] for p in action.get('actionParameters', [])}


def robot_accepts(order):
    """로봇 쪽이 받는지: 형식 검사 + action마다 서비스 이름을 만들 수 있는지(loadId 검사)."""
    amr_vm.validate_order(order)
    for n in order['nodes']:
        for a in n['actions']:
            amr_runner.resolve_service(AMR_ACTION_MAP[a['actionType']], params(a))


def test_move_pallet_order_has_pick_and_drop_with_load_id(world):
    order = build_order(world, move(), HEADER, 7, TS)
    assert (order['orderId'], order['orderUpdateId'], order['headerId']) == ('T3#1', 0, 7)
    assert (order['version'], order['serialNumber'], order['timestamp']) == \
        ('3.0.0', 'amr_1', '2026-12-02T05:00:00.500Z')
    start, end = order['nodes']
    assert (start['nodeId'], end['nodeId']) == ('n_cell_bolt_a', 'n_drain')
    assert [a['actionType'] for a in start['actions']] == ['pick']
    assert [a['actionType'] for a in end['actions']] == ['drop']
    for a in start['actions'] + end['actions']:
        assert params(a) == {'loadId': 'pallet_bolt_a'} and a['blockingType'] == 'HARD'
    assert [e['sequenceId'] for e in order['edges']] == [1]
    robot_accepts(order)


def test_pallet_without_load_id_uses_pallet_id(world):
    order = build_order(world, move('P4', 'STORE_1', 'STAGE_BOLT_A'), HEADER, 0, TS)
    assert params(order['nodes'][0]['actions'][0]) == {'loadId': 'P4'}
    robot_accepts(order)


def test_charge_and_go_to_orders(world):
    charge = Task('T9', TaskKind.CHARGE, 4, 0, to_slot='CHARGER_1', order_id='T9#1')
    order = build_order(world, charge, HEADER, 1, TS)
    assert [a['actionType'] for a in order['nodes'][0]['actions']] == ['startCharging']
    assert order['edges'] == []
    robot_accepts(order)
    park = Task('T10', TaskKind.GO_TO, 6, 0, to_slot='PARK', order_id='T10#1')
    robot_accepts(build_order(world, park, HEADER, 2, TS))


def test_bad_load_id_is_not_sent(world):
    world.pallets['P1'].load_id = 'pallet-bolt-a'          # 로봇 쪽이 거부할 글자
    with pytest.raises(OrderBuildError):
        build_order(world, move(), HEADER, 0, TS)


def test_order_needs_order_id_and_known_slots(world):
    with pytest.raises(OrderBuildError):
        build_order(world, Task('T1', TaskKind.GO_TO, 6, 0, to_slot='PARK'), HEADER, 0, TS)
    with pytest.raises(OrderBuildError):
        build_order(world, move(to='NOWHERE'), HEADER, 0, TS)


def test_config_rejects_bad_or_duplicate_load_id(tmp_path):
    for name in ('agent.yaml', 'thresholds.yaml'):
        (tmp_path / name).write_text((CONFIG_DIR / name).read_text())
    text = (CONFIG_DIR / 'slots.yaml').read_text()
    (tmp_path / 'slots.yaml').write_text(text.replace('load_id: pallet_bolt_b', 'load_id: pallet_bolt_a'))
    with pytest.raises(ConfigError, match='load_id 중복'):
        load_config(tmp_path)
    (tmp_path / 'slots.yaml').write_text(text.replace('load_id: pallet_nut', 'load_id: pallet nut'))
    with pytest.raises(ConfigError, match='영문'):
        load_config(tmp_path)
