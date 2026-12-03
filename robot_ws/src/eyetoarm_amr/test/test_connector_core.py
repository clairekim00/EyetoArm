"""연결부 중심: MQTT 토픽·QoS, order 받기 → 실행, state·connection 내용 시험(MQTT는 가짜)."""
import json

import pytest

from eyetoarm_amr import vda_messages as vm
from eyetoarm_amr.connector_core import ConnectorCore, Sources, TopicConfig
from eyetoarm_amr.order_runner import OrderRunner, Outcome, Ports
from eyetoarm_amr.settings import DEFAULT_ACTION_MAP, parse_settings

from test_order_runner import with_load
from test_vda_messages import order as plain_order


def order(**over):
    """기본 설정(파레트별 들기 서비스)에 맞게 loadId를 넣은 시험 order."""
    return with_load(plain_order(**over))


class Bus:
    """MQTT 발행 가짜."""

    def __init__(self):
        """보낸 메시지 목록."""
        self.sent = []

    def publish(self, topic, payload, qos, retain):
        """발행 기록(JSON 해석)."""
        self.sent.append((topic, json.loads(payload), qos, retain))

    def states(self):
        """보낸 state만."""
        return [m for t, m, _, _ in self.sent if t.endswith('/state')]


def make_core(bus, nav_ok=True, loads=None):
    """가짜 주행·동작·출처로 만든 연결부. 실행은 같은 스레드에서 바로."""
    ports = Ports(lambda n, t: Outcome(nav_ok, 'nav'), lambda s, a, p: Outcome(True, 'ok'))
    sources = Sources(loads=lambda: loads or [], power=lambda: vm.power_supply(0.8, False),
                      position=lambda: vm.mobile_robot_position(1.0, 2.0, 0.0, 'map', True))
    return ConnectorCore(TopicConfig(), vm.BaseInfo('3.0.0', 'EyetoArm', 'amr1'),
                         lambda on_change: OrderRunner(ports, DEFAULT_ACTION_MAP, {}, on_change),
                         bus.publish, sources, wall_clock=lambda: 0.0, start_thread=lambda fn: fn())


def test_topics_follow_vda_structure():
    """토픽은 interfaceName/majorVersion/manufacturer/serialNumber/topic, 기본값은 12/2 확정 값."""
    names = ('order', 'state', 'connection', 'instantActions')
    assert [TopicConfig().topic(n) for n in names] == [f'vda5050/v3/eyetoarm/amr_1/{n}' for n in names]


def test_config_file_defaults_match_confirmed_values():
    """설정 파일 amr_nodes.yaml의 연결부 기본값이 12/2 확정 값(안건 11)과 E agent.yaml과 같다."""
    import pathlib

    import yaml
    here = pathlib.Path(__file__).resolve().parents[1]
    params = yaml.safe_load((here / 'config' / 'amr_nodes.yaml').read_text(encoding='utf-8'))
    vda = params['/**/vda_connector']['ros__parameters']
    topics = TopicConfig(vda['interface_name'], vda['major_version'], vda['manufacturer'], vda['serial_number'])
    assert topics.topic('order') == 'vda5050/v3/eyetoarm/amr_1/order'
    assert vda['vda_version'] == '3.0.0'


def test_order_payload_runs_and_publishes_states():
    """order JSON을 받으면 실행하고, 사건마다 state를 QoS 0·retain 없이 보낸다."""
    bus = Bus()
    core = make_core(bus)

    assert core.on_order_payload(json.dumps(order()).encode())
    states = bus.states()
    assert len(states) >= 6
    assert all(q == 0 and not r for t, _, q, r in bus.sent if t.endswith('/state'))
    last = states[-1]
    assert last['orderId'] == 'job-1' and last['lastNodeId'] == 'B'
    assert [a['actionStatus'] for a in last['actionStates']] == ['FINISHED', 'FINISHED']


def test_state_header_ids_increase_by_one():
    """state headerId는 보낼 때마다 1씩 는다."""
    bus = Bus()
    core = make_core(bus)
    core.on_order_payload(json.dumps(order()))
    ids = [s['headerId'] for s in bus.states()]
    assert ids == list(range(len(ids)))


def test_state_carries_loads_power_position():
    """state에 붙은 파레트(loads)·powerSupply·mobileRobotPosition이 실린다."""
    bus = Bus()
    core = make_core(bus, loads=[{'loadId': 'pallet_1'}])
    core.publish_state()
    st = bus.states()[-1]
    assert st['loads'] == [{'loadId': 'pallet_1'}]
    assert st['powerSupply'] == {'stateOfCharge': 80.0, 'charging': False}
    assert st['mobileRobotPosition']['localized'] is True


def test_bad_json_rejected_with_validation_failure():
    """JSON이 아닌 order는 거부하고 VALIDATION_FAILURE를 state에 싣는다."""
    bus = Bus()
    core = make_core(bus)
    assert not core.on_order_payload(b'{not json')
    assert bus.states()[-1]['errors'][-1]['errorType'] == vm.VALIDATION_FAILURE


def test_failed_order_visible_to_e_rule():
    """주행 실패 order는 state에서 FAILED action과 오류로 보인다(E 판정: action FAILED)."""
    bus = Bus()
    core = make_core(bus, nav_ok=False)
    core.on_order_payload(json.dumps(order()))
    last = bus.states()[-1]
    assert any(a['actionStatus'] == 'FAILED' for a in last['actionStates'])
    assert last['errors'][-1]['errorType'] == vm.NODE_UNREACHABLE


def test_connection_qos1_retained_and_will_payload():
    """connection은 QoS 1·retained, 마지막 메시지 내용은 CONNECTION_BROKEN."""
    bus = Bus()
    core = make_core(bus)
    core.publish_connection('ONLINE')
    topic, msg, qos, retain = bus.sent[-1]
    assert topic.endswith('/connection') and qos == 1 and retain and msg['connectionState'] == 'ONLINE'
    assert json.loads(core.connection_payload('CONNECTION_BROKEN'))['connectionState'] == 'CONNECTION_BROKEN'


def test_settings_parse_and_reject():
    """설정: node 좌표 표·action_map 읽기, 형이 틀리면 ValueError."""
    s = parse_settings({'nodes': {'N1': {'x': 1, 'y': 2}}, 'action_map': {'pick': 'x/pick'}}, 'map')
    assert s.node_table['N1'].map_id == 'map' and s.action_map['pick'] == 'x/pick'
    assert s.action_map['drop'] == 'lift/{loadId}/drop'
    with pytest.raises(ValueError):
        parse_settings({'nodes': {'N1': {'x': 1}}}, 'map')
    with pytest.raises(ValueError):
        parse_settings({'nodes': {'N1': {'x': float('nan'), 'y': 0}}}, 'map')
