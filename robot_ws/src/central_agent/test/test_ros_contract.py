"""A(C 실행 관리자)가 내는 ROS 메시지가 E 사본까지 제대로 오는지 (EA-01 `get_run`, EA-03 `BinCount`).

실제 rclpy 통신으로 확인한다. ROS 환경(rclpy·eyetoarm_interfaces)이 없으면 건너뛴다.
A가 `.srv`·`.msg`를 바꾸면 여기서 먼저 걸린다.
"""

import time
from pathlib import Path

import pytest

rclpy = pytest.importorskip('rclpy')
interfaces = pytest.importorskip('eyetoarm_interfaces.msg')
srv = pytest.importorskip('eyetoarm_interfaces.srv')

from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from central_agent.agent_node import ros_to_dict
from central_agent.config import load_config
from central_agent.core import GET_RUN_FIELDS, AgentCore
from central_agent.registry import build_world

CONFIG_DIR = Path(__file__).resolve().parent.parent / 'config'
SEC = 1_000_000_000


@pytest.fixture
def core():
    cfg = load_config(CONFIG_DIR)
    return AgentCore(cfg, build_world(cfg)), cfg


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def test_ea01_get_run_response_fields_match_what_e_reads(core):
    c, _ = core
    r = srv.GetSortRun.Response()
    assert set(r.get_fields_and_field_types()) == set(GET_RUN_FIELDS)    # 빠지거나 남는 필드 없음
    r.sort_job_id, r.run_epoch, r.e_stop_latched, r.locked = 'J1', 3, True, True
    r.lock_id, r.lock_cause, r.auto_recovery_allowed = 7, 'HOLDING_AT_HOME', True
    r.in_handover_zone, r.holding_part, r.recovery_attempts = True, True, 1
    c.on_get_run(ros_to_dict(r), SEC)
    a = c.world.arm
    assert (a.sort_job_id, a.run_epoch, a.lock_id, a.lock_cause) == ('J1', 3, 7, 'HOLDING_AT_HOME')
    assert (a.e_stop_latched, a.locked, a.auto_recovery_allowed, a.holding_part,
            a.in_handover_zone, a.recovery_attempts) == (True, True, True, True, True, 1)


def test_ea03_bin_count_over_ros_reaches_registry_with_dedup_and_generation_check(core):
    c, cfg = core
    r = cfg.agent['ros']
    qos = QoSProfile(depth=int(r['bin_count_depth']), reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)        # A 발행자와 같은 QoS
    pub_node, sub_node = Node('ea03_pub'), Node('ea03_sub')
    results = []
    sub_node.create_subscription(
        interfaces.BinCount, r['bin_count_topic'],
        lambda m: results.append(c.on_bin_count(ros_to_dict(m), SEC)), qos)
    pub = pub_node.create_publisher(interfaces.BinCount, r['bin_count_topic'], qos)
    pc = 'BOLT_A'
    pallet = next(p for p in c.world.pallets.values() if pc in p.bins and p.state == 'ACTIVE')
    b, gen = pallet.bins[pc], c.world.place_table[pc].generation

    def msg(count, seq, generation=gen):
        m = interfaces.BinCount()
        m.bin_id, m.part_class, m.count, m.seq = b.bin_id, pc, count, seq
        m.place_table_generation, m.stamp_ns, m.sort_job_id, m.run_epoch = generation, 5, 'J1', 1
        return m

    ex = SingleThreadedExecutor()
    ex.add_node(pub_node)
    ex.add_node(sub_node)
    try:
        end = time.time() + 5                        # 구독자가 발견된 뒤에 발행(깊이 3 이력에서 안 밀리게)
        while time.time() < end and pub.get_subscription_count() == 0:
            ex.spin_once(timeout_sec=0.1)
        assert pub.get_subscription_count() == 1
        # 한 건씩 처리하며 보냄: 몰아 보내면 구독자 깊이(3)를 넘어 오래된 것이 밀린다(개수는 누적값이라
        # E 동작에는 문제 없음. 시험이 4건 모두를 보려는 것뿐)
        for i, m in enumerate((msg(1, 1), msg(2, 2), msg(2, 2), msg(3, 3, generation=gen + 5)), 1):
            pub.publish(m)
            end = time.time() + 5
            while time.time() < end and len(results) < i:
                ex.spin_once(timeout_sec=0.1)
    finally:
        ex.remove_node(pub_node), ex.remove_node(sub_node)
        pub_node.destroy_node(), sub_node.destroy_node()
    assert len(results) == 4
    assert (b.count, b.count_seq) == (2, 2)          # 중복 seq와 다른 세대는 반영하지 않음
    assert [x.applied for x in results] == [True, True, False, False]
