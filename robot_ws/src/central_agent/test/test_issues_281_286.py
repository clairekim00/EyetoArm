"""담당자 A 코드 검토(PR #273) 이슈 #281~#286 회귀 시험 — 이슈에 적힌 재현 절차 그대로.

모두 「E를 다시 켠 직후」 또는 복구·저장 경로에서 노드가 죽거나 교대 구역 잠금을 잘못 푸는 것.
"""

import json
import os

import pytest

from central_agent import planner, recovery, tasks
from central_agent.config import load_config
from central_agent.core import AgentCore
from central_agent.eventlog import EventLog
from central_agent.model import AgentMode, Holder, PalletState as P, TaskKind, TaskState as T
from central_agent.persistence import Store
from central_agent.planner import D
from central_agent.registry import build_world
from test_fakes import CONFIG_DIR, SEC, Loop

ZONE = 'HZ_CELL_1'


def fresh_core(store=None, log=None):
    cfg = load_config(CONFIG_DIR)
    return AgentCore(cfg, build_world(cfg), log, store)


def kinds(decisions, kind, value=None):
    return [d for d in decisions if d.kind == kind and (value is None or d.value == value)]


def _robot_ok(core, now_ns, node=''):
    v = core.world.amrs['amr_1']
    v.connection, v.localized, v.last_seen_ns, v.last_node_id = 'ONLINE', True, now_ns, node


def _failed_task(w, reason, attempts=1):
    t = tasks.new_task(w, TaskKind.MOVE_PALLET, 3, 0, pallet_id='P3', from_slot='STORE_1',
                       to_slot='SHIP_2', target_state=P.EMPTY_READY)
    t.robot, t.state, t.fail_reason, t.attempts = 'amr_1', T.FAILED, reason, attempts
    return t


# ---- #281 상태 파일의 로봇이 설정에 없으면 노드가 종료됨 ----

def test_issue_281_task_robot_not_in_config_starts_fresh(tmp_path):
    loop = Loop()
    loop.cmd('START')
    loop.cmd('SET_MAX_COUNT', part_class='NUT', max_count=8)
    loop.run(60, until=lambda lp: any(t.to_slot.startswith('SHIP') and t.state == T.RUNNING
                                      for t in lp.world.tasks.values()))
    data = loop.core.state_snapshot()
    running = [d for d in data['tasks'] if d['state'] == T.RUNNING]
    assert running
    running[0]['robot'] = 'amr_9'                                  # 설정에 없는 로봇
    store = Store(tmp_path / 'state.json')
    store.write(data)
    core = fresh_core(Store(tmp_path / 'state.json'))
    note = core.restore(loop.t * SEC)                              # KeyError가 나지 않아야 함
    assert '복원 안 함' in note and 'amr_9' in note
    assert core.world.agent.mode == AgentMode.OFF and not core.world.tasks
    assert any(x.name.startswith('state.json.bad-') for x in tmp_path.iterdir())
    core.tick((loop.t + 1) * SEC, 0.0)                             # 이어서 돌아도 됨


def test_issue_281_lock_holder_not_in_config_starts_fresh():
    core = fresh_core()
    lk = core.world.zone_locks[ZONE]
    lk.holder, lk.holder_serial = Holder.AMR, 'amr_9'
    again = fresh_core()
    assert '복원 안 함' in again.restore_from(core.state_snapshot(), SEC)


# ---- #282 같은 tick에 실패가 여러 건이면 자동 복구 상한을 넘김 ----

def test_issue_282_one_tick_does_not_exceed_run_limit():
    core = fresh_core()
    w, now = core.world, 10 * SEC
    w.agent.mode, w.agent.auto_recovery, w.agent.auto_recovery_used = AgentMode.RUNNING, True, 2
    assert core.params.auto_recovery_limit == 3
    _robot_ok(core, now)
    a, b = _failed_task(w, 'NODE_UNREACHABLE'), _failed_task(w, 'NODE_UNREACHABLE')
    out = planner.decide(w, now, core.params)
    assert [d.task_id for d in kinds(out, D.AUTO_RETRY)] == [a.task_id]
    assert [(d.task_id, d.note) for d in kinds(out, D.BLOCK_TASK)] == [
        (b.task_id, recovery.USER_LIMIT)]
    planner.apply(w, out, now, core.params)
    assert w.agent.auto_recovery_used == 3


def test_issue_282_task_retry_and_arm_recovery_share_the_last_slot():
    core = fresh_core()
    w, now = core.world, 10 * SEC
    w.agent.mode, w.agent.auto_recovery, w.agent.auto_recovery_used = AgentMode.RUNNING, True, 2
    _robot_ok(core, now)
    _failed_task(w, 'NODE_UNREACHABLE')
    arm = w.arm
    arm.last_seen_ns, arm.locked, arm.auto_recovery_allowed, arm.lock_id = now, True, True, 4
    out = planner.decide(w, now, core.params)
    assert len(kinds(out, D.AUTO_RETRY)) + len(kinds(out, D.RECOVER_ARM)) == 1


# ---- #283 다시 켠 직후 로봇 위치를 받기 전에 로봇의 잠금을 풂 ----

def _amr_holds_zone_with_blocked_task():
    core = fresh_core()
    w = core.world
    lk = w.zone_locks[ZONE]
    lk.holder, lk.holder_serial, lk.lease_until_ns = Holder.AMR, 'amr_1', 10**18
    t = _failed_task(w, 'ACTION_FAILED', attempts=2)
    t.state, t.zone_id, t.to_slot = T.BLOCKED, ZONE, 'CELL_1'
    core.world.amrs['amr_1'].last_node_id = 'CELL_1'        # 구역 안에 멈춤
    w.agent.mode = AgentMode.RUNNING
    return core


def test_issue_283_restart_keeps_amr_lock_until_robot_position_known():
    old = _amr_holds_zone_with_blocked_task()
    core = fresh_core()
    core.restore_from(old.state_snapshot(), 600 * SEC)            # 로봇 state는 아직 안 받음
    assert core.world.agent.mode == AgentMode.PAUSED
    out = planner.decide(core.world, 601 * SEC, core.params)
    assert not kinds(out, D.RELEASE_LOCK, 'AMR_DONE')
    # 위치를 받아 구역 밖이면 그때 푼다
    _robot_ok(core, 602 * SEC, node='STORE_1')
    out = planner.decide(core.world, 602 * SEC, core.params)
    assert kinds(out, D.RELEASE_LOCK, 'AMR_DONE')


def test_issue_283_running_unknown_robot_node_is_not_outside():
    core = _amr_holds_zone_with_blocked_task()
    w = core.world
    w.agent.mode = AgentMode.RUNNING
    w.arm.last_seen_ns = 10 * SEC
    _robot_ok(core, 10 * SEC, node='')
    out = planner.decide(w, 10 * SEC, core.params)
    assert not kinds(out, D.RELEASE_LOCK, 'AMR_DONE')


# ---- #284 use_sim_time에서 다시 켜면 진행 중 운반을 CONNECTION_LOST로 실패 ----

def test_issue_284_restore_waits_for_sim_clock(tmp_path):
    rclpy = pytest.importorskip('rclpy')
    from rclpy.parameter import Parameter
    from rosgraph_msgs.msg import Clock
    from central_agent import agent_node

    loop = Loop()
    loop.cmd('START')
    loop.cmd('SET_MAX_COUNT', part_class='NUT', max_count=8)
    loop.run(60, until=lambda lp: any(t.to_slot.startswith('SHIP') and t.state == T.RUNNING
                                      for t in lp.world.tasks.values()))
    state = tmp_path / 'state.json'
    Store(state).write(loop.core.state_snapshot())
    os.environ['ROS_DOMAIN_ID'] = str(100 + os.getpid() % 100)     # 다른 /clock과 안 섞이게
    rclpy.init(args=['--ros-args', '-p', f'config_dir:={CONFIG_DIR}', '-p', f'state_file:={state}', '-p', f'event_log_dir:={tmp_path}',
                     '-p', 'use_sim_time:=true'])
    node = clock_node = None
    try:
        node = agent_node.CentralAgentNode()
        assert node.core.world.agent.mode == AgentMode.OFF          # /clock 전에는 복원 안 함
        clock_node = rclpy.create_node('fake_clock')
        pub = clock_node.create_publisher(Clock, '/clock', 10)
        for _ in range(200):
            msg = Clock()
            msg.clock.sec = 600
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.core.world.agent.mode != AgentMode.OFF:
                break
        assert node.core.world.agent.mode == AgentMode.PAUSED
        assert node.core._boot_ns >= 600 * SEC                       # 0이 아님
        assert node.core.world.amrs['amr_1'].last_seen_ns >= 600 * SEC
    finally:
        for n in (node, clock_node):
            if n is not None:
                n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


# ---- #285 상태 파일·사건 기록 쓰기 오류에 노드가 종료됨 ----

@pytest.mark.skipif(os.geteuid() == 0, reason='root는 쓰기 금지 폴더에도 씀')
def test_issue_285_unwritable_state_dir_does_not_stop_agent(tmp_path):
    ro = tmp_path / 'ro'
    ro.mkdir()
    ro.chmod(0o500)
    try:
        core = fresh_core(Store(ro / 'state.json'))
        core.tick(SEC, 0.0)                                         # PermissionError가 나지 않음
        reply = core.on_command({'request_id': 'r', 'command': 'START'}, SEC, 0.0)
        assert reply['accepted']
        assert core.store.error                                     # 실패는 남아 있음
        assert core.status(2 * SEC, 0)['mode'] == AgentMode.RUNNING
    finally:
        ro.chmod(0o700)
    core.tick(3 * SEC, 0.0)                                         # 다시 쓸 수 있으면 회복
    assert core.store.error == '' and json.loads((ro / 'state.json').read_text())


def test_issue_285_event_log_write_error_does_not_stop_agent():
    def full(_line):
        raise OSError(28, 'No space left on device')
    log = EventLog(sink=full)
    core = fresh_core(log=log)
    core.on_command({'request_id': 'r', 'command': 'START'}, SEC, 0.0)
    core.tick(SEC, 0.0)
    assert log.error and 'No space' in log.error


# ---- #286 다시 켠 직후 분류 팔 사본이 오래된 채 팔의 잠금을 LEASE_EXPIRED로 풂 ----

def test_issue_286_restart_keeps_arm_lock_until_fresh_get_run():
    old = fresh_core()
    lk = old.world.zone_locks[ZONE]
    lk.holder, lk.lease_until_ns = Holder.ARM, 100 * SEC
    old.world.agent.mode = AgentMode.RUNNING
    core = fresh_core()
    core.restore_from(old.state_snapshot(), 600 * SEC)             # 꺼진 동안 임대 만료
    out = planner.decide(core.world, 601 * SEC, core.params)       # get_run 응답 전 첫 tick
    assert not kinds(out, D.RELEASE_LOCK, 'LEASE_EXPIRED')
    # 새 사본이 팔이 구역 밖·빈손이라고 하면 그때 푼다
    core.world.arm.last_seen_ns = 602 * SEC
    out = planner.decide(core.world, 602 * SEC, core.params)
    assert kinds(out, D.RELEASE_LOCK, 'LEASE_EXPIRED')


def test_issue_286_stopping_with_stale_arm_keeps_arm_lock():
    core = fresh_core()
    w = core.world
    lk = w.zone_locks[ZONE]
    lk.holder, lk.lease_until_ns = Holder.ARM, SEC
    w.agent.mode = AgentMode.STOPPING
    out = planner.decide(w, 600 * SEC, core.params)
    assert not kinds(out, D.RELEASE_LOCK, 'LEASE_EXPIRED')
