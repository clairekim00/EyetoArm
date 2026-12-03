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

ZONE = 'HANDOVER'


def fresh_core(store=None, log=None):
    cfg = load_config(CONFIG_DIR)
    return AgentCore(cfg, build_world(cfg), log, store)


def kinds(decisions, kind, value=None):
    return [d for d in decisions if d.kind == kind and (value is None or d.value == value)]


def _robot_ok(core, now_ns, node=''):
    v = core.world.amrs['amr_1']
    v.connection, v.localized, v.last_seen_ns, v.last_node_id = 'ONLINE', True, now_ns, node


def _failed_task(w, reason, attempts=1):
    t = tasks.new_task(w, TaskKind.MOVE_PALLET, 3, 0, pallet_id='P4', from_slot='STORE_1',
                       to_slot='STAGE_BOLT_A', target_state=P.STAGED)
    t.robot, t.state, t.fail_reason, t.attempts = 'amr_1', T.FAILED, reason, attempts
    return t


# ---- #281 상태 파일의 로봇이 설정에 없으면 노드가 종료됨 ----

def test_issue_281_task_robot_not_in_config_starts_fresh(tmp_path):
    loop = Loop()
    loop.cmd('START')
    loop.cmd('SET_MAX_COUNT', part_class='NUT', max_count=8)
    loop.run(60, until=lambda lp: any(t.to_slot == 'DRAIN' and t.state == T.RUNNING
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


