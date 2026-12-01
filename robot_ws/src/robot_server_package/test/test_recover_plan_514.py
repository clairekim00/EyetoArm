"""#514 B3(EA-02, 로봇 실행 설계 §9.2 D3·D4, A 결정 2026-12-01): ~/recover_run(잠금 하나에 대한 복구, 누가
시작했는지 받음)과 ~/set_sort_plan(부품 종류별 PLACE / HOLD, 진행 중인 목표 뒤 적용).

시험마다 #514 전 코드(55c168b)의 빈틈을 재현한다: ~/recover(Trigger, 잠금·시작한 쪽·기록 없음)뿐이었고
부품 종류 하나를 멈출 방법이 없었다. 서비스·거부 사유 이름은 임시(E 제안, 12/2 회의). 수신기 가짜는
test_run_lock_514 / test_stop_recovery에서 가져온다. Gazebo 없음.
"""
from __future__ import annotations

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("action_msgs.msg")
import test_run_lock_514 as lk  # noqa: E402  (잠금 실행기, 관리 수신기, get_run)
import test_stop_recovery as rec  # noqa: E402  (목표 가짜)

from robot_server_package import sort_manager as SM  # noqa: E402

ros = rec.ros          # rclpy 맥락 fixture


def recover_run(node, lock_id, initiator="USER", switch=False):
    """~/recover_run 콜백을 부른다."""
    from eyetoarm_interfaces.srv import RecoverRun
    request = RecoverRun.Request(lock_id=lock_id, initiator=initiator, auto_recovery_switch=switch)
    return node._recover_run_with_initiator(request, RecoverRun.Response())


def set_plan(node, *entries, initiator="AGENT"):
    """(part_class, action, 세대) 항목으로 ~/set_sort_plan 콜백을 부른다."""
    from eyetoarm_interfaces.msg import SortPlanEntry
    from eyetoarm_interfaces.srv import SetSortPlan
    request = SetSortPlan.Request(initiator=initiator, entries=[
        SortPlanEntry(part_class=c, action=a, place_table_generation=g) for c, a, g in entries])
    return node._set_sort_plan(request, SetSortPlan.Response())


def goal(node, part_class):
    """`part_class`의 관리 목표 하나를 돌리고 결과를 돌려준다."""
    request = rec.managed_request(node)
    request.part_class = request.place_bin = part_class
    return node._execute(rec.FakeHandle(request))


# ---------------------------------------------------------------- ~/recover_run 서비스

def test_recover_run_and_set_sort_plan_services_exist(ros, tmp_path):
    """관리 수신기는 ~/recover 옆에 ~/recover_run과 ~/set_sort_plan을 둔다."""
    node, _ = lk.managed(lk.LockBackend(), tmp_path)
    try:
        names = {s.srv_name.rsplit("/", 1)[-1] for s in node.services}
        assert {"recover", "recover_run", "set_sort_plan"} <= names
    finally:
        node.destroy_node()


def test_recover_run_refuses_a_changed_lock(ros, tmp_path):
    """lock_id가 지금 잠금이 아님: LOCK_CHANGED, 팔은 움직이지 않고 시도도 세지 않는다."""
    backend = lk.LockBackend()
    node, _ = lk.managed(backend, tmp_path)
    try:
        lk.call(node, "e_stop_run")
        reply = recover_run(node, lock_id=7)
        assert (reply.accepted, reply.reason) == (False, "LOCK_CHANGED")
        assert "recover_home" not in backend.calls and lk.get_run(node).recovery_attempts == 0
        reply = recover_run(node, lock_id=1)
        assert (reply.accepted, reply.reason) == (True, "OBJECT_RELEASED_HOME_REACHED_DATA_DISCARDED")
        assert not lk.get_run(node).locked
    finally:
        node.destroy_node()


def test_agent_recovery_needs_auto_recovery_allowed(ros, tmp_path):
    """사용자 전용 잠금(USER_E_STOP)에 AGENT: AUTO_RECOVERY_NOT_ALLOWED이고 기록됨. USER는 복구할 수 있다."""
    backend = lk.LockBackend(sim=True)
    node, events = lk.managed(backend, tmp_path)
    try:
        lk.call(node, "e_stop_run")
        reply = recover_run(node, 1, "AGENT", switch=True)
        assert (reply.accepted, reply.reason) == (False, "AUTO_RECOVERY_NOT_ALLOWED")
        assert "recover_home" not in backend.calls
        refused = next(r for r in events.rows if r["event"] == "recovery_refused")
        assert (refused["lock_cause"], refused["initiator"], refused["auto_recovery_switch"]) == (
            "USER_E_STOP", "AGENT", True)
        assert recover_run(node, 1, "USER").accepted
    finally:
        node.destroy_node()


def test_agent_recovers_an_allowed_lock_once(ros, tmp_path):
    """HOLDING_AT_HOME(자동 후보, 시도 0)에 AGENT는 ~/recover 경로를 탄다. 그 시도가 실패한 뒤에는 같은
    잠금이 더는 자동 복구 대상이 아니다."""
    backend = lk.LockBackend(sim=True)
    node, _ = lk.managed(backend, tmp_path)
    try:
        backend.holding_object = True
        lk.call(node, "stop_run")
        backend.recover_error = SM.SortFailure("HOME_TIMEOUT")
        reply = recover_run(node, 1, "AGENT", switch=True)
        assert (reply.accepted, reply.reason.split(":")[0]) == (False, "RECOVERY_FAILED")
        assert backend.calls.count("recover_home") == 1
        assert recover_run(node, 1, "AGENT", switch=True).reason == "AUTO_RECOVERY_NOT_ALLOWED"
        assert backend.calls.count("recover_home") == 1
    finally:
        node.destroy_node()


def test_each_recovery_is_recorded_with_the_section_5_2_fields(ros, tmp_path):
    """시작한 복구는 모두 기록된다: 잠금 원인과 번호, 시작한 쪽, 시도 번호, 스위치 상태, 결과(시각은 기록이
    붙임). ~/recover(Trigger)는 스위치 없는 USER로 기록된다."""
    from std_srvs.srv import Trigger
    backend = lk.LockBackend(sim=True)
    node, events = lk.managed(backend, tmp_path)
    try:
        backend.holding_object = True
        lk.call(node, "stop_run")
        backend.recover_error = SM.SortFailure("HOME_TIMEOUT")
        recover_run(node, 1, "AGENT", switch=True)
        backend.recover_error = None
        assert node._recover_run(None, Trigger.Response()).success
        rows = [r for r in events.rows if r["event"] == "recovery"]
        assert [(r["lock_id"], r["lock_cause"], r["initiator"], r["attempt"], r["auto_recovery_switch"],
                 r["success"]) for r in rows] == [
            (1, "HOLDING_AT_HOME", "AGENT", 1, True, False), (1, "HOLDING_AT_HOME", "USER", 2, None, True)]
        assert rows[0]["result"].startswith("RECOVERY_FAILED") and rows[1]["result"].startswith("OBJECT_RELEASED")
    finally:
        node.destroy_node()


def test_recover_run_rejects_an_unknown_initiator(ros, tmp_path):
    """initiator가 USER / AGENT가 아님: INVALID_INITIATOR(임시 이름), 아무것도 돌지 않는다."""
    backend = lk.LockBackend()
    node, _ = lk.managed(backend, tmp_path)
    try:
        lk.call(node, "e_stop_run")
        assert recover_run(node, 1, "ROBOT").reason == "INVALID_INITIATOR"
        assert "recover_home" not in backend.calls
    finally:
        node.destroy_node()


# ---------------------------------------------------------------- ~/set_sort_plan 서비스

def test_hold_class_goals_fail_and_place_resumes(ros, tmp_path):
    """BOLT_A를 HOLD: 새 BOLT_A 목표는 팔을 움직이지 않고 PART_CLASS_ON_HOLD로 실패하고, BOLT_B는 계속된다.
    다시 PLACE하면 BOLT_A가 돈다."""
    backend = lk.LockBackend()
    node, events = lk.managed(backend, tmp_path)
    try:
        reply = set_plan(node, ("BOLT_A", "HOLD", 3), ("BOLT_B", "PLACE", 5))
        assert (reply.accepted, reply.reason) == (True, "SORT_PLAN_APPLIED")
        result = goal(node, "BOLT_A")
        assert (result.status, result.reason) == ("FAILED", "PART_CLASS_ON_HOLD")
        assert "execute" not in backend.calls
        assert goal(node, "BOLT_B").status == "SUCCEEDED"
        set_plan(node, ("BOLT_A", "PLACE", 4))
        assert goal(node, "BOLT_A").status == "SUCCEEDED"
        applied = [r["plan"] for r in events.rows if r["event"] == "sort_plan_applied"]
        assert applied[-1]["BOLT_A"] == {"action": "PLACE", "place_table_generation": 4}
    finally:
        node.destroy_node()


def test_plan_sent_during_a_goal_applies_after_that_goal(ros, tmp_path):
    """BOLT_A 목표가 도는 중에 HOLD를 보냄: 응답 SORT_PLAN_PENDING_CURRENT_PART, 그 목표는 그대로 끝나고
    다음 BOLT_A 목표는 PART_CLASS_ON_HOLD로 실패한다."""
    backend = lk.LockBackend()
    node, _ = lk.managed(backend, tmp_path)
    try:
        replies = []

        def plan(*_):
            replies.append(set_plan(node, ("BOLT_A", "HOLD", 1)))
            assert not node._class_on_hold("BOLT_A")          # 아직 아님: 이 부품은 아직 손에 있음
            return 5
        backend.plan = plan
        assert goal(node, "BOLT_A").status == "SUCCEEDED"
        assert (replies[0].accepted, replies[0].reason) == (True, "SORT_PLAN_PENDING_CURRENT_PART")
        backend.plan = None
        assert goal(node, "BOLT_A").reason == "PART_CLASS_ON_HOLD"
    finally:
        node.destroy_node()


@pytest.mark.parametrize("entries, initiator, reason", [
    ([("BOLT_C", "HOLD", 1)], "AGENT", "UNKNOWN_PART_CLASS: BOLT_C"),
    ([("BOLT_A", "PASS_THROUGH", 1)], "AGENT", "UNKNOWN_ACTION: PASS_THROUGH"),
    ([("BOLT_A", "HOLD", -1)], "AGENT", "NEGATIVE_GENERATION: BOLT_A"),
    ([("BOLT_A", "HOLD", 1), ("BOLT_A", "PLACE", 2)], "AGENT", "DUPLICATE_PART_CLASS: BOLT_A"),
    ([], "AGENT", "EMPTY_PLAN"),
    ([("BOLT_A", "HOLD", 1)], "ROBOT", "INVALID_INITIATOR"),
])
def test_invalid_plan_is_refused_whole(ros, tmp_path, entries, initiator, reason):
    """항목 하나가 틀리면 요청 전체를 거부한다(이름은 임시). 어느 종류도 바뀌지 않는다. PASS_THROUGH는 계획
    동작이 아니다(흘려보낸 볼트가 너트 상자로 감, §9.2)."""
    node, _ = lk.managed(lk.LockBackend(), tmp_path)
    try:
        good = [("BOLT_B", "HOLD", 1)] if entries else []
        reply = set_plan(node, *good, *entries, initiator=initiator)
        assert (reply.accepted, reply.reason) == (False, reason)
        assert not node._class_on_hold("BOLT_B") and not node._class_on_hold("BOLT_A")
    finally:
        node.destroy_node()


# ---------------------------------------------------------------- r1: A/B 비우기만 남은 잠금

def purge_lock(tmp_path):
    """~/stop_run이 HOME에는 왔지만 A/B 비우기가 실패한 수신기(PURGE_FAILED, 비상 정지 잠금 없음)."""
    backend = lk.LockBackend()
    node, events = lk.managed(backend, tmp_path, discard=False)
    assert lk.call(node, "stop_run").message.startswith("A_B_DISCARD_FAILED")
    assert lk.lock_of(node) == (True, 1, "PURGE_FAILED", 0, True)
    return node, backend, events


def test_purge_only_lock_is_recovered_by_the_agent_without_moving_the_arm(ros, tmp_path):
    """r1 결함 1: PURGE_FAILED만(자동 허용): AGENT ~/recover_run이 A/B 비우기만 다시 하고(팔 호출 없음)
    잠금이 끝나며 시도가 기록된다(전에는 E_STOP_REQUIRED, 잠금 유지)."""
    node, backend, events = purge_lock(tmp_path)
    try:
        arm_calls = list(backend.calls)
        node._discard_vision_detections = lambda reason: (True, "ok")
        reply = recover_run(node, 1, "AGENT", switch=True)
        assert (reply.accepted, reply.reason) == (True, "A_B_DATA_DISCARDED")
        assert backend.calls == arm_calls
        r = lk.get_run(node)
        assert (r.locked, r.lock_id, r.purge_required, r.sort_job_id) == (False, 0, False, "")
        row = next(r for r in events.rows if r["event"] == "recovery")
        assert (row["lock_cause"], row["initiator"], row["attempt"], row["success"]) == (
            "PURGE_FAILED", "AGENT", 1, True)
    finally:
        node.destroy_node()


def test_failed_purge_retry_counts_and_keeps_the_cause(ros, tmp_path):
    """r1: 비우기가 또 실패: 같은 잠금·원인, 시도 +1, 더는 자동 아님. 사용자는 그래도 ~/recover(Trigger)로
    다시 시도할 수 있다."""
    from std_srvs.srv import Trigger
    node, backend, _ = purge_lock(tmp_path)
    try:
        reply = recover_run(node, 1, "AGENT", switch=True)
        assert (reply.accepted, reply.reason) == (False, "A_B_DISCARD_FAILED: refused")
        assert lk.lock_of(node) == (True, 1, "PURGE_FAILED", 1, False)
        node._discard_vision_detections = lambda reason: (True, "ok")
        assert node._recover_run(None, Trigger.Response()).message == "A_B_DATA_DISCARDED"
        assert not lk.get_run(node).locked
    finally:
        node.destroy_node()


def test_robot_recovery_lock_without_latch_still_needs_the_e_stop(ros, tmp_path):
    """r1은 나머지를 그대로 둔다: 목표의 STOP_UNCONFIRMED(recovery_required, 비상 정지 잠금 없음)는 여전히
    E_STOP_REQUIRED이고 시도를 세지 않는다."""
    backend = lk.LockBackend()
    node, _ = lk.managed(backend, tmp_path)
    try:
        lk.fail_goal(node, backend, "STOP_UNCONFIRMED", holding=False)
        assert recover_run(node, 1, "USER").reason == "E_STOP_REQUIRED"
        assert lk.lock_of(node)[:4] == (True, 1, "STOP_UNCONFIRMED", 0)
    finally:
        node.destroy_node()
