"""#514 B1(EA-01, 로봇 실행 설계 §9.1, A 결정 2026-12-01): get_run이 잠금(원인, 번호, 시도한 복구 수,
자동 복구 판정)과 팔의 위치를 알린다.

시험마다 #514 전 코드(55c168b)의 빈틈을 재현한다: get_run에는 active / sort_job_id / run_epoch /
purge_required만 있었고, _estop_latched로는 사용자 비상 정지와 HOME에서 부품을 쥔 경우를 구분하지 못했다.
수신기 시험은 test_stop_recovery의 가짜 실행기를 다시 쓴다. Gazebo·제어기 없음.
"""
from __future__ import annotations

import asyncio

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("action_msgs.msg")
import test_stop_recovery as rec  # noqa: E402  (수신기 가짜)
import test_tcp_v12 as tcp  # noqa: E402  (TCP 서버 가짜)
import test_track_stream_tracker as base  # noqa: E402  (가짜 월드와 팔)

from robot_server_package import sort_manager as SM  # noqa: E402

ros = rec.ros          # rclpy 맥락 fixture

NEW_FIELDS = ["e_stop_latched", "recovery_required", "locked", "lock_id", "lock_cause", "auto_recovery_allowed",
              "recovery_attempts", "in_handover_zone", "holding_part"]


class LockBackend(rec.FakeBackend):
    """정해 둔 recover_home, 팔이 HOME인지 답, 골라 쓰는 시뮬 정답 위치를 가진 수신기용 실행기."""

    def __init__(self, sim=False):
        super().__init__()
        self.recover_error = None
        self.seen_home = True
        if sim:
            self.sim_poses = lambda: {}

    def recover_home(self):
        self.calls.append("recover_home")
        if self.recover_error is not None:
            raise self.recover_error
        self.holding_object = False

    def last_seen_at_home(self):
        return self.seen_home


def managed(backend, tmp_path, feeder=None, discard=True):
    """실행 기록을 남기는 관리 수신기, 실행 시작함. A/B 비우기는 `discard`로 답한다."""
    from std_srvs.srv import Trigger
    events = rec.Records()
    node = SM.SortGoalReceiver(f"/sort_part_test_514_{rec.uuid.uuid4().hex[:8]}", backend,
                               tmp_path / "run.sqlite", feeder, events)
    node._start_timer.cancel()
    node._home_checked = True
    node._discard_vision_detections = lambda reason: (discard, "ok" if discard else "refused")
    assert node._start_run(None, Trigger.Response()).message == "RUN_STARTED"
    return node, events


def get_run(node):
    """노드의 get_run 콜백을 부른다."""
    from eyetoarm_interfaces.srv import GetSortRun
    return node._get_run(GetSortRun.Request(), GetSortRun.Response())


def lock_of(node):
    """get_run에서 (locked, lock_id, lock_cause, recovery_attempts, auto_recovery_allowed)."""
    r = get_run(node)
    return r.locked, r.lock_id, r.lock_cause, r.recovery_attempts, r.auto_recovery_allowed


def call(node, name):
    """노드의 Trigger 콜백(e_stop, stop_run, start_run, recover)을 부른다."""
    from std_srvs.srv import Trigger
    return getattr(node, f"_{name}")(None, Trigger.Response())


def fail_goal(node, backend, reason, holding):
    """`reason`으로 실패하는 목표 하나를 돌린다. holding_object는 주어진 값으로 남긴다."""
    def plan(*_):
        backend.holding_object = holding
        raise SM.SortFailure(reason)
    backend.plan = plan
    return node._execute(rec.FakeHandle(rec.managed_request(node)))


# ---------------------------------------------------------------- 인터페이스

def test_get_sort_run_keeps_the_four_fields_first_and_adds_nine():
    """GetSortRun 응답: 옛 4필드가 먼저(옛 호출자는 그대로 동작), 그 뒤 §9.1의 9필드."""
    from eyetoarm_interfaces.srv import GetSortRun
    fields = GetSortRun.Response.get_fields_and_field_types()
    assert list(fields) == ["active", "sort_job_id", "run_epoch", "purge_required"] + NEW_FIELDS
    assert (fields["lock_id"], fields["recovery_attempts"], fields["lock_cause"]) == ("int64", "int32", "string")


# ---------------------------------------------------------------- 원인, 번호, 시도

def test_user_e_stop_and_holding_at_home_are_told_apart(ros, tmp_path):
    """둘 다 _estop_latched를 켜지만 get_run은 원인을 구분한다: USER_E_STOP 대 HOLDING_AT_HOME."""
    user, _ = managed(LockBackend(), tmp_path / "a")
    held_backend = LockBackend()
    held, _ = managed(held_backend, tmp_path / "b")
    try:
        call(user, "e_stop_run")
        held_backend.holding_object = True
        assert call(held, "stop_run").message == "HOLDING_OBJECT_AT_HOME: E_STOP_LATCHED_USE_RECOVER"
        a, b = get_run(user), get_run(held)
        assert a.e_stop_latched and b.e_stop_latched and a.locked and b.locked
        assert (a.lock_cause, b.lock_cause) == ("USER_E_STOP", "HOLDING_AT_HOME")
        assert b.holding_part and not a.holding_part
    finally:
        user.destroy_node()
        held.destroy_node()


def test_lock_id_is_new_for_each_lock_and_zero_without_one(ros, tmp_path):
    """잠금 없음: lock_id 0, 원인은 빈 문자열. 새 잠금마다 다음 번호를 받고, 잠금이 끝나면(비상 정지 뒤 다시
    시작) 번호는 0으로 돌아간다."""
    node, events = managed(LockBackend(), tmp_path)
    try:
        assert lock_of(node) == (False, 0, "", 0, False)
        call(node, "e_stop_run")
        assert lock_of(node)[:3] == (True, 1, "USER_E_STOP")
        assert call(node, "start_run").message == "RUN_RESUMED"
        assert lock_of(node) == (False, 0, "", 0, False)
        call(node, "e_stop_run")
        assert lock_of(node)[:3] == (True, 2, "USER_E_STOP")
        assert [(r["lock_id"], r["change"]) for r in events.rows if r["event"] == "lock_noted"] == [
            (1, "new"), (2, "new")]
    finally:
        node.destroy_node()


def test_recovery_failed_keeps_the_cause_and_counts_the_attempt(ros, tmp_path):
    """A 결정 2026-12-01: RECOVERY_FAILED는 잠금의 원인과 번호를 그대로 두고 recovery_attempts +1."""
    backend = LockBackend()
    node, _ = managed(backend, tmp_path)
    try:
        call(node, "e_stop_run")
        backend.recover_error = SM.SortFailure("HOME_TIMEOUT")
        assert call(node, "recover_run").message.startswith("RECOVERY_FAILED")
        r = get_run(node)
        assert (r.lock_id, r.lock_cause, r.recovery_attempts, r.recovery_required) == (1, "USER_E_STOP", 1, True)
        call(node, "recover_run")
        assert get_run(node).recovery_attempts == 2
    finally:
        node.destroy_node()


def test_part_still_in_gripper_after_recover_becomes_gripper_jammed(ros, tmp_path):
    """~/recover에서 #503 PART_STILL_IN_GRIPPER: 같은 잠금, 시도 +1, 원인 GRIPPER_JAMMED(사용자 전용)."""
    backend = LockBackend(sim=True)
    node, _ = managed(backend, tmp_path)
    try:
        backend.holding_object = True
        call(node, "stop_run")
        assert lock_of(node) == (True, 1, "HOLDING_AT_HOME", 0, True)
        backend.recover_error = SM.SortFailure("PART_STILL_IN_GRIPPER")
        call(node, "recover_run")
        assert lock_of(node) == (True, 1, "GRIPPER_JAMMED", 1, False)
    finally:
        node.destroy_node()


@pytest.mark.parametrize("reason, cause", [("PART_STUCK_IN_GRIPPER", "GRIPPER_JAMMED"),
                                           ("ARM_TRACKING_ERROR", "HOLDING_AT_HOME")])
def test_failure_while_holding_names_jam_or_holding(ros, tmp_path, reason, cause):
    """#503 나의 실패 뒤 잠금: 손가락에 낀 부품은 GRIPPER_JAMMED, 그 밖에 쥔 부품은
    HOLDING_AT_HOME."""
    backend = LockBackend()
    node, _ = managed(backend, tmp_path)
    try:
        assert fail_goal(node, backend, reason, holding=True).reason == reason
        assert lock_of(node)[:3] == (True, 1, cause)
    finally:
        node.destroy_node()


def test_stop_unconfirmed_goal_and_home_failure_and_purge_failure(ros, tmp_path):
    """목표의 STOP_UNCONFIRMED, stop_run의 HOME_FAILED, 거부된 A/B 비우기의 PURGE_FAILED가 각자 제 원인을
    준다(e_stop_latched가 아니라 recovery_required / purge_required)."""
    backend = LockBackend()
    node, _ = managed(backend, tmp_path / "a")
    try:
        fail_goal(node, backend, "STOP_UNCONFIRMED", holding=False)
        r = get_run(node)
        assert (r.lock_cause, r.recovery_required, r.e_stop_latched, r.locked) == ("STOP_UNCONFIRMED", True, False, True)
    finally:
        node.destroy_node()
    home_backend = LockBackend()
    home, _ = managed(home_backend, tmp_path / "b")
    purge, _ = managed(LockBackend(), tmp_path / "c", discard=False)
    try:
        home_backend.home_error = SM.SortFailure("HOME_TIMEOUT")
        assert call(home, "stop_run").message.startswith("HOME_FAILED")
        assert lock_of(home)[2] == "HOME_FAILED"
        assert call(purge, "stop_run").message.startswith("A_B_DISCARD_FAILED")
        r = get_run(purge)
        assert (r.lock_cause, r.purge_required, r.locked, r.auto_recovery_allowed) == ("PURGE_FAILED", True, True, True)
    finally:
        home.destroy_node()
        purge.destroy_node()


def test_a_later_user_only_event_replaces_an_auto_candidate_cause(ros, tmp_path):
    """같은 잠금, 더 엄격한 원인: HOME에서 부품을 쥐어 잠긴 뒤(자동 후보) 벨트 멈춤이 실패하면
    STOP_UNCONFIRMED가 된다. 그래서 더 나쁜 일 뒤에 잠금이 자동 복구 대상으로 남지 않는다."""
    class BrokenBelt:
        """실행이 시작된 뒤 벨트 멈춤이 실패하는 공급기."""
        running = []

        def set_running(self, running):
            if not running and self.running:
                raise RuntimeError("belt service down")
            self.running.append(running)

        def tick(self, spawn_enabled=True):
            return None

    backend = LockBackend(sim=True)
    node, _ = managed(backend, tmp_path, feeder=BrokenBelt())
    try:
        fail_goal(node, backend, "ARM_TRACKING_ERROR", holding=True)
        assert lock_of(node) == (True, 1, "STOP_UNCONFIRMED", 0, False)
    finally:
        node.destroy_node()


# ---------------------------------------------------------------- 자동 복구 판정

@pytest.mark.parametrize("sim, allowed", [(True, True), (False, False)])
def test_holding_at_home_is_auto_only_when_the_release_is_checked(ros, tmp_path, sim, allowed):
    """HOLDING_AT_HOME은 ~/recover가 손이 비었는지 확인할 수 있을 때만 자동 후보다(#503 ③에는 시뮬 정답
    위치가 필요). 그 잠금에서 복구를 한 번이라도 시도했으면 아니다."""
    backend = LockBackend(sim=sim)
    node, _ = managed(backend, tmp_path)
    try:
        backend.holding_object = True
        call(node, "stop_run")
        assert get_run(node).auto_recovery_allowed is allowed
        backend.recover_error = SM.SortFailure("HOME_TIMEOUT")
        call(node, "recover_run")
        assert get_run(node).auto_recovery_allowed is False
    finally:
        node.destroy_node()


def test_user_e_stop_is_never_auto(ros, tmp_path):
    """사용자 비상 정지는 사용자 전용(§5.2): auto_recovery_allowed는 거짓으로 남는다."""
    node, _ = managed(LockBackend(sim=True), tmp_path)
    try:
        call(node, "e_stop_run")
        assert lock_of(node) == (True, 1, "USER_E_STOP", 0, False)
    finally:
        node.destroy_node()


# ---------------------------------------------------------------- 팔 위치와 쥔 부품

def test_handover_zone_is_false_only_when_idle_at_home(ros, tmp_path):
    """in_handover_zone(가안): 진행 중인 목표가 없고 팔이 마지막으로 HOME에서 보였으면 거짓. HOME에서 벗어났을
    때, 목표가 실행 잠금을 잡고 있을 때, 판단할 방법이 없을 때는 참."""
    backend = LockBackend()
    node, _ = managed(backend, tmp_path / "a")
    bare, _ = managed(rec.FakeBackend(), tmp_path / "b")
    try:
        assert get_run(node).in_handover_zone is False
        backend.seen_home = False
        assert get_run(node).in_handover_zone is True
        backend.seen_home = True
        node._execution_lock.acquire()
        try:
            assert get_run(node).in_handover_zone is True
        finally:
            node._execution_lock.release()
        assert get_run(bare).in_handover_zone is True
    finally:
        node.destroy_node()
        bare.destroy_node()


def test_executor_last_seen_at_home(monkeypatch):
    """실행기: last_seen_at_home은 마지막 관절값만 읽는다. HOME 전과, 미뤄 둔 HOME 이동이 아직 돌 수 있을
    때는 거짓, move_home 뒤에는 참."""
    ex, _ = base.make(base.NEW, monkeypatch=monkeypatch)
    assert ex.last_seen_at_home() is False
    ex.move_home()
    assert np.allclose(ex.arm.q, base.NEW.HOME_JOINTS) and ex.last_seen_at_home() is True
    ex._deferred_arm = object()
    assert ex.last_seen_at_home() is False


# ---------------------------------------------------------------- TCP 서버가 e_stop_latched를 읽음

def test_tcp_run_locked_for_a_part_held_at_home(ros, tmp_path):
    """HOME에서 부품을 쥐면 C에서만 잠긴다(TCP는 E_STOP을 보내지 않음). 이제 C의 get_run이 e_stop_latched를
    알리므로 TCP 서버는 RECOVERY_REQUIRED를 보이고 STOP/RECOVER를 내놓으며 RUN_LOCKED를 알린다(#514 전에는
    잠금을 몰라 START를 내놓았고, C가 그것을 거부했다)."""
    backend = LockBackend()
    node, _ = managed(backend, tmp_path)
    backend.holding_object = True
    call(node, "stop_run")

    class CRun(tcp.FakeRunControl):
        """GET_RUN이 진짜 C 응답인 TCP 실행 제어."""

        def call(self, action, timeout_s=8.0):
            if action == "GET_RUN":
                return get_run(node)
            return super().call(action, timeout_s)

    async def body(server, run, connect):
        a = await connect()
        snapshot = await tcp.snapshot_of(a)
        assert (snapshot["run_state"], snapshot["allowed"]) == ("RECOVERY_REQUIRED", ["STOP", "RECOVER"])
        await a.send({"version": "1.2", "type": "GET_STATUS"})
        assert "RUN_LOCKED" in (await a.recv())["not_ready_reasons"]

    try:
        asyncio.run(tcp.with_server(body, tmp_path, CRun()))
    finally:
        node.destroy_node()
