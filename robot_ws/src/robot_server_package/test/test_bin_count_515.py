"""#515(설계 §5.3·§9.3, D5·D13, E 요청 EA-03): BinCount로 내는 상자별 개수.

개수 시험은 순수 BinCounter만 쓴다(ROS 없음). 수신기 시험은 따로 둔 액션 이름에 진짜 SortGoalReceiver를 만들고
가짜 실행기·가짜 발행자를 붙여 콜백을 바로 부른다(Gazebo 없음). 공급기 시험은 Gazebo 생성자를 건너뛰고
정해 둔 자세 스냅샷으로 ``tick``을 돌린다.
"""
from __future__ import annotations

import json
import os
from threading import Barrier, Thread
from types import SimpleNamespace
import uuid

import pytest

from robot_server_package.bin_count import (DEFAULT_BIN_IDS, BinCounter, BinCountError, apply_assignment,
                                            parse_state)


# ---------------------------------------------------------------- 개수(ROS 없음)

def counter_at(tmp_path):
    """시험 폴더 아래 새 파일에 저장하는 개수 객체."""
    return BinCounter(tmp_path / "logs" / "bin_counts.json")


def test_missing_file_starts_from_zero_with_bin_model_names(tmp_path):
    """저장 파일 없음: MISSING 보고, seq 0, 모든 상자가 모델 이름·세대 0·개수 0."""
    counter = counter_at(tmp_path)
    assert counter.load_report.status == "MISSING"
    seq, bins = counter.counts()
    assert seq == 0
    assert bins == {part: (bin_id, 0, 0) for part, bin_id in DEFAULT_BIN_IDS.items()}


def test_each_arrival_adds_one_to_count_and_seq(tmp_path):
    """기록마다 그 상자 개수 +1, 함께 쓰는 seq +1. 다른 상자 개수는 그대로."""
    counter = counter_at(tmp_path)
    first, error = counter.record("BOLT_A", 100, "job", 3)
    assert error is None
    assert (first.bin_id, first.part_class, first.count, first.seq) == ("sort_bin_bolt_a", "BOLT_A", 1, 1)
    assert (first.place_table_generation, first.stamp_ns, first.sort_job_id, first.run_epoch) == (0, 100, "job", 3)
    second, _ = counter.record("BOLT_B", 200, "job", 3)
    third, _ = counter.record("BOLT_A", 300, "job", 3)
    assert (second.count, second.seq) == (1, 2)
    assert (third.count, third.seq) == (2, 3)


def test_restart_restores_count_and_seq_across_epochs(tmp_path):
    """같은 파일로 만든 새 개수 객체(C 다시 켬)는 run_epoch가 바뀌어도 개수와 seq를 이어 간다."""
    counter = counter_at(tmp_path)
    for _ in range(3):
        counter.record("NUT", 1, "job-1", 1)
    counter.record("BOLT_B", 2, "job-1", 1)
    restarted = counter_at(tmp_path)
    assert restarted.load_report.status == "RESTORED"
    record, _ = restarted.record("NUT", 3, "job-2", 2)
    assert (record.count, record.seq, record.run_epoch) == (4, 5, 2)


def test_saved_file_is_written_atomically(tmp_path):
    """바뀔 때마다 파일에 전체 상태가 있고, 폴더에 임시 파일이 남지 않는다."""
    counter = counter_at(tmp_path)
    counter.record("BOLT_A", 1, "job", 1)
    data = json.loads(counter.path.read_text(encoding="utf-8"))
    assert data["seq"] == 1 and data["bins"]["BOLT_A"]["count"] == 1
    assert sorted(p.name for p in counter.path.parent.iterdir()) == ["bin_counts.json"]


@pytest.mark.parametrize("text", [
    "{not json",
    "",
    json.dumps({"format": "eyetoarm.bin_count", "version": 1, "seq": -1, "bins": {}}),
    json.dumps({"format": "eyetoarm.bin_count", "version": 1, "seq": 2,
                "bins": {"BOLT_A": {"bin_id": "a", "place_table_generation": 0, "count": True}}}),
])
def test_broken_file_starts_from_zero_and_is_kept(tmp_path, text):
    """깨진 파일은 CORRUPT로 알리고 새 이름으로 남기며(덮어쓰지 않음) 0부터 센다."""
    path = tmp_path / "bin_counts.json"
    path.write_text(text, encoding="utf-8")
    counter = BinCounter(path)
    assert counter.load_report.status == "CORRUPT" and counter.load_report.detail
    assert counter.load_report.moved_to == tmp_path / "bin_counts.json.corrupt-1"
    assert counter.load_report.moved_to.read_text(encoding="utf-8") == text
    assert counter.counts()[0] == 0
    record, _ = counter.record("BOLT_B", 1, "job", 1)
    assert (record.count, record.seq) == (1, 1)


def test_parse_state_rejects_non_finite_and_bool_counts():
    """파일 안의 NaN과 bool 개수는 올바른 저장 상태가 아니다."""
    bins = {part: {"bin_id": name, "place_table_generation": 0, "count": 0} for part, name in DEFAULT_BIN_IDS.items()}
    good = {"format": "eyetoarm.bin_count", "version": 1, "seq": 4, "bins": bins}
    assert parse_state(json.dumps(good))[0] == 4
    with pytest.raises(ValueError):
        parse_state(json.dumps(good).replace('"seq": 4', '"seq": NaN'))
    bins["NUT"]["count"] = False
    with pytest.raises(ValueError):
        parse_state(json.dumps(good))


def test_assignment_rule_resets_only_on_new_bin_or_generation(tmp_path):
    """설계 §9.3 규칙: 같은 상자·세대는 이어서 세고, 다른 세대나 상자는 0부터."""
    counter = counter_at(tmp_path)
    counter.record("BOLT_A", 1, "job", 1)
    counter.record("BOLT_B", 1, "job", 1)
    assert counter.assign("BOLT_A", "sort_bin_bolt_a", 0) == (False, None)
    assert counter.counts()[1]["BOLT_A"][2] == 1
    reset, error = counter.assign("BOLT_A", "pallet_7_bin", 5)
    assert reset and error is None
    record, _ = counter.record("BOLT_A", 2, "job", 1)
    assert (record.bin_id, record.place_table_generation, record.count, record.seq) == ("pallet_7_bin", 5, 1, 3)
    assert counter.counts()[1]["BOLT_B"][2] == 1          # 다른 종류는 개수를 유지함(종류별 세대)
    reset, _ = counter.assign("BOLT_A", "pallet_7_bin", 6)  # 같은 상자, 새 세대
    assert reset and counter.counts()[1]["BOLT_A"][2] == 0


def test_generation_accepts_int64_maximum(tmp_path):
    """세대는 int64(A 결정 2026-12-01): 2**63 - 1을 받고 저장하고 되살린다."""
    counter = counter_at(tmp_path)
    assert counter.assign("NUT", "pallet_nut_bin", 2 ** 63 - 1) == (True, None)
    record, _ = counter.record("NUT", 1, "job", 1)
    assert record.place_table_generation == 2 ** 63 - 1
    assert counter_at(tmp_path).counts()[1]["NUT"] == ("pallet_nut_bin", 2 ** 63 - 1, 1)


def test_apply_assignment_pure_rule():
    """순수 규칙 함수는 바뀐 것이 없으면 같은 상태를, 그 밖에는 개수 0을 돌려준다."""
    state = SimpleNamespace(bin_id="b", place_table_generation=2, count=7)
    assert apply_assignment(state, "b", 2) == (state, False)
    changed, reset = apply_assignment(state, "c", 2)
    assert reset and (changed.bin_id, changed.place_table_generation, changed.count) == ("c", 2, 0)


def test_assignment_rejects_bad_input(tmp_path):
    """모르는 부품 종류, 빈 상자 id, 음수·bool·int64를 넘는 세대는 거부한다."""
    counter = counter_at(tmp_path)
    for args in (("SCREW", "b", 0), ("BOLT_A", "", 0), ("BOLT_A", "b", -1), ("BOLT_A", "b", True),
                 ("BOLT_A", "b", 2 ** 63)):   # 세대는 int64(A 결정 2026-12-01), 0 이상
        with pytest.raises(BinCountError):
            counter.assign(*args)
    with pytest.raises(BinCountError):
        counter.record("SCREW", 1, "job", 1)


def test_reset_to_zero_keeps_seq_increasing(tmp_path):
    """「개수 0으로 되돌리기」: that bin goes to 0 with a newer seq; the next arrival counts 1 and seq goes on."""
    counter = counter_at(tmp_path)
    counter.record("NUT", 1, "job", 1)
    counter.record("NUT", 2, "job", 1)
    reset, error = counter.reset_count("NUT", 3, "job", 1)
    assert error is None and (reset.count, reset.seq) == (0, 3)
    after, _ = counter.record("NUT", 4, "job", 1)
    assert (after.count, after.seq) == (1, 4)
    assert counter_at(tmp_path).counts()[1]["NUT"][2] == 1   # 0으로 되돌린 것도 저장됨


def test_save_failure_is_returned_and_part_still_counted(tmp_path, monkeypatch):
    """저장 실패는 오류로 돌아온다. 메모리는 그래도 부품을 세고 seq가 늘어난다."""
    counter = counter_at(tmp_path)

    def broken_save():
        raise OSError("disk full")

    monkeypatch.setattr(counter, "_save", broken_save)
    record, error = counter.record("BOLT_A", 1, "job", 1)
    assert isinstance(error, OSError) and (record.count, record.seq) == (1, 1)


def test_concurrent_records_never_repeat_seq(tmp_path):
    """스레드 8개가 동시에 기록: seq 1..N이 모두 꼭 한 번씩 나오고 개수 합이 맞는다."""
    counter = counter_at(tmp_path)
    threads, per_thread = 8, 25
    barrier = Barrier(threads)
    seqs = []

    def worker(index):
        barrier.wait()
        for _ in range(per_thread):
            seqs.append(counter.record(("BOLT_A", "BOLT_B", "NUT")[index % 3], 1, "job", 1)[0].seq)

    pool = [Thread(target=worker, args=(i,)) for i in range(threads)]
    for thread in pool:
        thread.start()
    for thread in pool:
        thread.join()
    total = threads * per_thread
    assert sorted(seqs) == list(range(1, total + 1))
    seq, bins = counter_at(tmp_path).counts()
    assert seq == total and sum(b[2] for b in bins.values()) == total


# ---------------------------------------------------------------- 수신기(rclpy)

class FakeBackend:
    """실행기 대역: HOME, 빈손. execute는 시각을 돌려주거나 정해 둔 실패를 낸다."""

    def __init__(self):
        self.holding_object = False
        self.failure = None

    def at_home(self):
        return True

    def move_home(self):
        pass

    def refresh_hold_from_joint(self):
        return False

    def execute(self, request, publish, cancel_requested, *args, **kwargs):
        if self.failure is not None:
            raise self.failure
        return 4242


class FakeHandle:
    """마지막 상태를 기록하는 ServerGoalHandle 대역."""

    def __init__(self, request):
        self.goal_id = SimpleNamespace(uuid=list(uuid.UUID(request.goal_id).bytes))
        self.request, self.is_cancel_requested, self.state = request, False, None

    def publish_feedback(self, feedback):
        pass

    def succeed(self):
        self.state = "succeed"

    def canceled(self):
        self.state = "canceled"

    def abort(self):
        self.state = "abort"


class FakePublisher:
    """낸 BinCount 메시지를 기록한다."""

    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


class FakeFeeder:
    """공급기 대역: tick은 아무것도 안 하거나 예외를 내고, 너트 도착은 정해 둔다."""

    def __init__(self, arrivals, tick_error=None):
        self.arrivals, self.tick_error = list(arrivals), tick_error

    def set_running(self, running):
        pass

    def tick(self, spawn_enabled=True):
        if self.tick_error is not None:
            raise self.tick_error
        return None

    def take_nut_arrivals(self):
        arrivals, self.arrivals = self.arrivals, []
        return arrivals


@pytest.fixture
def ros():
    """수신기 시험용 rclpy 맥락(신호 처리기 없음)."""
    rclpy = pytest.importorskip("rclpy")
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    yield
    rclpy.try_shutdown()


def receiver(tmp_path, backend=None, feeder=None):
    """BinCounter와 가짜 BinCount 발행자를 단 관리 없는 SortGoalReceiver. 시작 타이머는 멈춤."""
    from robot_server_package import sort_manager as SM
    node = SM.SortGoalReceiver(f"/sort_part_test_{os.getpid()}_{uuid.uuid4().hex[:8]}", backend or FakeBackend(),
                               feeder=feeder, bin_counter=counter_at(tmp_path))
    node._start_timer.cancel()
    node._bin_count_pub = FakePublisher()
    return node


def goal(part_class="BOLT_B", kind="PICK_PLACE"):
    """관리 없는 실행용 올바른 SortPart 목표."""
    from eyetoarm_interfaces.action import SortPart
    request = SortPart.Goal()
    request.goal_id = str(uuid.uuid4())
    request.goal_kind, request.part_class, request.place_bin = kind, part_class, part_class
    return request


def test_bolt_arrival_publishes_bin_count(ros, tmp_path):
    """SUCCEEDED 볼트 목표는 도착 시각을 담아 BinCount를 내고, 매번 개수 +1·seq +1."""
    node = receiver(tmp_path)
    try:
        assert node._execute(FakeHandle(goal("BOLT_B"))).status == "SUCCEEDED"
        assert node._execute(FakeHandle(goal("BOLT_B"))).status == "SUCCEEDED"
        assert node._execute(FakeHandle(goal("BOLT_A"))).status == "SUCCEEDED"
        sent = node._bin_count_pub.sent
        assert [(m.part_class, m.bin_id, m.count, m.seq) for m in sent] == [
            ("BOLT_B", "sort_bin_bolt_b", 1, 1), ("BOLT_B", "sort_bin_bolt_b", 2, 2),
            ("BOLT_A", "sort_bin_bolt_a", 1, 3)]
        assert all(m.stamp_ns == 4242 and m.place_table_generation == 0 for m in sent)
    finally:
        node.destroy_node()


def test_failed_goal_does_not_publish(ros, tmp_path):
    """FAILED 목표(상자 도착 없음)는 아무것도 내지 않고 개수도 그대로 둔다."""
    from robot_server_package import sort_manager as SM
    backend = FakeBackend()
    backend.failure = SM.SortFailure("PLACE_NOT_CONFIRMED")
    node = receiver(tmp_path, backend)
    try:
        assert node._execute(FakeHandle(goal("BOLT_A"))).status == "FAILED"
        assert node._bin_count_pub.sent == []
        assert node._bin_counter.counts()[0] == 0
    finally:
        node.destroy_node()


def test_nut_arrival_from_feeder_publishes(ros, tmp_path):
    """공급 타이머에서 공급기로부터 가져온 너트 도착은 같은 seq로 NUT 개수를 낸다. tick 자체가 실패해도
    그렇다."""
    feeder = FakeFeeder([("part_supply_x_2", 777), ("part_supply_x_5", None)], tick_error=RuntimeError("gz"))
    node = receiver(tmp_path, feeder=feeder)
    try:
        node._execute(FakeHandle(goal("BOLT_B")))
        node._feed()
        sent = node._bin_count_pub.sent
        assert [(m.part_class, m.bin_id, m.count, m.seq, m.stamp_ns) for m in sent] == [
            ("BOLT_B", "sort_bin_bolt_b", 1, 1, 4242), ("NUT", "sort_bin_nut", 1, 2, 777),
            ("NUT", "sort_bin_nut", 2, 3, 0)]
    finally:
        node.destroy_node()


def test_counting_error_does_not_fail_the_goal(ros, tmp_path):
    """내기 실패는 로그에 남고, 목표는 그래도 SUCCEEDED로 끝난다."""
    node = receiver(tmp_path)

    def broken(_msg):
        raise RuntimeError("publisher gone")

    node._bin_count_pub.publish = broken
    try:
        handle = FakeHandle(goal("BOLT_A"))
        assert node._execute(handle).status == "SUCCEEDED" and handle.state == "succeed"
    finally:
        node.destroy_node()


def test_node_reset_publishes_zero_with_next_seq(ros, tmp_path):
    """수신기의 되돌리기 함수는 다음 seq로 개수 0을 내고, 다음 너트는 1로 센다."""
    node = receiver(tmp_path, feeder=FakeFeeder([("part_supply_x_2", 10)]))
    try:
        node._feed()
        record = node.reset_bin_count("NUT", 11)
        assert (record.count, record.seq) == (0, 2)
        node._feeder.arrivals = [("part_supply_x_5", 12)]
        node._feed()
        assert [(m.count, m.seq) for m in node._bin_count_pub.sent] == [(1, 1), (0, 2), (1, 3)]
    finally:
        node.destroy_node()


def test_restart_loads_saved_counts_into_receiver(ros, tmp_path):
    """같은 파일로 만든 두 번째 수신기(C 다시 켬)는 첫 번째의 개수와 seq를 이어 간다."""
    first = receiver(tmp_path)
    try:
        first._execute(FakeHandle(goal("BOLT_B")))
    finally:
        first.destroy_node()
    second = receiver(tmp_path)
    try:
        assert second._bin_counter.load_report.status == "RESTORED"
        second._execute(FakeHandle(goal("BOLT_B")))
        assert [(m.count, m.seq) for m in second._bin_count_pub.sent] == [(2, 2)]
    finally:
        second.destroy_node()


def test_bin_count_publisher_qos(ros, tmp_path):
    """진짜 발행자는 ~/bin_count에 주어진 깊이로 RELIABLE·TRANSIENT_LOCAL이다."""
    from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
    from robot_server_package import sort_manager as SM
    node = SM.SortGoalReceiver(f"/sort_part_test_{os.getpid()}_{uuid.uuid4().hex[:8]}", FakeBackend(),
                               bin_counter=counter_at(tmp_path), bin_count_depth=5)
    node._start_timer.cancel()
    try:
        qos = node._bin_count_pub.qos_profile
        assert node._bin_count_pub.topic_name == "/c_sort_goal_receiver/bin_count"
        assert (qos.reliability, qos.durability, qos.depth) == (
            ReliabilityPolicy.RELIABLE, DurabilityPolicy.TRANSIENT_LOCAL, 5)
    finally:
        node.destroy_node()


# ---------------------------------------------------------------- 공급기 너트 감지(Gazebo 전송만)

def bare_feeder(snapshot, stamp_ns, spawned):
    """Gazebo 생성자 없는 GazeboPartFeeder: 자세는 정해 두고, 지우기는 늘 성공."""
    pytest.importorskip("gz.transport13")
    from robot_server_package import gazebo_part_feeder as F
    feeder = object.__new__(F.GazeboPartFeeder)
    feeder.run = "r"
    feeder.inlet = SimpleNamespace(snapshot_stamped=lambda: (dict(snapshot), stamp_ns))
    feeder.bin_entered, feeder.spawned = {}, dict(spawned)
    feeder.nut_counted, feeder.nut_arrivals = set(), []
    feeder.removed = []
    feeder._remove = lambda name: feeder.removed.append(name) or True
    return F, feeder


def test_feeder_reports_nut_once_when_confirmed_in_orange_bin(monkeypatch):
    """주황 상자 안 너트는 지연 시간 뒤 자세 메시지의 SIM 시각과 함께 알린다. 볼트 상자의 볼트와 아직 덜
    기다린 너트는 알리지 않는다."""
    nut, bolt, fresh = "part_supply_r_2", "part_supply_r_0", "part_supply_r_5"
    F, feeder = bare_feeder({nut: (0.55, 0.70, 0.01), bolt: (0.72, -0.05, 0.01), fresh: (0.56, 0.69, 0.01)},
                            123_000, {nut: "nut_m6", bolt: "bolt_m3x20", fresh: "nut_m6"})
    now = [100.0]
    monkeypatch.setattr(F.time, "monotonic", lambda: now[0])
    feeder.bin_entered = {nut: (90.0, 1.0), bolt: (90.0, 2.0)}
    feeder.tick(spawn_enabled=False)
    assert feeder.take_nut_arrivals() == [(nut, 123_000)]
    assert feeder.take_nut_arrivals() == []
    assert sorted(feeder.removed) == sorted([nut, bolt])


def test_feeder_counts_nut_once_when_remove_fails(monkeypatch):
    """너트 지우기가 실패하면 다음 tick이 다시 시도하지만 같은 너트를 두 번 알리지 않는다."""
    nut = "part_supply_r_2"
    F, feeder = bare_feeder({nut: (0.55, 0.70, 0.01)}, 5, {nut: "nut_m6"})
    feeder._remove = lambda name: False
    monkeypatch.setattr(F.time, "monotonic", lambda: 100.0)
    feeder.bin_entered = {nut: (90.0, 1.0)}
    feeder.tick(spawn_enabled=False)
    feeder.tick(spawn_enabled=False)
    assert feeder.take_nut_arrivals() == [(nut, 5)]


def test_receiver_reports_broken_file_at_start(ros, tmp_path):
    """깨진 개수 파일로 C를 켬: 실행 기록에 bin_count_loaded CORRUPT가 남고(조용히 넘어가지 않음) 0부터 센다."""
    from robot_server_package import sort_manager as SM
    path = tmp_path / "logs" / "bin_counts.json"
    path.parent.mkdir(parents=True)
    path.write_text("{broken", encoding="utf-8")
    events = []
    log = SimpleNamespace(record=lambda event, **fields: events.append((event, fields)))
    node = SM.SortGoalReceiver(f"/sort_part_test_{os.getpid()}_{uuid.uuid4().hex[:8]}", FakeBackend(),
                               event_log=log, bin_counter=BinCounter(path))
    node._start_timer.cancel()
    try:
        loaded = [fields for event, fields in events if event == "bin_count_loaded"]
        assert len(loaded) == 1 and loaded[0]["status"] == "CORRUPT"
        assert loaded[0]["moved_to"] == tmp_path / "logs" / "bin_counts.json.corrupt-1"
        assert node._bin_counter.counts()[0] == 0
    finally:
        node.destroy_node()
