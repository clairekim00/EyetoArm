"""#463 (A decision 2026-11-30): shorter moving-belt cycle — Q1 narrow the gripper during the approach,
Q2 release by opening only to RELEASE_OPEN_RAD, Q3 bin arrival on two consecutive inside samples,
Q4 rise over the bin and home in one trajectory, Q6 report success at bin arrival and leave the home move
running (the next arm command replaces it; e-stop halts it).

Executor tests reuse the fake world of test_track_stream_tracker; the receiver test reuses the fake backend
of test_stop_recovery. No Gazebo, no controllers.
"""
from __future__ import annotations

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("action_msgs.msg")
import test_track_stream_tracker as base  # noqa: E402  (fake world, arm and goals)

NEW = base.NEW


def moving_pick(monkeypatch, **world_kw):
    """Run one successful moving-belt track goal; (executor, world, result, arm log)."""
    ex, world = base.make(NEW, moving=True, track=True, world_kw={"belt_y_mps": .01, **world_kw},
                          monkeypatch=monkeypatch)
    widths = []
    start = ex._start_grip

    def logged_start(position=None):
        widths.append(position)
        return start(position)

    ex._start_grip = logged_start
    ex.widths = widths
    result, log = base.run_pick(ex, world, base.goal(world))
    return ex, world, result, log


def index(log, entry_kind, start=0):
    """Index of the first log entry of a kind at or after `start` (None when absent)."""
    return next((i for i, e in enumerate(log) if i >= start and e[0] == entry_kind), None)


def test_q1_gripper_narrowed_before_the_approach_move(monkeypatch):
    """Q1: the pick-width command is started before the approach follow, and no separate pick-width grip
    is sent after it."""
    ex, world, result, log = moving_pick(monkeypatch)
    assert result[0] == "ok", result
    assert ex.widths[0] == pytest.approx(NEW.PICK_WIDTH_RAD["BOLT_B"])
    assert index(log, "start_grip") < index(log, "follow")
    assert ("grip", NEW.PICK_WIDTH_RAD["BOLT_B"]) not in log


def test_q2_release_opens_only_to_the_release_angle(monkeypatch):
    """Q2: the release command is RELEASE_OPEN_RAD (not a full open) and the hand counts as empty after it."""
    ex, world, result, log = moving_pick(monkeypatch)
    assert result[0] == "ok", result
    assert ("grip", NEW.RELEASE_OPEN_RAD) in log
    assert ("grip", 0.) not in log
    assert not ex.holding_object and ex._released_empty


class StepTracker:
    """Part positions returned one per poll."""

    def __init__(self, positions):
        self.positions = list(positions)

    def pose(self):
        p = self.positions.pop(0) if len(self.positions) > 1 else self.positions[0]
        return np.asarray(p, dtype=float), None, 0


BIN = (0.72, 0.17)
IN, OUT, HIGH = (0.72, 0.17, 0.03), (0.60, 0.17, 0.03), (0.72, 0.17, 0.09)


@pytest.mark.parametrize("positions, polls", [
    ([IN, IN], 2),                     # two inside samples: done at the second
    ([HIGH, IN, IN], 3),               # above the rim does not count
    ([IN, OUT, IN, IN], 4),            # an outside sample restarts the pair
])
def test_q3_bin_arrival_on_two_consecutive_inside_samples(monkeypatch, positions, polls):
    """Q3: arrival is returned at the second consecutive sample inside the bin below its rim."""
    ex, world = base.make(NEW, moving=True, monkeypatch=monkeypatch)
    waits = []
    monkeypatch.setattr(ex.arm, "wait", lambda s: (waits.append(s), world.advance(s)))
    ex._wait_for_bin(StepTracker(positions), BIN)
    assert len(waits) == polls and waits[0] == NEW.BIN_ARRIVAL_POLL_S


def test_q3_no_arrival_raises_after_the_deadline(monkeypatch):
    """Q3: a part that never enters the bin still ends in BIN_ARRIVAL_UNCONFIRMED (3 s SIM)."""
    ex, world = base.make(NEW, moving=True, monkeypatch=monkeypatch)
    monkeypatch.setattr(ex.arm, "wait", lambda s: world.advance(s))
    with pytest.raises(NEW.SortFailure, match="BIN_ARRIVAL_UNCONFIRMED"):
        ex._wait_for_bin(StepTracker([OUT]), BIN)


def test_q4_q6_success_sends_one_home_trajectory_and_does_not_wait(monkeypatch):
    """Q4/Q6: after the bin arrival one trajectory (rise, home) and a full open are sent and not awaited;
    there is no separate rise or home follow, and the HOME_RETURN start line says success_deferred."""
    ex, world, result, log = moving_pick(monkeypatch)
    assert result[0] == "ok", result
    arrival = max(i for i, e in enumerate(log) if e == ("grip", NEW.RELEASE_OPEN_RAD))
    tail = log[arrival + 1:]
    assert [e[0] for e in tail] == ["send_trajectory", "send_grip"]
    seconds = (NEW.HOME_LIFT_S + 3.) / NEW.ARM_SPEED_MULTIPLIER
    assert tail[0][:3] == ("send_trajectory", 2, pytest.approx(seconds, abs=1e-3))
    assert tail[0][3] == tuple(np.round(ex.home, 5))
    assert tail[1] == ("send_grip", 0.)
    assert any("HOME_RETURN start" in str(m) and "success_deferred" in str(m) for m in ex.node.logs)
    assert not any("HOME_RETURN done" in str(m) for m in ex.node.logs)


def test_q6_new_command_replaces_the_deferred_one(monkeypatch):
    """Q6: an accepted new trajectory or gripper command drops the deferred handle of that controller."""
    ex, world, result, log = moving_pick(monkeypatch)
    ex.arm.trajectory.hold = ex.arm.gripper.hold = True
    ex._home_after_success(base.goal(world))
    assert ex._deferred_arm is not None and ex._deferred_grip is not None
    ex._send_async(ex.arm.trajectory, ex._trajectory_goal([ex.home], [1.]))
    assert ex._deferred_arm is None and ex._deferred_grip is not None
    ex._send_async(ex.arm.gripper, ex._gripper_goal(.5))
    assert ex._deferred_grip is None


def test_q6_halt_cancels_running_deferred_commands_and_confirms_the_stop(monkeypatch):
    """Q6: halt_deferred cancels a still-running home trajectory and gripper opening, then confirms the
    arm stopped; with nothing deferred it does nothing."""
    ex, world, result, log = moving_pick(monkeypatch)
    ex.arm.trajectory.hold = ex.arm.gripper.hold = True
    ex._home_after_success(base.goal(world))
    stops = []
    ex._confirm_stopped = lambda: stops.append(1)
    assert ex.halt_deferred() is False
    assert ("cancel", "trajectory") in ex.arm.log and ("cancel", "gripper") in ex.arm.log and stops == [1]
    assert ex.halt_deferred() is True and stops == [1]


@pytest.mark.parametrize("released, opened", [(True, False), (False, True)])
def test_next_goal_opens_fully_only_when_the_last_release_is_unknown(monkeypatch, released, opened):
    """Q1/Q2: a gripper left at the release angle after a confirmed release is not opened fully before the
    next approach (the pick-width command follows); otherwise the goal-start opening stays."""
    ex, world = base.make(NEW, moving=True, track=True, world_kw={"belt_y_mps": .01}, monkeypatch=monkeypatch)
    ex.arm.state[ex.demo.GRIPPER_JOINT] = NEW.RELEASE_OPEN_RAD
    ex._released_empty = released
    result, log = base.run_pick(ex, world, base.goal(world))
    assert result[0] == "ok", result
    first_follow = index(log, "follow")
    assert (("grip", 0.) in log[:first_follow]) is opened


# ---------------------------------------------------------------- receiver: e-stop halts the deferred home

import test_stop_recovery as recv  # noqa: E402

ros = recv.ros   # rclpy context fixture of the receiver tests


def test_estop_halts_the_deferred_home(ros, tmp_path):
    """e_stop asks the backend to halt a deferred home move before answering E_STOPPED_IN_PLACE; a halt
    failure answers STOP_UNCONFIRMED and requires recovery."""
    from std_srvs.srv import Trigger
    backend = recv.FakeBackend()
    backend.halt_deferred = lambda: backend.calls.append("halt_deferred")
    node = recv.managed_receiver(backend, tmp_path)
    try:
        reply = node._e_stop_run(None, Trigger.Response())
        assert (reply.success, reply.message) == (True, "E_STOPPED_IN_PLACE") and "halt_deferred" in backend.calls
    finally:
        node.destroy_node()

    def fail():
        raise NEW.SortFailure("STOP_UNCONFIRMED")

    backend = recv.FakeBackend()
    backend.halt_deferred = fail
    node = recv.managed_receiver(backend, tmp_path)
    try:
        reply = node._e_stop_run(None, Trigger.Response())
        assert (reply.success, reply.message) == (False, "STOP_UNCONFIRMED") and node._recovery_required
    finally:
        node.destroy_node()


# ---------------------------------------------------------------- planning waits for the node clock (A decision)

SEC = base.SEC


def stale_clock_goal(monkeypatch, catch_up_ns):
    """Static track executor whose node clock is 5 s old while the frame of the goal capture is already
    cached; each spin moves the node clock forward by catch_up_ns (0 = it never catches up)."""
    ex, world = base.make(NEW, track=True, monkeypatch=monkeypatch)
    world.advance(.05)
    world.idle(5.)
    world._publish()                       # the frame of the new capture arrived; the clock did not

    def spin_once(node, timeout_sec=0):
        if world.node_ns < world.ns:
            if not catch_up_ns:
                base.time.sleep(.01)
            world.node_ns = min(world.ns, world.node_ns + catch_up_ns)
        else:
            world.advance(.05)

    monkeypatch.setattr(NEW, "rclpy", base.SimpleNamespace(spin_once=spin_once,
                                                            spin_until_future_complete=lambda *a, **k: None))
    return ex, world


def test_planning_waits_for_an_old_node_clock_then_passes(monkeypatch):
    """A cached frame of the capture with a node clock 5 s behind: planning spins until the clock catches
    up (>= capture - 0.05 s) and the goal succeeds instead of TRACK_STALE."""
    ex, world = stale_clock_goal(monkeypatch, SEC)
    g = base.goal(world)
    result = ex.execute(g, lambda stage: None, lambda: False)
    assert result > g.capture_stamp_ns
    planning = next(str(m) for m in ex.node.logs if "SortPart track planning" in str(m))
    now = int(planning.split("now=")[1].split()[0])
    assert now >= g.capture_stamp_ns - NEW.CLOCK_CATCHUP_NS


def test_planning_clock_that_never_catches_up_is_track_stale(monkeypatch):
    """The node clock never catches up within the 0.5 s planning wait: TRACK_STALE (204-line rule unchanged)."""
    ex, world = stale_clock_goal(monkeypatch, 0)
    with pytest.raises(NEW.SortFailure, match="TRACK_STALE"):
        ex.execute(base.goal(world), lambda stage: None, lambda: False)
