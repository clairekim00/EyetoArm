"""D 물류 놓을 자리 실시간 입력(place_target_ros) 자체 시험.

- PlaceTargetState: 시계 없음·되감기·미래 stamp는 닫힘 쪽, 스냅샷은 같은 순간 값
- 공급자: 해석기 `resolve_place_target`에 (표, 관측, layout, now_ns)를 키워드로 넘김
- ROS 콜백 모양(가짜 메시지), 실제 rclpy 왕복(E와 같은 RELIABLE·TRANSIENT_LOCAL 표, B JSON, /clock)
- spin 실패·close 시 상태 무효화(close는 스레드 join 전에 비움, 늦은 콜백이 되살리지 못함)

run_pipeline(--logistics)·c_stack.launch(logistics:=true)·BStage 연결은 다른 파트 코드가
아직 없으므로 여기서 시험하지 않는다(연결은 해당 파트와 협업 요청).
"""
from __future__ import annotations

import json
import os
import time
import unittest
from pathlib import Path
from types import SimpleNamespace

import pytest

from eyetoarm.logistics import place_target_ros as ptr

ROOT = Path(__file__).resolve().parents[2]

TABLE = {"publish_stamp_ns": 5_000_000_000,
         "entries": [{"part_class": "NUT", "active": True, "generation": 2, "bin_id": "P1/sort_bin_nut",
                      "pallet_id": "P1", "slot_id": "CELL_1", "color": "orange"}]}


# ---------------------------------------------------------------------- 상태·공급자

class StateTest(unittest.TestCase):

    def test_no_clock_fails_closed(self):
        s = ptr.PlaceTargetState()
        s.on_table(TABLE)
        s.on_observations(1, [{"stamp_ns": 1}])
        self.assertEqual(s.snapshot(), (None, [], None))

    def test_snapshot_is_latest_values(self):
        s = ptr.PlaceTargetState()
        s.on_clock_ns(6_000_000_000)
        s.on_table(TABLE)
        s.on_observations(5_500_000_000, [{"stamp_ns": 5_500_000_000, "part_class": "NUT"}])
        s.on_observations(5_900_000_000, [{"stamp_ns": 5_900_000_000, "part_class": "BOLT_A"}])
        table, obs, now = s.snapshot()
        self.assertIs(table, TABLE)
        self.assertEqual([o["part_class"] for o in obs], ["BOLT_A"])   # 마지막 메시지만
        self.assertEqual(now, 6_000_000_000)

    def test_clock_reset_clears_inputs(self):
        s = ptr.PlaceTargetState()
        s.on_clock_ns(9_000_000_000)
        s.on_table(TABLE)
        s.on_observations(8_000_000_000, [{"stamp_ns": 8_000_000_000}])
        s.on_clock_ns(1_000_000)                 # 시뮬레이션 되감기
        self.assertEqual(s.snapshot(), (None, [], 1_000_000))
        self.assertEqual(s.counts["clock_resets"], 1)

    def test_batch_stamp_fills_missing_observation_stamp(self):
        stamp, obs = ptr.observations_from_json('{"stamp_ns": 9, "observations": [{"color": "blue"}, {"stamp_ns": 3}]}')
        self.assertEqual((stamp, obs), (9, [{"color": "blue", "stamp_ns": 9}, {"stamp_ns": 3}]))

    def test_malformed_batch_stamp_is_not_spread_and_rows_kept(self):
        for bad in ('"x"', "true", "1.5", "-1", "NaN", "Infinity"):
            stamp, obs = ptr.observations_from_json(
                '{"stamp_ns": %s, "observations": [{"color": "blue"}, {"stamp_ns": "bad"}, {"stamp_ns": 3}]}' % bad)
            self.assertIsNone(stamp, bad)
            self.assertEqual(obs, [{"color": "blue"}, {"stamp_ns": "bad"}, {"stamp_ns": 3}], bad)

    def test_malformed_row_does_not_poison_valid_rows(self):
        s = ptr.PlaceTargetState()
        s.on_clock_ns(10)
        s.on_observations(None, [{"stamp_ns": float("nan")}, {"stamp_ns": "x"}, {"stamp_ns": True}, {"stamp_ns": 5}])
        table, obs, now = s.snapshot()   # 스냅샷은 줄을 해석하지 않음(예외 없음)
        self.assertEqual(len(obs), 4)
        self.assertEqual(obs[-1], {"stamp_ns": 5})

    def test_real_resolver_fails_closed_without_clock_and_on_stale_table(self):
        from eyetoarm.logistics.place_target import resolve_place_target
        layout = ptr.load_layout(ptr.DEFAULT_LAYOUT, ROOT)
        s = ptr.PlaceTargetState()
        provider = ptr.make_provider(s, layout, resolve=resolve_place_target)
        self.assertEqual((provider("BOLT_A").target, provider("BOLT_A").reason), (None, "PLACE_CLOCK_MISSING"))
        s.on_clock_ns(1_000)
        self.assertEqual(provider("BOLT_A").reason, "PLACE_TABLE_MISSING")
        s.on_table(TABLE)                                   # publish 5 s > now 1 us
        self.assertEqual(provider("BOLT_A").reason, "PLACE_TABLE_FUTURE")
        s.on_clock_ns(100_000_000_000)                      # 95 s 묵은 표
        self.assertEqual((provider("BOLT_A").target, provider("BOLT_A").reason), (None, "PLACE_TABLE_STALE"))
        s.on_clock_ns(1)                                    # 되감기: 표 비움
        self.assertEqual(provider("BOLT_A").reason, "PLACE_TABLE_MISSING")

    def test_provider_passes_snapshot_to_resolver(self):
        s = ptr.PlaceTargetState()
        s.on_clock_ns(6_000_000_000)
        s.on_table(TABLE)
        calls = []
        layout = {"slots": []}
        provider = ptr.make_provider(s, layout, resolve=lambda pc, **kw: calls.append((pc, kw)) or "decision")
        self.assertEqual(provider("NUT"), "decision")
        self.assertEqual(calls, [("NUT", {"table": TABLE, "observations": [], "layout": layout,
                                          "now_ns": 6_000_000_000})])

    def test_default_layout_loads(self):
        self.assertIsInstance(ptr.load_layout(ptr.DEFAULT_LAYOUT, ROOT), dict)


class HandlerTest(unittest.TestCase):
    """콜백 변환(ROS 없이 메시지 모양만)."""

    def setUp(self):
        self.rx = object.__new__(ptr.PlaceTargetRosInput)
        self.rx.state = ptr.PlaceTargetState()

    def test_clock_table_and_observations(self):
        self.rx.handle_clock(SimpleNamespace(clock=SimpleNamespace(sec=6, nanosec=5)))
        entry = SimpleNamespace(**TABLE["entries"][0])
        self.rx.handle_table(SimpleNamespace(publish_stamp_ns=5_000_000_000, entries=[entry]))
        self.rx.handle_observations(SimpleNamespace(
            data='{"stamp_ns": 5000000000, "observations": [{"stamp_ns": 5000000000, "color": "orange"}, 3]}'))
        table, obs, now = self.rx.state.snapshot()
        self.assertEqual(now, 6_000_000_005)
        self.assertEqual(table, TABLE)
        self.assertEqual(obs, [{"stamp_ns": 5_000_000_000, "color": "orange"}])

    def test_bad_messages_are_counted_not_raised(self):
        self.rx.handle_observations(SimpleNamespace(data="not json"))
        self.rx.handle_observations(SimpleNamespace(data='{"observations": 1}'))
        self.rx.handle_table(SimpleNamespace(publish_stamp_ns=1))
        self.rx.handle_clock(SimpleNamespace())
        self.assertEqual(self.rx.state.counts["rejected"], 4)


# ---------------------------------------------------------------------- 실제 rclpy 왕복

def test_ros_roundtrip_with_e_and_b_qos(monkeypatch):
    """E처럼 표를 RELIABLE·TRANSIENT_LOCAL로 먼저 발행해도(늦게 붙음) 받고, B JSON·/clock도 받는다."""
    rclpy = pytest.importorskip("rclpy")
    msgs = pytest.importorskip("eyetoarm_interfaces.msg")
    if not hasattr(msgs, "PlaceTable"):
        pytest.skip("eyetoarm_interfaces built without PlaceTable: rebuild robot_ws")
    from rclpy.context import Context
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import String

    # 실제 토픽 이름(E·B·/clock)을 쓰되 다른 실행과 섞이지 않게 따로 된 도메인에서
    monkeypatch.setenv("ROS_DOMAIN_ID", str(150 + os.getpid() % 70))
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    ctx = Context()
    rclpy.init(context=ctx)
    node = rclpy.create_node("test_place_target_pub", context=ctx)
    topics = {"table": ptr.PLACE_TABLE_TOPIC, "obs": ptr.BIN_OBSERVATIONS_TOPIC, "clock": ptr.CLOCK_TOPIC}
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub_t = node.create_publisher(msgs.PlaceTable, topics["table"], latched)
    pub_o = node.create_publisher(String, topics["obs"], 10)
    pub_c = node.create_publisher(Clock, topics["clock"], 10)
    table = msgs.PlaceTable(publish_stamp_ns=5_000_000_000,
                            entries=[msgs.PlaceTableEntry(part_class="NUT", active=True, generation=2,
                                                          bin_id="P1/sort_bin_nut", pallet_id="P1",
                                                          slot_id="CELL_1", color="orange")])
    pub_t.publish(table)   # 받는 쪽이 생기기 전
    rx = ptr.PlaceTargetRosInput()   # 기본 토픽
    try:
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            clk = Clock()
            clk.clock.sec = 6
            pub_c.publish(clk)
            pub_o.publish(String(data='{"stamp_ns": 5900000000, "observations": [{"stamp_ns": 5900000000}]}'))
            t, o, now = rx.state.snapshot()
            if t is not None and o and now:
                break
            time.sleep(0.1)
        t, o, now = rx.state.snapshot()
        assert now == 6_000_000_000
        assert t == TABLE
        assert o == [{"stamp_ns": 5_900_000_000}]
        assert rx.spin_error is None
    finally:
        rx.close()
        node.destroy_node()
        rclpy.shutdown(context=ctx)


class SpinFailureTest(unittest.TestCase):
    """수신 spin이 close 없이 멈추면 시계·표·관측을 한 번에 비우고, 공급자가 낡은 목표를 내지 않는다."""

    def _rx(self, executor):
        rx = object.__new__(ptr.PlaceTargetRosInput)
        rx.state = ptr.PlaceTargetState()
        rx._closed = False
        rx.spin_error = None
        rx._executor = executor
        rx._context = SimpleNamespace(ok=lambda: True)
        rx.state.on_clock_ns(6_000_000_000)
        rx.state.on_table(TABLE)
        rx.state.on_observations(None, [{"stamp_ns": 5_900_000_000}])
        return rx

    def test_spin_exception_invalidates_state(self):
        def boom(timeout_sec):
            raise RuntimeError("executor broke")
        rx = self._rx(SimpleNamespace(spin_once=boom))
        rx._spin()
        self.assertIsInstance(rx.spin_error, RuntimeError)
        self.assertEqual(rx.state.snapshot(), (None, [], None))
        self.assertIn("executor broke", rx.state.dead)
        rx.state.on_clock_ns(7_000_000_000)        # 늦게 온 콜백도 되살리지 않음
        rx.state.on_table(TABLE)
        self.assertEqual(rx.state.snapshot(), (None, [], None))
        from eyetoarm.logistics.place_target import resolve_place_target
        provider = ptr.make_provider(rx.state, ptr.load_layout(ptr.DEFAULT_LAYOUT, ROOT), resolve=resolve_place_target)
        decision = provider("BOLT_A")
        self.assertEqual((decision.target, decision.reason), (None, "PLACE_CLOCK_MISSING"))

    def test_context_lost_without_close_invalidates(self):
        rx = self._rx(SimpleNamespace(spin_once=lambda timeout_sec: None))
        rx._context = SimpleNamespace(ok=lambda: False)
        rx._spin()
        self.assertIsNone(rx.spin_error)
        self.assertEqual(rx.state.dead, "spin stopped")
        self.assertEqual(rx.state.snapshot(), (None, [], None))


class CloseInvalidatesTest(unittest.TestCase):
    """B1: close()는 spin 스레드를 기다리기 전에 상태를 비우고, 닫힌 뒤에는 늦은 콜백이 되살리지 못한다.

    rclpy는 sys.modules 가짜로 바꿔(ROS 없는 보통 .venv에서도 돎) 실제 `close`를 부른다.
    """

    NOW = 100_000_000_000
    GEN = 7
    REF_A = (0.235, -0.35)   # layout.yaml CELL_1 BOLT_A ref_center_m

    def _bolt_a_inputs(self):
        table = {"publish_stamp_ns": self.NOW - 1_000_000_000,
                 "entries": [{"part_class": "BOLT_A", "active": True, "generation": self.GEN,
                              "bin_id": "sort_bin_bolt_a", "pallet_id": "PAL_1", "slot_id": "CELL_1",
                              "color": "blue"}]}
        obs = [{"stamp_ns": self.NOW - 50_000_000, "frame_id": "world", "camera": "overview_cam", "color": "blue",
                "part_class": "BOLT_A", "slot_id": "CELL_1", "generation": self.GEN,
                "center_m": [self.REF_A[0] + 0.01, self.REF_A[1] - 0.005, 0.10], "top_z_m": None, "yaw_rad": None,
                "confidence": 1.0, "found": True, "bin_id": "sort_bin_bolt_a", "plane_z_m": 0.10,
                "in_view": True, "u": 400.0, "v": 300.0, "area_px": 900}]
        return table, obs

    def test_close_invalidates_before_join_and_late_inputs_cannot_revive(self):
        import sys
        from unittest import mock

        from eyetoarm.logistics.place_target import resolve_place_target

        events = []
        state = ptr.PlaceTargetState()
        provider = ptr.make_provider(state, ptr.load_layout(ptr.DEFAULT_LAYOUT, ROOT), resolve=resolve_place_target)
        table, obs = self._bolt_a_inputs()
        state.on_clock_ns(self.NOW)
        state.on_table(table)
        state.on_observations(None, obs)
        before = provider("BOLT_A")
        self.assertIsNotNone(before.target, before.reason)   # 닫기 전에는 유효한 TABLE 목표
        self.assertEqual(before.target.generation, self.GEN)

        def join(timeout_s=None):
            # spin 스레드를 기다리는 순간: 이미 비워져 있어야 공급자가 그 사이 낡은 목표를 내지 않는다
            events.append(("join", state.snapshot(), state.dead, provider("BOLT_A").reason))

        rx = object.__new__(ptr.PlaceTargetRosInput)
        rx.state = state
        rx._closed = False
        rx.spin_error = None
        rx._context = object()
        rx._thread = SimpleNamespace(join=join)
        rx._executor = SimpleNamespace(shutdown=lambda timeout_sec=None: events.append(("executor.shutdown",)))
        rx._node = SimpleNamespace(destroy_node=lambda: events.append(("destroy_node",)))
        fake_rclpy = SimpleNamespace(shutdown=lambda context=None: events.append(("rclpy.shutdown", context)))

        with mock.patch.dict(sys.modules, {"rclpy": fake_rclpy}):
            rx.close(0.5)
            rx.close(0.5)                      # 두 번째는 아무것도 하지 않음

        self.assertEqual([e[0] for e in events], ["join", "executor.shutdown", "destroy_node", "rclpy.shutdown"])
        _, at_join_snapshot, at_join_dead, at_join_reason = events[0]
        self.assertEqual(at_join_snapshot, (None, [], None))
        self.assertIsNotNone(at_join_dead)
        self.assertEqual(at_join_reason, "PLACE_CLOCK_MISSING")
        self.assertIs(events[-1][1], rx._context)

        # 닫힌 뒤: 스냅샷 없음, 공급자는 닫힘 쪽
        self.assertEqual(state.snapshot(), (None, [], None))
        after = provider("BOLT_A")
        self.assertEqual((after.target, after.reason), (None, "PLACE_CLOCK_MISSING"))

        # 늦게 온 시계·표·관측(close 중 spin이 마지막으로 돌린 콜백)도 되살리지 못함
        rx.handle_clock(SimpleNamespace(clock=SimpleNamespace(sec=self.NOW // 1_000_000_000 + 1, nanosec=0)))
        entry = SimpleNamespace(**table["entries"][0])
        rx.handle_table(SimpleNamespace(publish_stamp_ns=table["publish_stamp_ns"], entries=[entry]))
        rx.handle_observations(SimpleNamespace(data=json.dumps({"stamp_ns": self.NOW, "observations": obs})))
        state.on_clock_ns(self.NOW + 2_000_000_000)
        state.on_table(table)
        state.on_observations(None, obs)
        self.assertEqual(state.snapshot(), (None, [], None))
        late = provider("BOLT_A")
        self.assertEqual((late.target, late.reason), (None, "PLACE_CLOCK_MISSING"))

        # spin 스레드가 close 뒤에 끝나도(정상 종료 경로) 오류로 남지 않고 비운 상태 그대로
        rx._executor = SimpleNamespace(spin_once=lambda timeout_sec: None)
        rx._context = SimpleNamespace(ok=lambda: True)
        rx._spin()
        self.assertIsNone(rx.spin_error)
        self.assertEqual(state.snapshot(), (None, [], None))
