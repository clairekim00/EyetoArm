"""#551 4번(로봇 실행 설계 §9.3, A 결정 2026-12-02 「가」): 표가 있을 때 실행기가 판정한 상자와 표 상자의 파레트가
다르면 경고·사건 기록 `bin_mismatch`를 남기고, 세기는 표 상자로 계속한다. 고정 판 이름(파레트 부분 없음)은 비교하지 않는다.

수신기 시험은 test_place_table_538의 가짜(표 콜백 바로 부르기, 실행기 판정 이름 P1-A)를 그대로 쓴다. Gazebo 없음.
"""
from __future__ import annotations

from types import SimpleNamespace as N

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("action_msgs.msg")

import test_place_table_538 as pt  # noqa: E402  (표 줄·수신기·목표 가짜)

from robot_server_package import sort_manager as SM  # noqa: E402

ros = pt.ros          # rclpy 맥락 fixture


def test_pallet_part_of_bin_names():
    """파레트 부분: 실행기 P1-A → P1, 표 P1/sort_bin_bolt_a → P1. 고정 판 이름·빈 이름·None은 None."""
    assert SM.executor_bin_pallet("P1-A") == "P1"
    assert SM.executor_bin_pallet("P2-B") == "P2"
    assert SM.table_bin_pallet("P1/sort_bin_bolt_a") == "P1"
    for name in ("sort_bin_bolt_a", "", None, "-A"):
        assert SM.executor_bin_pallet(name) is None
    for name in ("sort_bin_bolt_a", "", None, "/sort_bin_bolt_a"):
        assert SM.table_bin_pallet(name) is None


def test_same_pallet_records_nothing(ros, tmp_path):
    """실행기 P1-A, 표 P1/sort_bin_bolt_a: 같은 파레트라 bin_mismatch 기록 없음, 표 상자로 1."""
    node, _, events = pt.node_with(tmp_path)
    try:
        pt.table(node)
        assert pt.run_goal(node, "BOLT_A").status == "SUCCEEDED"
        assert pt.sent(node) == [("BOLT_A", "P1/sort_bin_bolt_a", 1, 1)]
        assert pt.events_of(events, "bin_mismatch") == []
    finally:
        node.destroy_node()


def test_other_pallet_records_one_mismatch_and_counts_table_bin(ros, tmp_path):
    """실행기 P1-A, 표 P2/sort_bin_bolt_a: bin_mismatch 1건(종류·두 상자·세대), 개수는 표 상자로 +1."""
    node, _, events = pt.node_with(tmp_path)
    try:
        pt.table(node, BOLT_A={"generation": 3, "pallet": "P2"})
        assert pt.run_goal(node, "BOLT_A", 3).status == "SUCCEEDED"
        assert pt.sent(node) == [("BOLT_A", "P2/sort_bin_bolt_a", 3, 1)]

        (mismatch,) = pt.events_of(events, "bin_mismatch")
        assert (mismatch["part_class"], mismatch["executor_bin_id"], mismatch["table_bin_id"],
                mismatch["place_table_generation"]) == ("BOLT_A", "P1-A", "P2/sort_bin_bolt_a", 3)
    finally:
        node.destroy_node()


def test_fixed_names_are_not_compared(ros, tmp_path):
    """실행기가 고정 판 이름(sort_bin_bolt_a)이거나 표 상자에 파레트 부분이 없으면 비교하지 않는다."""
    from eyetoarm_interfaces.msg import PlaceTable, PlaceTableEntry

    # 1) 실행기 고정 판 이름, 표는 P2
    node, backend, events = pt.node_with(tmp_path / "a")
    try:
        backend.placed_bin_id = "sort_bin_bolt_a"
        pt.table(node, BOLT_A={"pallet": "P2"})
        assert pt.run_goal(node, "BOLT_A").status == "SUCCEEDED"
        assert pt.events_of(events, "bin_mismatch") == []
    finally:
        node.destroy_node()

    # 2) 실행기 P1-A, 표 상자 이름에 파레트 부분 없음
    node, _, events = pt.node_with(tmp_path / "b")
    try:
        entries = [N(**{**vars(pt.row("BOLT_A")), "bin_id": "sort_bin_bolt_a"})] + pt.rows()[1:]
        node._on_place_table(PlaceTable(publish_stamp_ns=1, entries=[PlaceTableEntry(**vars(r)) for r in entries]))
        assert pt.run_goal(node, "BOLT_A").status == "SUCCEEDED"
        assert pt.sent(node) == [("BOLT_A", "sort_bin_bolt_a", 1, 1)]
        assert pt.events_of(events, "bin_mismatch") == []
    finally:
        node.destroy_node()
