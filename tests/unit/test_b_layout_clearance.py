"""B 통로 폭 점검(`scripts/b_layout_clearance.py`) — 작은 합성 월드와 실제 강의실 월드로."""
import importlib.util
import math
import tempfile
import unittest
from pathlib import Path

import numpy as np

_ROOT = Path(__file__).resolve().parents[2]
_SPEC = importlib.util.spec_from_file_location("b_layout_clearance", _ROOT / "scripts" / "b_layout_clearance.py")
lc = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(lc)

# 길이 4 m 복도: 벽 두 개가 y = ±0.40 (안쪽 면 ±0.375), 높이 0~0.3. 공중 상자(z 0.5)는 라이다 평면에 안 걸림.
WORLD = """<?xml version="1.0"?><sdf version="1.9"><world name="t">
  <model name="wall_a"><static>true</static><pose>0 0.40 0.15 0 0 0</pose><link name="l">
    <visual name="v"><geometry><box><size>4 0.05 0.3</size></box></geometry></visual>
    <collision name="c"><geometry><box><size>4 0.05 0.3</size></box></geometry></collision></link></model>
  <model name="wall_b"><static>true</static><pose>0 -0.40 0 0 0 0</pose><link name="l"><pose>0 0 0.15 0 0 0</pose>
    <visual name="v"><geometry><box><size>4 0.05 0.3</size></box></geometry></visual></link></model>
  <model name="shelf"><static>true</static><pose>0 0 0.5 0 0 0</pose><link name="l">
    <visual name="v"><geometry><box><size>0.5 0.5 0.1</size></box></geometry></visual></link></model>
</world></sdf>"""


class SliceTest(unittest.TestCase):
    def test_box_slice_is_its_footprint(self):
        poly = lc.slice_convex(*lc.box_solid([0.4, 0.2, 0.3], lc.pose_T("1 2 0.15 0 0 0.5")), 0.08)
        self.assertIsNotNone(poly)
        c = poly.mean(axis=0)
        self.assertAlmostEqual(c[0], 1.0, places=6)
        self.assertAlmostEqual(c[1], 2.0, places=6)
        self.assertIsNone(lc.slice_convex(*lc.box_solid([1, 1, 0.1], lc.pose_T("0 0 0.5 0 0 0")), 0.08))

    def test_mesh_triangle_crossing_plane_gives_segment(self):
        tri = np.array([[[0, 0, 0], [1, 0, 0.2], [0, 1, 0.2]]], float)
        segs = lc.slice_mesh(tri, np.eye(4), np.ones(3), 0.1)
        self.assertEqual(len(segs), 1)
        for p in segs[0]:
            self.assertAlmostEqual(sum(p), 0.5, places=6)    # z = 0.2·(x + y) = 0.1

    def test_required_clearances(self):
        straight, turn = lc.required()
        self.assertAlmostEqual(straight["빈"], 0.15 + lc.PADDING)
        self.assertAlmostEqual(straight["든"], 0.24 + lc.PADDING)
        self.assertAlmostEqual(turn["든"], math.hypot(0.24, 0.24) + lc.PADDING)


class CorridorTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.world = Path(self.tmp.name) / "w.sdf"
        self.world.write_text(WORLD)
        self.bounds = (-2.5, -1.0, 2.5, 1.0)

    def tearDown(self):
        self.tmp.cleanup()

    def test_corridor_fits_empty_not_carrying(self):
        grid, names = lc.occupancy(self.world, 0.08, "visual", self.bounds)
        self.assertEqual(names, ["wall_a", "wall_b"])            # 공중 상자 shelf는 안 걸림
        nodes = {"A": (-1.5, 0.0), "B": (1.5, 0.0)}
        rows, _, _ = lc.analyse(grid, self.bounds, nodes, edges=[("A", "B")])
        r = rows[0]
        # 안쪽 면까지 0.375 m, 격자 오차 ±0.05 안
        self.assertAlmostEqual(r["min_clear_m"], 0.375, delta=0.05)
        self.assertEqual(r["empty"], "OK")
        self.assertEqual(r["carry"], "OK")

    def test_collision_only_sees_collision_elements(self):
        _, names = lc.occupancy(self.world, 0.08, "collision", self.bounds)
        self.assertEqual(names, ["wall_a"])


class ClassroomTest(unittest.TestCase):
    """실제 강의실 월드·D layout.yaml — 셀 진입로는 파레트를 들면 경계(벨트 프레임 레일 x 0.42)."""

    def test_cell_route_is_tight_when_carrying(self):
        world = _ROOT / "simulation" / "worlds" / "sort_classroom.sdf"
        layout = _ROOT / "config" / "logistics" / "layout.yaml"
        if not world.exists() or not layout.exists():
            self.skipTest("강의실 월드 또는 layout 없음")
        nodes, bounds = lc.load_nodes(layout)
        grid, _ = lc.occupancy(world, 0.08, "visual", bounds)
        rows, turns, _ = lc.analyse(grid, bounds, nodes)
        by = {r["edge"]: r for r in rows}
        self.assertEqual(by["TP_CELL_1→PRE_CELL_1"]["empty"], "OK")
        self.assertNotEqual(by["TP_CELL_1→PRE_CELL_1"]["carry"], "OK")
        self.assertEqual(by["AISLE_R_B→AISLE_M_B"]["carry"], "OK")
        self.assertTrue(all(t["carry"] == "OK" for t in turns))


if __name__ == "__main__":
    unittest.main()
