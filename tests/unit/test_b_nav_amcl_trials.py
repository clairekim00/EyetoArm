"""B 주행 왕복 시험(`b_nav_trials.py`)·AMCL 오차 기록(`b_amcl_accuracy.py`)·공용(`b_gz_truth.py`) 계산 — ROS 없이."""
import importlib.util
import math
import unittest
from pathlib import Path
from types import SimpleNamespace

_SCRIPTS = Path(__file__).resolve().parents[2] / "scripts"


def _load(name):
    spec = importlib.util.spec_from_file_location(name, _SCRIPTS / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


gt = _load("b_gz_truth")
nt = _load("b_nav_trials")
am = _load("b_amcl_accuracy")


class GzTruthTest(unittest.TestCase):
    def test_yaw_of_quaternion(self):
        for yaw in (0.0, 1.0, -2.5, math.pi - 1e-6):
            q = SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
            self.assertAlmostEqual(gt.yaw_of(q), yaw, places=6)

    def test_parse_xyyaw(self):
        self.assertEqual(gt.parse_xyyaw("1.6,0.6,0"), (1.6, 0.6, 0.0))
        with self.assertRaises(ValueError):
            gt.parse_xyyaw("1,2")

    def test_stats(self):
        self.assertEqual(gt.stats([1.0, -3.0, None, 2.0]), (-3.0, 2.0, 0.0, 3.0))
        self.assertIsNone(gt.stats([None]))


class NavTrialsTest(unittest.TestCase):
    def test_goal_and_amcl_errors(self):
        goal = (1.0, 0.0, math.pi / 2)                    # 목표는 +y를 봄
        truth = (1.0, 0.1, math.pi / 2 + math.radians(5))  # 0.1 m 더 감(앞), 5° 왼쪽
        amcl = (0.98, 0.1, math.pi / 2)                   # 정답보다 x −0.02 (정답 방향 95° 기준으로 나눔)
        row = nt.goal_row(truth, goal, amcl)
        self.assertAlmostEqual(row["goal_long_mm"], 100.0, places=1)
        self.assertAlmostEqual(row["goal_lat_mm"], 0.0, places=1)
        self.assertAlmostEqual(row["goal_yaw_deg"], 5.0, places=2)
        self.assertTrue(row["goal_within"])
        th = math.pi / 2 + math.radians(5)
        self.assertAlmostEqual(row["amcl_long_mm"], round(-0.02 * math.cos(th) * 1000, 1))   # +1.7: 거의 옆
        self.assertAlmostEqual(row["amcl_lat_mm"], round(0.02 * math.sin(th) * 1000, 1))     # +19.9: 왼쪽
        self.assertAlmostEqual(row["amcl_yaw_deg"], -5.0, places=2)

    def test_tf_error_columns(self):
        row = nt.goal_row((1.0, 0.0, 0.0), (1.0, 0.0, 0.0), None, (1.01, -0.02, 0.0))
        self.assertEqual((row["tf_long_mm"], row["tf_lat_mm"], row["tf_yaw_deg"]), (10.0, -20.0, 0.0))
        self.assertNotIn("tf_long_mm", nt.goal_row((0, 0, 0), (0, 0, 0), None, None))

    def test_goal_outside_nav2_tolerance(self):
        self.assertFalse(nt.goal_row((0.3, 0.0, 0.0), (0.0, 0.0, 0.0), None)["goal_within"])   # 0.30 > 0.25 m
        self.assertFalse(nt.goal_row((0.0, 0.0, 0.3), (0.0, 0.0, 0.0), None)["goal_within"])   # 0.3 > 0.25 rad

    def test_missing_truth_or_amcl(self):
        self.assertEqual(nt.goal_row(None, (0, 0, 0), (0, 0, 0)), {})
        self.assertNotIn("amcl_long_mm", nt.goal_row((0, 0, 0), (0, 0, 0), None))

    def test_summary_counts_only_succeeded(self):
        rows = [{"status": "SUCCEEDED", "goal_long_mm": 10.0}, {"status": "ABORTED", "goal_long_mm": 999.0}]
        text = nt.summarize(rows)
        self.assertIn("도착 1/2", text)
        self.assertNotIn("999", text)


class AmclAccuracyTest(unittest.TestCase):
    def test_sample_row(self):
        row = am.sample_row((2.0, 1.0, math.pi), (1.97, 1.04, math.pi - math.radians(1)), True)
        # 정답 방향 −x: AMCL x −0.03 → 앞 +30 mm, y +0.04 → 왼쪽은 −y라 옆 −40 mm
        self.assertAlmostEqual(row["amcl_long_mm"], 30.0, places=1)
        self.assertAlmostEqual(row["amcl_lat_mm"], -40.0, places=1)
        self.assertAlmostEqual(row["amcl_dist_mm"], 50.0, places=1)
        self.assertAlmostEqual(row["amcl_yaw_deg"], -1.0, places=2)
        self.assertTrue(row["still"])

    def test_tf_columns_and_missing_tf(self):
        row = am.sample_row((0.0, 0.0, 0.0), (0.1, 0.0, 0.0), False, (0.003, 0.004, 0.0))
        self.assertEqual((row["tf_dist_mm"], row["amcl_dist_mm"]), (5.0, 100.0))
        self.assertIsNone(am.sample_row((0, 0, 0), (0, 0, 0), False)["tf_dist_mm"])

    def test_summary_splits_still(self):
        rows = [am.sample_row((0, 0, 0), (0.01, 0, 0), True), am.sample_row((0, 0, 0), (0.2, 0, 0), False)]
        text = am.summarize(rows)
        self.assertIn("멈춤 표본 1", text)
        self.assertIn("전체 표본 2", text)


if __name__ == "__main__":
    unittest.main()
