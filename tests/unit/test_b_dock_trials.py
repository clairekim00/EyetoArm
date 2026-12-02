"""B 도킹 반복 시험(`scripts/b_dock_trials.py`)의 오차 계산 — ROS·Gazebo 없이."""
import importlib.util
import math
import unittest
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[2]
_SPEC = importlib.util.spec_from_file_location("b_dock_trials", _ROOT / "scripts" / "b_dock_trials.py")
dt = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(dt)


class DockErrorsTest(unittest.TestCase):
    def test_axes_follow_dock_heading(self):
        # 도킹 방향 π(−x): 로봇이 x로 0.01 덜 들어가고(+x), y로 0.005 → 도킹 방향 왼쪽은 −y
        longi, lat, yaw = dt.dock_errors((0.91, -0.265, math.pi - math.radians(2)), (0.90, -0.27, math.pi))
        self.assertAlmostEqual(longi, -0.010, places=6)
        self.assertAlmostEqual(lat, -0.005, places=6)
        self.assertAlmostEqual(yaw, -2.0, places=6)

    def test_yaw_wraps(self):
        self.assertAlmostEqual(dt.dock_errors((0, 0, -math.pi + 0.01), (0, 0, math.pi))[2], math.degrees(0.01), places=6)

    def test_snap_yaw_uses_square_symmetry(self):
        self.assertAlmostEqual(abs(dt.snap_yaw(0.0, math.pi)), math.pi)
        self.assertAlmostEqual(dt.snap_yaw(math.radians(1), math.pi / 2), math.pi / 2 + math.radians(1))
        self.assertAlmostEqual(dt.snap_yaw(math.radians(-44), 0.0), math.radians(-44))

    def test_within_uses_d_table(self):
        self.assertTrue(dt.within((0.029, -0.019, 2.9), "pallet_dock"))
        self.assertFalse(dt.within((0.0, 0.021, 0.0), "pallet_dock"))     # 옆 ±0.02
        self.assertFalse(dt.within((0.031, 0.0, 0.0), "pallet_dock"))     # 앞뒤 ±0.03
        self.assertFalse(dt.within((0.0, 0.0, 3.1), "pallet_dock"))       # ±3°
        self.assertTrue(dt.within((0.09, 0.09, 9.0), "charger_dock"))
        self.assertIsNone(dt.within((0, 0, 0), "other_dock"))


class ParseTest(unittest.TestCase):
    def test_gz_pose_output(self):
        # 2026-12-02 Gazebo Harmonic 실제 출력 모양(SDF 경고 줄에도 숫자가 있음)
        text = ("Requesting state for world [b_nav_test]...\n\n"
                "Warning [Utils.cc:132] [/sdf/model[@name=\"amr_lowdeck\"]/link[@name=\"base_link\"]/sensor"
                "[@name=\"lidar\"]/gz_frame_id:<data-string>:L147]: XML Element[gz_frame_id] ...\n"
                "Model: [46]\n  - Name: amr1\n  - Pose [ XYZ (m) ] [ RPY (rad) ]:\n"
                "    [2.991720 0.997700 0.000000]\n    [-0.000000 0.000000 0.014436]\n")
        x, y, yaw = dt.parse_gz_pose(text)
        self.assertAlmostEqual(x, 2.99172)
        self.assertAlmostEqual(y, 0.9977)
        self.assertAlmostEqual(yaw, 0.014436)

    def test_gz_pose_missing(self):
        self.assertIsNone(dt.parse_gz_pose("Unable to find model"))

    def test_docks_yaml_entries(self):
        # D layout.yaml v0 자리 이름(DB-04)
        self.assertEqual(dt.load_dock("CELL_1"), ("pallet_dock", (0.19, -0.50, 1.5708)))
        self.assertEqual(dt.load_dock("CELL_2"), ("pallet_dock", (0.19, 0.50, -1.5708)))
        self.assertEqual(dt.load_dock("CHARGER_1")[0], "charger_dock")

    def test_unknown_dock_is_a_usage_error(self):
        with self.assertRaises(SystemExit):
            dt.main(["--dock", "NO_SUCH_DOCK"])


if __name__ == "__main__":
    unittest.main()
