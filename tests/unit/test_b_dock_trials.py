"""B 도킹 반복 시험(`scripts/b_dock_trials.py`)의 오차 계산 — ROS·Gazebo 없이."""
import importlib.util
import math
import tempfile
import unittest
from pathlib import Path
from unittest import mock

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

    def test_gz_pose_ignores_numbers_after_pose(self):
        # #308-6: 자세 뒤에 숫자 든 줄이 붙어도 「Pose」 바로 뒤 두 묶음만 읽음
        text = ("Model: [46]\n  - Name: amr1\n  - Pose [ XYZ (m) ] [ RPY (rad) ]:\n"
                "    [1.5 -2 0.000000]\n    [0 0 -3.1]\n"
                "Warning [Utils.cc:132] something 7 8 9 10 11 12\n")
        self.assertEqual(dt.parse_gz_pose(text), (1.5, -2.0, -3.1))
        self.assertIsNone(dt.parse_gz_pose("1 2 3 4 5 6"))        # 「Pose」 없이 숫자만이면 못 읽음


class DocksYamlTest(unittest.TestCase):
    """#308-7: 실제 설정 값 대신 임시 YAML로 load_dock·main 동작을 시험(배치가 바뀌어도 안 깨짐)."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.docks = Path(self.tmp.name) / "docks.yaml"
        self.docks.write_text("docks:\n"
                              "  SEAT_A: {type: pallet_dock, frame: map, pose: [0.19, -0.5, 1.5708]}\n"
                              "  CHG: {type: charger_dock, frame: map, pose: [1, 2, 0]}\n")

    def tearDown(self):
        self.tmp.cleanup()

    def test_load_dock(self):
        self.assertEqual(dt.load_dock("SEAT_A", self.docks), ("pallet_dock", (0.19, -0.5, 1.5708)))
        self.assertEqual(dt.load_dock("CHG", self.docks)[0], "charger_dock")
        with self.assertRaises(KeyError):
            dt.load_dock("NO_SUCH_DOCK", self.docks)

    def test_unknown_dock_is_a_usage_error(self):
        with self.assertRaises(SystemExit):
            dt.main(["--dock", "NO_SUCH_DOCK", "--docks", str(self.docks)])

    def test_dock_type_conflict_is_a_usage_error(self):
        # #308-4: --dock의 type과 다른 --dock-type → 오류(같으면 통과해 run_ros로 감)
        with self.assertRaises(SystemExit):
            dt.main(["--dock", "SEAT_A", "--docks", str(self.docks), "--dock-type", "charger_dock"])
        with mock.patch.object(dt, "run_ros", return_value=0) as run:
            dt.main(["--dock", "SEAT_A", "--docks", str(self.docks), "--dock-type", "pallet_dock"])
        self.assertEqual(run.call_args.args[1:], ("pallet_dock", (0.19, -0.5, 1.5708)))


class TrialErrorsTest(unittest.TestCase):
    DOCK = (1.0, 0.0, 0.0)

    def test_pallet_reference(self):
        row = dt.trial_errors((1.01, 0.0, 0.0), self.DOCK, "pallet_dock", True, (1.05, 0.0, 0.0), (1.0, 0.0, 0.0))
        self.assertEqual(row["ref_source"], "pallet")
        self.assertAlmostEqual(row["long_mm"], -40.0)                 # 실제 파레트(1.05) 기준
        self.assertAlmostEqual(row["pallet_moved_mm"], 50.0)
        self.assertFalse(row["within"])

    def test_unread_pallet_does_not_fall_back_to_dock(self):
        # #306-2: 파레트 자세를 못 읽은 회차는 도킹 목록 기준으로 바꾸지 않고 비움
        row = dt.trial_errors((1.0, 0.0, 0.0), self.DOCK, "pallet_dock", True, None, (1.0, 0.0, 0.0))
        self.assertEqual(row, {"ref_source": "pallet_unread"})

    def test_dock_reference_and_unread_robot(self):
        self.assertEqual(dt.trial_errors((1.0, 0.0, 0.0), self.DOCK, "pallet_dock", False, None, None)["ref_source"],
                         "dock")
        row = dt.trial_errors(None, self.DOCK, "pallet_dock", False, None, None)
        self.assertEqual(row, {"ref_source": "dock,robot_unread"})


class SummaryTest(unittest.TestCase):
    def test_summary_skips_unmeasured_rows(self):
        # #308-3: 1회차만 오차를 못 재도 2회차부터 요약이 나오고, 못 잰 회차는 따로 셈
        rows = [{"dock_ok": True, "ref_source": "pallet_unread"},
                {"dock_ok": True, "ref_source": "pallet", "long_mm": 5.0, "lat_mm": -3.0, "yaw_deg": 1.0, "within": True},
                {"dock_ok": False}]
        text = dt.summarize(rows)
        self.assertIn("도킹 성공 2/3", text)
        self.assertIn("long_mm: +5.0 ~ +5.0", text)
        self.assertIn("허용 안 1/1", text)
        self.assertIn("오차 못 잼 1회 (pallet_unread)", text)


if __name__ == "__main__":
    unittest.main()
