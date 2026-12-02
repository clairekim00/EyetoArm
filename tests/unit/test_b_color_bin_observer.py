"""B 색 상자 관측(`scripts/b_color_bin_observer.py`) — ROS 없이 합성 영상으로."""
import importlib.util
import unittest
from pathlib import Path

import cv2
import numpy as np

_SPEC = importlib.util.spec_from_file_location(
    "b_color_bin_observer", Path(__file__).resolve().parents[2] / "scripts" / "b_color_bin_observer.py")
ob = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(ob)

# D 지도·좌표 상세설계 §7.3 BinObservation 안의 필드 + B가 덧붙인 확인용 필드(파일 머리 설명)
FIELDS = {"stamp_ns", "frame_id", "camera", "color", "part_class", "slot_id", "generation", "center_m", "top_z_m",
          "yaw_rad", "confidence", "found", "bin_id", "u", "v", "area_px", "plane_z_m"}


def hsv_image(hsv, box=None, size=(720, 960)):
    """회색 바탕. box=(u0, v0, u1, v1)이면 그 칸을 HSV 색으로 칠함."""
    img = np.full((*size, 3), 128, np.uint8)
    if box:
        bgr = cv2.cvtColor(np.uint8([[hsv]]), cv2.COLOR_HSV2BGR)[0, 0].tolist()
        img[box[1]:box[3], box[0]:box[2]] = bgr
    return img


class ColorBinObserverTest(unittest.TestCase):
    def test_selftest_projection_within_1cm(self):
        self.assertEqual(ob.selftest(), 0)

    def test_fields_and_not_found(self):
        out = ob.observe(hsv_image(None), ob.DEFAULT_TABLE, stamp_ns=7)
        self.assertEqual(len(out), 3)
        for o in out:
            self.assertEqual(set(o), FIELDS)
            self.assertFalse(o["found"])
            self.assertIsNone(o["center_m"])
            self.assertEqual(o["confidence"], 0.0)
            self.assertEqual((o["stamp_ns"], o["frame_id"], o["camera"]), (7, "world", "overview_cam"))

    def test_belt_green_is_not_a_bin(self):
        # 벨트 초록 H 68~69·S 151~156(COLOR_HSV 주석)은 초록 상자로 잡지 않음
        self.assertIsNone(ob.find_color(hsv_image((68, 153, 160), (300, 300, 500, 450)), "green"))
        self.assertIsNotNone(ob.find_color(hsv_image((74, 104, 190), (300, 300, 500, 450)), "green"))

    def test_small_blob_ignored(self):
        self.assertIsNone(ob.find_color(hsv_image((105, 131, 170), (100, 100, 110, 110)), "blue"))   # 100 px < 200

    def test_center_pixel_of_blob(self):
        u, v, area = ob.find_color(hsv_image((18, 140, 140), (400, 200, 440, 260)), "orange")
        self.assertAlmostEqual(u, 419.5, delta=0.6)
        self.assertAlmostEqual(v, 229.5, delta=0.6)
        self.assertGreater(area, 2000)

    def test_table_generation_and_unknown_color(self):
        table = {"BOLT_A": ("blue", "bin_x", 4, "STORE_1"), "BOLT_B": ("purple", "bin_y", 4, "")}
        out = {o["part_class"]: o for o in ob.observe(hsv_image((105, 131, 170), (300, 300, 500, 450)), table)}
        self.assertTrue(out["BOLT_A"]["found"])
        self.assertEqual((out["BOLT_A"]["generation"], out["BOLT_A"]["slot_id"], out["BOLT_A"]["bin_id"]),
                         (4, "STORE_1", "bin_x"))
        self.assertEqual(len(out["BOLT_A"]["center_m"]), 3)
        self.assertFalse(out["BOLT_B"]["found"])    # 모르는 색은 못 찾음으로


if __name__ == "__main__":
    unittest.main()
