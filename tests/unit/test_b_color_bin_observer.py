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
          "yaw_rad", "confidence", "found", "bin_id", "u", "v", "area_px", "plane_z_m", "in_view"}
# D layout.yaml (sort_classroom_v1, 셀 x 0.16·윗판 0.100, 2026-12-04) 셀 상자 기준 가운데 — 셀 둘에 같은 색 상자가 둘씩
REFS = {("CELL_1", "BOLT_A"): (0.235, -0.35, 0.14), ("CELL_1", "BOLT_B"): (0.085, -0.35, 0.14),
        ("CELL_2", "BOLT_A"): (0.085, 0.35, 0.14), ("CELL_2", "BOLT_B"): (0.235, 0.35, 0.14),
        ("CELL_NUT", "NUT"): (0.55, 4.87, 0.04)}
HSV = {"BOLT_A": (105, 131, 170), "BOLT_B": (74, 101, 190), "NUT": (18, 140, 140)}


def draw_bins(bins):
    """bins: [((x, y, z 가운데), hsv)] → 상자 윗면 0.16 x 0.12를 바닥 높이(z − 0.04) 평면에 그린 영상."""
    img = hsv_image(None)
    for (cx, cy, cz), hsv in bins:
        z = cz - ob.BIN_HALF_H_M
        corners = [(cx + dx, cy + dy, z) for dx, dy in ((-0.06, -0.08), (0.06, -0.08), (0.06, 0.08), (-0.06, 0.08))]
        px = ob.w_to_image(corners, ob.PROFILE.K, ob.PROFILE.dist, ob.T_W_C).astype(np.int32)
        bgr = cv2.cvtColor(np.uint8([[hsv]]), cv2.COLOR_HSV2BGR)[0, 0].tolist()
        cv2.fillPoly(img, [px], bgr)
    return img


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


class LayoutRefsTest(unittest.TestCase):
    """D 요청 DB-05: (자리, 종류)별 기준 가운데 0.10 m 안에서 찾기."""

    def test_two_same_colour_bins_go_to_their_own_slot(self):
        img = draw_bins([(REFS[k], HSV[k[1]]) for k in REFS if k[0] != "CELL_NUT"])
        out = {(o["slot_id"], o["part_class"]): o for o in ob.observe(img, ob.table_from_refs(REFS), refs=REFS)}
        for key in [k for k in REFS if k[0] != "CELL_NUT"]:
            with self.subTest(key=key):
                o = out[key]
                self.assertTrue(o["found"])
                self.assertLess(np.hypot(o["center_m"][0] - REFS[key][0], o["center_m"][1] - REFS[key][1]), 0.01)
                self.assertAlmostEqual(o["plane_z_m"], 0.100)

    def test_bin_far_from_reference_is_not_found(self):
        moved = (REFS[("CELL_1", "BOLT_A")][0] + 0.15, REFS[("CELL_1", "BOLT_A")][1], REFS[("CELL_1", "BOLT_A")][2])   # 0.15 m > r_match
        img = draw_bins([(moved, HSV["BOLT_A"])])
        o = ob.observe(img, [("BOLT_A", "blue", "", 0, "CELL_1")], refs=REFS)[0]
        self.assertFalse(o["found"])

    def test_nut_bin_in_classroom_is_out_of_view(self):
        o = ob.observe(hsv_image(None), [("NUT", "orange", "", 0, "CELL_NUT")], refs=REFS)[0]
        self.assertFalse(o["in_view"])
        self.assertFalse(o["found"])

    def test_layout_output_is_json(self):
        """--layout 출력이 JSON으로 나가야 함(DB-10 Gazebo: in_view가 numpy bool이라 노드가 관측마다 죽었음)."""
        import json
        img = draw_bins([(REFS[k], HSV[k[1]]) for k in REFS if k[0] != "CELL_NUT"])
        out = ob.observe(img, ob.table_from_refs(REFS), refs=REFS)
        self.assertTrue(all(type(o["in_view"]) is bool for o in out))
        json.dumps({"stamp_ns": 0, "observations": out})

    def test_unknown_slot_falls_back_to_largest_blob(self):
        img = hsv_image((105, 131, 170), (300, 300, 500, 450))
        o = ob.observe(img, [("BOLT_A", "blue", "", 3, "CELL_BOLT_A")], refs=REFS)[0]
        self.assertTrue(o["found"])
        self.assertTrue(o["in_view"])
        self.assertEqual(o["generation"], 3)

    def test_table_from_refs_and_layout_file(self):
        self.assertEqual(len(ob.table_from_refs(REFS)), 5)
        layout = Path(__file__).resolve().parents[2] / "config" / "logistics" / "layout.yaml"
        if not layout.exists():
            self.skipTest("D layout.yaml 없음")
        refs = ob.load_refs(layout)
        for key in [k for k in REFS if k[0] != "CELL_NUT"]:
            self.assertIn(key, refs)


if __name__ == "__main__":
    unittest.main()
