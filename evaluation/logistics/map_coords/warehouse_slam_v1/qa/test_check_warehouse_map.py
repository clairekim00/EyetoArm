"""check_warehouse_map.py 자체 시험(합성 지도, 임시 폴더에만 씀). 실제 SLAM 후보는 쓰지 않음.

    .venv/bin/python -m pytest -q evaluation/logistics/map_coords/warehouse_slam_v0/qa/test_check_warehouse_map.py
"""
import importlib.util
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("cwm", HERE / "check_warehouse_map.py")
C = importlib.util.module_from_spec(spec)
spec.loader.exec_module(C)
RES, OX, OY, W, H = 0.025, -7.2, -4.75, 400, 380   # world x −7.2~2.8, y −4.75~4.75


def synth(tmp, shift=(0.0, 0.0), lidar_z=0.06, drop_uprights=False, unknown_floor=False):
    img = np.full((H, W), 205, np.uint8)                       # unknown
    xs = OX + (np.arange(W) + 0.5) * RES
    ys = OY + (H - np.arange(H) - 0.5) * RES
    X, Y = np.meshgrid(xs, ys)
    t = C.FACES_BY_Z[lidar_z]
    x0, x1 = t["wall_back"][1], t["wall_front"][1]
    y0, y1 = t["wall_right"][1], t["wall_left"][1]
    inside = (X > x0) & (X < x1) & (Y > y0) & (Y < y1)
    img[inside] = 254
    if unknown_floor:
        img[inside & (X > -3.0) & (X < -1.0)] = 205
    wall = (~inside) & (X > x0 - 0.1) & (X < x1 + 0.1) & (Y > y0 - 0.1) & (Y < y1 + 0.1)
    img[wall] = 0
    def occ_rect(a, b, c, d):
        img[(X >= a) & (X <= b) & (Y >= c) & (Y <= d)] = 0
    occ_rect(0.42, 0.69, t["belt_up_end"][1], 3.0)            # 벨트 받침
    occ_rect(-6.465, -5.985, t["charger_front"][1], 4.105)    # 충전 하우징
    if not drop_uprights:
        for _, xc, yc in C.UPRIGHTS:
            wx, wy = C.c2w(xc, yc)
            occ_rect(wx - 0.035, wx + 0.035, wy - 0.035, wy + 0.035)
    p = Path(tmp)
    with open(p / "m.pgm", "wb") as f:
        f.write(f"P5\n# lidar_z={lidar_z}\n{W} {H}\n255\n".encode() + img.tobytes())
    (p / "m.yaml").write_text(f"image: m.pgm\nmode: trinary\nresolution: {RES}\norigin: [{OX + shift[0]}, {OY + shift[1]}, 0.0]\n"
                              "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
    return p / "m.yaml"


def run(path, **kw):
    return C.check(SimpleNamespace(map=str(path), tol=0.03, res=0.025, json=kw.get("json")))


class T(unittest.TestCase):
    def test_good_map_passes(self):
        import json
        for z in (0.04, 0.06):
            with tempfile.TemporaryDirectory() as d:
                j = Path(d) / "r.json"
                self.assertEqual(run(synth(d, lidar_z=z), json=str(j)), 0)
                r = json.loads(j.read_text())
                self.assertEqual(r["checks"]["D"]["uprights_hit"], 18)
                # 합성 지도는 랙 바닥 안을 free 로 둠 = 실제 2D 라이다 지도와 같은 모양 → 경고가 늘 나와야 함
                self.assertTrue(all(v > 0.9 for v in r["checks"]["D"]["rack_floor_free"].values()))
                self.assertTrue(any("keepout" in w for w in r["warnings"]))

    def test_origin_shift_fails(self):
        with tempfile.TemporaryDirectory() as d:
            self.assertEqual(run(synth(d, shift=(0.05, 0.0))), 1)

    def test_missing_uprights_fails(self):
        with tempfile.TemporaryDirectory() as d:
            self.assertEqual(run(synth(d, drop_uprights=True)), 1)

    def test_unknown_lidar_height_not_judged(self):
        with tempfile.TemporaryDirectory() as d:
            y = synth(d, lidar_z=0.06)
            pgm = y.parent / "m.pgm"
            pgm.write_bytes(pgm.read_bytes().replace(b"lidar_z=0.06", b"lidar_z=0.09"))
            self.assertEqual(run(y), 2)

    def test_unknown_floor_is_warning_not_fail(self):
        with tempfile.TemporaryDirectory() as d:
            y = synth(d, unknown_floor=True)
            j = Path(d) / "r.json"
            self.assertEqual(run(y, json=str(j)), 0)
            import json
            r = json.loads(j.read_text())
            self.assertGreater(r["checks"]["C"]["unknown"], 0.10)
            self.assertTrue(any("미관측" in w for w in r["warnings"]))


if __name__ == "__main__":
    unittest.main()
