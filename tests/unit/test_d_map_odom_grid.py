"""scripts/d_map_odom_grid.py 시험 (지도·좌표 기능 D, 12/3 odom 중심 지도). Gazebo·ROS 없이 순수 함수만 봄.

test_d_map_warehouse_302.py(이슈 #302)에서 떼어 냄: #302 커밋과 12/3 지도 작업 커밋을 나누기 위함."""
from __future__ import annotations

import importlib.util
import math
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "scripts" / "d_map_warehouse.py"


def load():
    spec = importlib.util.spec_from_file_location("d_map_warehouse_odom_grid_under_test", SCRIPT)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


D = load()


# ---------- odom 중심 지도 (scripts/d_map_odom_grid.py, 12/3 사용자 결정) ----------
def _load_grid():
    import sys
    sys.path.insert(0, str(SCRIPT.parent))
    spec = importlib.util.spec_from_file_location("d_map_odom_grid_under_test", SCRIPT.parent / "d_map_odom_grid.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


G = _load_grid()


class GzPoseStream(unittest.TestCase):
    def test_picks_model_and_stamp(self):
        text = """header {
  stamp {
    sec: 12
    nsec: 500000000
  }
}
pose {
  name: "part_00"
  id: 1
  position {
    x: 9
    y: 9
  }
  orientation {
    z: 0
    w: 1
  }
}
pose {
  name: "amr1"
  id: 2
  position {
    x: -1.5
    y: 2.0
    z: 0
  }
  orientation {
    x: 0
    y: 0
    z: 0.7071067811865476
    w: 0.7071067811865476
  }
}
""".splitlines()
        rows = list(G.parse_gz_pose_stream(text, "amr1"))
        self.assertEqual(len(rows), 1)
        t, x, y, yaw = rows[0]
        self.assertAlmostEqual(t, 12.5)
        self.assertEqual((x, y), (-1.5, 2.0))
        self.assertAlmostEqual(yaw, math.pi / 2)


class OdomGrid(unittest.TestCase):
    def test_interp_pose_wraps_yaw(self):
        import numpy as np
        tr = np.array([[0.0, 0.0, 0.0, 3.1], [1.0, 1.0, 0.0, -3.1]])
        x, y, yaw = G.interp_pose(tr, 0.5)
        self.assertAlmostEqual(x, 0.5)
        self.assertAlmostEqual(abs(yaw), math.pi, places=3)
        self.assertIsNone(G.interp_pose(tr, 2.0))

    def test_wall_lands_in_its_cell(self):
        """정답 자세에서 앞 벽(x = 1.0)을 쏘면 벽을 담는 칸이 점유, 그 앞은 빈 칸."""
        import numpy as np
        res, n = 0.05, 31
        meta = (-math.radians(15), math.radians(1), 0.05, 8.0)
        bx = 1.0 - G.LIDAR[0]
        scans, poses = [], []
        for k in range(3):
            ang = meta[0] + meta[1] * np.arange(n)
            scans.append(1.0 / np.cos(ang))
            poses.append((-G.LIDAR[0], 0.0, 0.0))
        hits, passes = G.accumulate((-1.0, -1.0, 2.0, 1.0), res, scans, poses, meta, 8.0)
        g = G.classify(hits, passes)
        row = int((0.0 + 1.0) / res)
        col_wall = int((1.0 + 1.0) / res)  # x = 1.0 은 칸 [1.0, 1.05) 의 아래 경계
        occ_cols = sorted(set(np.where(g[row] == 100)[0]))
        self.assertTrue(set(occ_cols) <= {col_wall - 1, col_wall})
        self.assertEqual(g[row, int((0.5 + 1.0) / res)], 0)
        self.assertGreater(bx, 0)

    def test_max_range_drops_far_beams(self):
        import numpy as np
        meta = (0.0, 0.01, 0.05, 8.0)
        hits, passes = G.accumulate((-1.0, -1.0, 6.0, 1.0), 0.05, [np.array([5.0])], [(0.0, 0.0, 0.0)], meta, 3.0)
        self.assertEqual(hits.sum(), 0)
        self.assertEqual(passes.sum(), 0)

    def test_write_map_reads_back(self):
        import numpy as np
        g = np.array([[100, 0, -1], [0, 0, 100]], dtype=np.int16)
        with tempfile.TemporaryDirectory() as d:
            pgm, yml = G.write_map(Path(d) / "m", g, 0.05, (-1.0, -2.0))
            meta, img, occ = D.read_map(str(yml))
            self.assertEqual(D.pgm_to_grid(meta, img).tolist(), g.reshape(-1).tolist())
            self.assertEqual(meta["origin"][:2], [-1.0, -2.0])


    def test_write_map_header_note(self):
        """.pgm 머리 주석에 만든 방법(pose·rc·기록 경로)이 남고, 칸 값은 그대로 읽힘."""
        import numpy as np
        g = np.array([[100, 0], [0, -1]], dtype=np.int16)
        with tempfile.TemporaryDirectory() as d:
            pgm, yml = G.write_map(Path(d) / "m", g, 0.025, (0.0, 0.0), "pose=odom rc=(0,0.0125) rec=/x/rec.npz\nextra")
            head = pgm.read_bytes().split(b"\n")[:3]
            self.assertEqual(head[2], b"# pose=odom rc=(0,0.0125) rec=/x/rec.npz extra")
            meta, img, occ = D.read_map(str(yml))
            self.assertEqual(D.pgm_to_grid(meta, img).tolist(), g.reshape(-1).tolist())
        # 로컬 경로는 남기지 않음: 기본은 「부모 폴더/파일 이름」, --rec-label 이 있으면 그것
        self.assertEqual(G.rec_label("/tmp/session/scratch/odom1/rec.npz"), "odom1/rec.npz")
        self.assertEqual(G.rec_label("/tmp/x/rec.npz", "classroom_odom1"), "classroom_odom1")
        # 라이다 높이: 기록에 있으면 그 값, 없으면(옛 기록) 지금 SENSOR_FRAMES
        self.assertEqual(G.rec_lidar_z({"lidar_z": 0.08}), 0.08)
        self.assertEqual(G.rec_lidar_z({}), G.LIDAR[2])


class SpinCenter(unittest.TestCase):
    """제자리 회전 중심 rc 보정(odom 틀): 모델 원점 = odom + (I − R(yaw))·rc."""

    def test_spin_correct_shape(self):
        rc = (0.0, 0.0125)
        self.assertEqual(G.spin_correct(1.0, 2.0, 0.0, rc), (1.0, 2.0, 0.0))
        x, y, _ = G.spin_correct(0.0, 0.0, math.pi, rc)
        self.assertAlmostEqual(x, 0.0)
        self.assertAlmostEqual(y, 0.025)

    def test_fit_recovers_rc(self):
        import numpy as np
        rc = (0.004, 0.0125)
        start = (-2.975, 1.65, 0.0)
        ts = np.linspace(0, 10, 101)
        yaws = np.linspace(0, 2 * math.pi, 101)
        odom = np.array([(t, 0.0, 0.0, D.wrap(a)) for t, a in zip(ts, yaws)])
        truth = []
        for t, a in zip(ts, yaws):
            x, y, _ = G.spin_correct(0.0, 0.0, a, rc)
            truth.append((t, *D.odom_to_world(start, x, y, a)))
        rec = {"odom": odom, "truth": np.array(truth), "start": np.array(start)}
        fx, fy = G.fit_spin_center(rec)
        self.assertAlmostEqual(fx, rc[0], places=6)
        self.assertAlmostEqual(fy, rc[1], places=6)
        self.assertLess(G.pose_error(rec, (fx, fy), step=1)[0], 1e-9)
        self.assertGreater(G.pose_error(rec, (0.0, 0.0), step=1)[0], 0.02)


if __name__ == "__main__":
    unittest.main()
