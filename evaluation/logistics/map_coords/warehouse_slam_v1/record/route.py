#!/usr/bin/env python3
"""warehouse_slam_v1 기록 경로(world 좌표)와 정적 여유·예상 시간. ROS·Gazebo 없이 돔(읽기만).

    .venv/bin/python evaluation/logistics/map_coords/warehouse_slam_v1/record/route.py     # 모두 OK 면 rc 0

보관 run02 경로(_workspace/warehouse_mapping_archive_20261208/.../run02/route.py)를 바탕으로:
  - 오른쪽 안쪽 통로(y −1.0)를 넣음(run02 는 0.04 m 라이다에서 랙 너머가 보여 뺐음). 두 안쪽·두 바깥 통로,
    뒤 통로, 랙 앞 띠, 벨트 뒤(양 끝 포함), 충전소 옆 모서리를 모두 지남.
  - 랙 앞 띠 x 는 −0.85(팔 원점에서 0.85 m: 외접 0.265 + 팔 초기 자세 0.52 + 0.03 보다 큼, 랙 앞면 −1.475 와 0.625 m).
  - 파레트는 매핑 월드에서 뺐으므로(§5.2) 여유 계산에도 없음. 랙 하부 차단 상자는 충돌로 들어감.
  - 고리마다 시작점(START)·같은 경유점으로 돌아와 「되돌아옴 일치」 표본을 만듦.
"""
import math
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[4]
WORLD = HERE / "world" / "sort_warehouse_racks_v1rec.sdf"
PREVIEW_MODELS = ROOT / "simulation" / "rack_preview" / "models"

START = (-2.975, 1.0, 0.0)          # 왼쪽 안쪽 통로, 앞벽(+x) 쪽 봄 (run01·run02 와 같음)
XF, XB, XR = -0.85, -6.15, 1.33     # 랙 앞 띠 / 뒤 통로 / 벨트 뒤 띠
YA, YW, YE_R, YE_L = 1.0, 3.30, -3.75, 3.80
P = {
    "START": START[:2],
    "F_L": (XF, YA), "F_WL": (XF, YW), "B_WL": (XB, YW), "B_L": (XB, YA),
    "F_R": (XF, -YA), "B_R": (XB, -YA), "B_WR": (XB, -YW), "F_WR": (XF, -YW),
    "E_R": (XF, YE_R), "BB_R": (XR, YE_R), "BB_M": (XR, 0.0), "BB_L": (XR, YE_L), "X_L": (XF, YE_L),
}
S = ("spin",)


def g(n):
    return ("go", *P[n], n)


ROUTE = [
    # 고리 1: 왼쪽 안쪽 → 랙 앞 → 왼쪽 바깥(충전소 옆) → 뒤 → 왼쪽 안쪽 → START
    S, g("F_L"), S, g("F_WL"), g("B_WL"), S, g("B_L"), g("START"), S,
    # 고리 2: 랙 앞 띠로 건너 오른쪽 안쪽 통로 → 뒤 → 오른쪽 바깥 → 벨트 상류 끝 → 벨트 뒤 → 하류 끝 → 왼쪽 바깥 앞 → START
    g("F_L"), g("F_R"), S, g("B_R"), S, g("B_WR"), S, g("F_WR"), g("E_R"), g("BB_R"), S, g("BB_M"), S,
    g("BB_L"), S, g("X_L"), g("F_WL"), g("F_L"), g("START"), S, ("face", START[2]),
]


def est_time(rt, v=0.25):
    x, y, yaw = START
    t = dist = 0.0
    n_spin = 0
    for st in rt:
        if st[0] == "spin":
            t += 2 * math.pi / 0.5 + 1.0
            n_spin += 1
        elif st[0] == "face":
            t += turn_s(st[1] - yaw)
            yaw = st[1]
        else:
            hx, hy = st[1] - x, st[2] - y
            d = math.hypot(hx, hy)
            h = math.atan2(hy, hx)
            t += turn_s(h - yaw) + d / v + 1.5 + 0.5
            dist += d
            x, y, yaw = st[1], st[2], h
    return t, dist, n_spin


def turn_s(a):
    a = abs(math.atan2(math.sin(a), math.cos(a)))
    return a / 0.5 + 1.0 if a > 0.02 else 0.0


R_SPIN = math.hypot(0.20, 0.15) + 0.015   # 외접 + footprint_padding (b_layout_clearance 기준)
ARM_HOME_R = 0.52     # UR5e 초기 자세 링크 원점 최대 수평 반경 0.516 m
ARM_REACH_R = 1.02    # 참고(팔에 명령 안 줌)


def obstacles(res=0.01):
    sys.path.insert(0, str(ROOT / "scripts"))
    import numpy as np
    import b_layout_clearance as B
    orig = B.resolve_uri

    def resolve(uri):
        m = re.match(r"model://([^/]+)(/.*)?", uri.strip())
        if m and (PREVIEW_MODELS / m.group(1)).exists():
            save, B.MODELS = B.MODELS, PREVIEW_MODELS
            try:
                return orig(uri)
            finally:
                B.MODELS = save
        return orig(uri)
    B.resolve_uri, B.RES = resolve, res
    bounds = (-7.2, -4.75, 2.25, 4.75)
    warn, grid = [], None
    for geom, z in [("collision", z) for z in (0.01, 0.03, 0.06, 0.09, 0.12, 0.15)] + [("visual", 0.06)]:
        gz, _ = B.occupancy(str(WORLD), z, geom, bounds, warn)
        grid = gz if grid is None else (grid | gz)
    ys, xs = np.nonzero(grid)
    pts = np.stack([bounds[0] + xs * res, bounds[1] + ys * res], 1)
    return pts, sorted(set(warn))


def seg_dist(pts, a, b):
    import numpy as np
    a, b = np.array(a), np.array(b)
    ab = b - a
    t = np.clip(((pts - a) @ ab) / max(ab @ ab, 1e-12), 0, 1)
    d = np.linalg.norm(pts - (a + t[:, None] * ab), axis=1)
    i = int(d.argmin())
    return float(d[i]), tuple(np.round(pts[i], 2))


def seg_dist_origin(a, b):
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    t = max(0.0, min(1.0, -(ax * dx + ay * dy) / max(dx * dx + dy * dy, 1e-12)))
    return math.hypot(ax + t * dx, ay + t * dy)


def check(rt):
    pts, warn = obstacles()
    rows, ok = [], True
    x, y = START[:2]
    for st in rt:
        if st[0] == "go":
            d, at = seg_dist(pts, (x, y), (st[1], st[2]))
            arm = seg_dist_origin((x, y), (st[1], st[2]))
            good = d - R_SPIN >= 0.03 and arm - R_SPIN - ARM_HOME_R >= 0.03
            ok &= good
            rows.append((f"{st[3]:>5} ({x:+.2f},{y:+.2f})→({st[1]:+.2f},{st[2]:+.2f})", d, at, arm, good))
            x, y = st[1], st[2]
    return rows, ok, warn


def main():
    rows, ok, warn = check(ROUTE)
    print(f"v1 record 경로, 필요 여유 = 외접 {R_SPIN:.3f} m(+0.03), 팔 원점 {R_SPIN + ARM_HOME_R:.3f} m(+0.03)")
    for name, d, at, arm, good in rows:
        print(f"{name:44s} 장애물 {d:6.3f} {str(at):>16s} 여유 {d - R_SPIN:+.3f}  팔 {arm:5.2f} "
              f"(여유 {arm - R_SPIN - ARM_HOME_R:+.2f})  {'OK' if good else 'NG'}")
    for w in warn:
        print(f"경고(못 읽은 형상): {w}")
    t, dist, n = est_time(ROUTE)
    print(f"주행 {dist:.1f} m, 한 바퀴 {n}회, 예상 sim {t / 60:.1f} 분 (RTF 1.0 이면 같은 벽시계 시간)")
    print("RESULT", "OK" if ok else "NG")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
