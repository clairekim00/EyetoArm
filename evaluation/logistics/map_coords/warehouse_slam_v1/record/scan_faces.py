#!/usr/bin/env python3
"""rec.npz 스캔을 Gazebo 정답 자세로 world 점으로 바꿔, 벨트 긴 면(x≈0.42)·상류 끝(y≈−3.0) 근처 점을 셈 (읽기만).

    .venv/bin/python scan_faces.py outputs/warehouse_slam_v1/record/preflight/rec/rec.npz [--json out.json]

판정 기준은 정하지 않음(qa 검사기가 함). 여기서는 「그 자리에 점이 실제로 찍히는지·어느 값에 모이는지」만 보고,
점이 찍힌 자세(서로 다른 위치 수)를 함께 적음.
"""
import json
import math
import sys

import numpy as np

LIDAR_X = 0.19
# 창(world): 벨트 긴 면 로봇 쪽 x 0.30~0.55, |y| ≤ 2.9 · 상류 끝 y −3.15~−2.85, x 0.40~0.72 · 하류 끝(참고) y 2.85~3.15
WIN = {
    "belt_long_face": dict(x=(0.30, 0.55), y=(-2.9, 2.9), axis=0),
    "belt_up_end":    dict(x=(0.40, 0.72), y=(-3.15, -2.85), axis=1),
    "belt_down_end":  dict(x=(0.40, 0.72), y=(2.85, 3.15), axis=1),
}


def world_points(rec, stride=1):
    d = np.load(rec)
    st, sr = d["scan_t"], d["scan_r"]
    amin, inc, rmin, rmax = d["scan_meta"]
    tr = d["truth"]
    order = np.argsort(tr[:, 0])
    tr = tr[order]
    ang = amin + inc * np.arange(sr.shape[1])
    pts, poses = [], []
    for i in range(0, len(st), stride):
        t = st[i]
        j = np.searchsorted(tr[:, 0], t)
        if j <= 0 or j >= len(tr) or tr[j, 0] - tr[j - 1, 0] > 0.2:
            continue
        a = (t - tr[j - 1, 0]) / max(tr[j, 0] - tr[j - 1, 0], 1e-9)
        x = tr[j - 1, 1] + a * (tr[j, 1] - tr[j - 1, 1])
        y = tr[j - 1, 2] + a * (tr[j, 2] - tr[j - 1, 2])
        yaw = tr[j - 1, 3] + a * math.atan2(math.sin(tr[j, 3] - tr[j - 1, 3]), math.cos(tr[j, 3] - tr[j - 1, 3]))
        r = sr[i]
        ok = np.isfinite(r) & (r > rmin) & (r < rmax * 0.999)
        lx, ly = x + LIDAR_X * math.cos(yaw), y + LIDAR_X * math.sin(yaw)
        px = lx + r[ok] * np.cos(yaw + ang[ok])
        py = ly + r[ok] * np.sin(yaw + ang[ok])
        pts.append(np.c_[px, py, np.full(ok.sum(), i)])
        poses.append((i, x, y, yaw))
    return np.vstack(pts), np.array(poses), d


def main():
    rec = sys.argv[1]
    P, poses, d = world_points(rec)
    out = {"rec": rec, "scans": int(len(d["scan_t"])), "lidar_z": float(d["lidar_z"]),
           "scan_world_z": float(d["scan_world_z"]), "faces": {}}
    pose_of = {int(i): (x, y) for i, x, y, _ in poses}
    for name, w in WIN.items():
        m = (P[:, 0] >= w["x"][0]) & (P[:, 0] <= w["x"][1]) & (P[:, 1] >= w["y"][0]) & (P[:, 1] <= w["y"][1])
        q = P[m]
        v = q[:, w["axis"]] if len(q) else np.array([])
        sites = sorted({(round(pose_of[int(k)][0], 1), round(pose_of[int(k)][1], 1)) for k in q[:, 2]}) if len(q) else []
        hist = {}
        if len(v):
            h, e = np.histogram(v, bins=np.arange(w["x" if w["axis"] == 0 else "y"][0],
                                                   w["x" if w["axis"] == 0 else "y"][1] + 0.0251, 0.025))
            hist = {f"{e[k]:+.3f}": int(h[k]) for k in range(len(h)) if h[k]}
        span = (float(q[:, 1 - w["axis"]].min()), float(q[:, 1 - w["axis"]].max())) if len(q) else None
        out["faces"][name] = {"n_points": int(len(q)), "n_scans": int(len(set(q[:, 2]))) if len(q) else 0,
                              "median": float(np.median(v)) if len(v) else None,
                              "p10_p90": [float(np.percentile(v, 10)), float(np.percentile(v, 90))] if len(v) else None,
                              "along_span": span, "n_sites_0.1m": len(sites), "hist_0.025": hist}
        f = out["faces"][name]
        print(f"{name:15s} 점 {f['n_points']:6d} 스캔 {f['n_scans']:5d} 자리 {f['n_sites_0.1m']:3d} "
              f"중앙값 {f['median']} p10~p90 {f['p10_p90']} 다른축 범위 {span}")
        print(f"    분포(0.025 m 칸 시작값: 점수) {hist}")
    if "--json" in sys.argv:
        Path = __import__("pathlib").Path
        Path(sys.argv[sys.argv.index("--json") + 1]).write_text(json.dumps(out, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
