#!/usr/bin/env python3
"""9 × 9 m 물류창고(랙 3줄) SLAM 후보 지도 검사기 — 읽기 전용 (D, 2026-12-07, 미리보기 단계; 2026-12-08 _workspace → evaluation/logistics/map_coords/warehouse_slam_v0 로 옮김).

대상 월드: simulation/rack_preview/worlds/sort_warehouse_racks.sdf (world 이름 sort_cell).
좌표: world = 팔 받침 base_link 원점. 창고 좌표 c(옛 12 × 10 m 강의실 좌표와 같은 원점·축) → world:
      x_w = y_c − 2.975, y_w = −x_c.  방 안쪽 벽(충돌 면): world x −6.975(뒤)·2.025(앞), y +4.5(왼쪽)·−4.5(오른쪽).

재사용: scripts/d_map_warehouse.py 의 read_map·face_estimate·map_lidar_z·MIN_LINES/MIN_RATIO(§5.4 「지도 = 월드」 방법과 같음),
        scripts/b_layout_clearance.py 의 Slicer(월드 겉모양을 라이다 높이에서 자름, gpu_lidar 는 visual 을 봄).
지도 파일(.yaml/.pgm)은 읽기만 함. 아무 파일도 쓰지 않음(--json 을 주면 그 경로 하나만 씀).

    source /opt/ros/jazzy/setup.bash   # (numpy·yaml·cv2 만 필요, ROS 는 필요 없음)
    # 1) 월드 면 값 표가 지금 월드 단면과 같은지(지도 없이) — 0.04·0.06 m 두 높이
    .venv/bin/python evaluation/logistics/map_coords/warehouse_slam_v0/qa/check_warehouse_map.py faces
    # 2) 후보 지도 판정
    .venv/bin/python evaluation/logistics/map_coords/warehouse_slam_v0/qa/check_warehouse_map.py check --map <후보>.yaml [--tol 0.03] [--json out.json]

판정 (종료 코드 0 PASS / 1 FAIL / 2 NOT_JUDGED):
  A. 머리: 해상도 = 0.025(D v1 과 같음, --res 로 바꿈), 지도 범위가 방 안쪽(+0.10 m)을 다 덮음, 크기·원점 기록. lidar_z 머리 주석 있으면 그 높이 표,
     없으면 저장소 로봇 라이다 높이(SENSOR_FRAMES) 표로 보고 경고.
  B. 「지도 = 월드」(설계 §5.4, 기준 0.03 m): 벽 모서리 4곳 + 벨트 받침 상류 끝 모서리 + 충전 하우징 앞면(y 만).
  C. 자유/미관측(기록, 기준 없음 → WARN 만): 방 안쪽에서 고정물 둘레 0.10 m 를 뺀 바닥 칸 중 free·occupied·unknown 비율.
     unknown > 10 % 또는 occupied > 2 % 이면 WARN(설계 기준이 없으므로 FAIL 아님).
  D. 랙 하부(기록 + 필수 경고): 라이다 평면(0.04~0.06 m)에는 랙 기둥(0.07 m 각, 랙마다 6개)만 걸리고 빔(z ≥ 0.10)·선반은 안 보임.
     → 랙 바닥 0.70 × 4.00 안이 지도에서 free 로 나오는 것이 「정상 지도」이며, 이것은 「지나갈 수 있음」이 아님.
     기둥 18개 중 점유로 찍힌 수(PASS 기준: 모두)와 랙 바닥 안 free 비율을 보고하고, keepout 마스크 필요를 항상 WARN 으로 적음.
"""
import argparse
import json
import math
import sys
from pathlib import Path

def _repo_root(start):
    """저장소 루트 = scripts/d_map_warehouse.py 가 있는 가장 가까운 상위 폴더(폴더를 옮겨도 깊이에 기대지 않음)."""
    for p in Path(start).resolve().parents:
        if (p / "scripts" / "d_map_warehouse.py").is_file():
            return p
    raise SystemExit(f"저장소 루트(scripts/d_map_warehouse.py)를 {start} 위에서 찾지 못함")


ROOT = _repo_root(__file__)
sys.path.insert(0, str(ROOT / "scripts"))
import d_map_warehouse as D          # noqa: E402  read_map, face_estimate, map_lidar_z, MIN_LINES, MIN_RATIO, LIDAR_Z

WORLD = ROOT / "simulation" / "rack_preview" / "worlds" / "sort_warehouse_racks.sdf"
PREVIEW_MODELS = ROOT / "simulation" / "rack_preview" / "models"
RES_EXPECTED = 0.025
INTERIOR = (-6.975, 2.025, -4.5, 4.5)   # world x0, x1, y0, y1 (벽 충돌 안쪽 면)


def c2w(xc, yc):
    return (yc - 2.975, -xc)


# 월드 면 값 (라이다 높이 단면, gpu_lidar 가 보는 visual). 면: (축, 값, 빈 쪽 부호, 읽는 범위)
#  - 벽: 충돌 면에서 노란 걸레받이(두께 0.008, 높이 0~0.15) 만큼 안쪽 → 0.008 m 안쪽 면이 라이다에 보임.
#  - 오른쪽 벽: 셔터(창고 y −3.855~−1.495, 아래 막대 0.024 m 돌출) 구간 world x −6.83~−4.47 은 뺌.
#  - 왼쪽 벽: 충전 하우징 앞 x −6.50~−5.95 은 뺌(가림).  앞벽: 벨트(world y −3.0~3.0)가 가려 벨트 끝 너머만.
#  - 벨트 받침 로봇 쪽 면 x 0.42: 셀 파레트 P1·P2(world y ±0.26~0.74, 다리가 x ≤ 0.40) 를 피해 두 토막.
#  - 벨트 상류 끝(world y −3, 창고 x_c +3): conveyor_belt_long 과 같은 끝 모양 → 높이별로 다름(faces 로 다시 잼).
#  - 충전 하우징 앞면: charging_dock_preview 앞판 x −0.326(모델) → 창고 x −3.926 → world y 3.926.
FACES_04 = {
    "wall_back":   ("x", -6.967, +1, (-4.30, 4.30)),
    "wall_front":  ("x", 2.017, -1, [(-4.30, -3.40), (3.40, 4.30)]),
    "wall_left":   ("y", 4.492, -1, [(-6.80, -6.60), (-5.80, 1.80)]),
    "wall_right":  ("y", -4.492, +1, (-4.30, 1.80)),
    "belt_west":   ("x", 0.42, -1, [(-2.80, -1.00), (1.00, 2.80)]),
    "belt_up_end": ("y", -2.9925, -1, (0.44, 0.66)),
    "charger_front": ("y", 3.926, -1, (-6.42, -6.03)),
}
FACES_06 = {**FACES_04, "belt_up_end": ("y", -3.0025, -1, (0.44, 0.66)), "charger_front": ("y", 3.925, -1, (-6.42, -6.03))}
FACES_BY_Z = {0.04: FACES_04, 0.06: FACES_06}
CORNERS = [
    ("벽 뒤·왼쪽 (창고 −4.5, −4.0)", "wall_back", "wall_left"),
    ("벽 뒤·오른쪽 (창고 4.5, −4.0)", "wall_back", "wall_right"),
    ("벽 앞·왼쪽 (창고 −4.5, 5.0)", "wall_front", "wall_left"),
    ("벽 앞·오른쪽 (창고 4.5, 5.0)", "wall_front", "wall_right"),
    ("벨트 받침 상류 끝 로봇 쪽 (창고 ≈3.0, 3.395)", "belt_west", "belt_up_end"),
    ("충전 하우징 앞면 (창고 x −3.926, y 만)", None, "charger_front"),
]
# 랙: 창고 중심 x −2/0/+2, 바닥 0.70 × 4.00 (y −2.5~1.5), 기둥 0.07 각 at (cx ± 0.31, −2.45/−0.5/1.45)
RACKS = {"A": -2.0, "B": 0.0, "C": 2.0}
UPRIGHTS = [(k, cx + dx, y) for k, cx in RACKS.items() for dx in (-0.31, 0.31) for y in (-2.45, -0.5, 1.45)]
# 자유/미관측 계산에서 뺄 고정물(창고 좌표 사각형 x0,x1,y0,y1) — 둘레 0.10 m 는 코드에서 더함
STATIC_C = [
    (-3.02, 3.02, 3.385, 3.665),                    # 벨트 받침(world x 0.41~0.69 근처)
    (-3.13, -3.01, 3.445, 3.605),                    # 너트 상자
    (-0.74, 0.74, 2.895, 3.375),                     # 셀 파레트 P1·P2 + 팔 받침 주변
    (-0.10, 0.10, 2.875, 3.075),                     # 팔 받침
    (-4.105, -3.30, -3.49, -3.01),                   # 충전 하우징 + 바닥판
    (4.40, 4.50, -3.855, -1.495),                    # 셔터 아래 막대·기둥
] + [(cx - 0.35, cx + 0.35, -2.5, 1.5) for cx in RACKS.values()]


def faces_for(z):
    for k, v in FACES_BY_Z.items():
        if z is not None and abs(k - z) < 1e-6:
            return v
    return None


def _grid(meta, occ_shape):
    import numpy as np
    res = float(meta["resolution"]); ox, oy = float(meta["origin"][0]), float(meta["origin"][1])
    h, w = occ_shape
    xs = ox + (np.arange(w) + 0.5) * res
    ys = oy + (h - np.arange(h) - 0.5) * res
    return xs, ys


def cell_classes(meta, img):
    """free / occupied / unknown (map_server trinary 규칙)."""
    p = (255 - img.astype(float)) / 255.0
    if meta.get("negate", 0):
        p = 1.0 - p
    occ = p > float(meta["occupied_thresh"])
    free = p < float(meta["free_thresh"])
    return free, occ, ~(free | occ)


def rect_mask(xs, ys, x0, x1, y0, y1):
    return (ys[:, None] >= y0) & (ys[:, None] <= y1) & (xs[None, :] >= x0) & (xs[None, :] <= x1)


def c_rect_to_w(r, pad=0.0):
    x0, x1, y0, y1 = r
    wx0, wx1 = y0 - 2.975 - pad, y1 - 2.975 + pad
    wy0, wy1 = -x1 - pad, -x0 + pad
    return wx0, wx1, wy0, wy1


def check(args):
    meta, img, occ = D.read_map(args.map)
    res = float(meta["resolution"]); ox, oy = float(meta["origin"][0]), float(meta["origin"][1])
    h, w = img.shape
    out = {"map": str(args.map), "size": [w, h], "resolution": res, "origin": meta["origin"], "checks": {}}
    ok_all, warns = True, []
    print(f"지도 {args.map}: {w} × {h} 칸, 해상도 {res}, origin {meta['origin']}")
    # A. 머리·범위
    ext = (ox, ox + w * res, oy, oy + h * res)
    need = (INTERIOR[0] - 0.10, INTERIOR[1] + 0.10, INTERIOR[2] - 0.10, INTERIOR[3] + 0.10)
    cover = ext[0] <= need[0] and ext[1] >= need[1] and ext[2] <= need[2] and ext[3] >= need[3]
    res_ok = abs(res - args.res) < 1e-9
    print(f"A 범위 world x {ext[0]:+.3f}~{ext[1]:+.3f}, y {ext[2]:+.3f}~{ext[3]:+.3f}; 방 안쪽+0.10 덮음 {'PASS' if cover else 'FAIL'};"
          f" 해상도 {res} (기준 {args.res}) {'PASS' if res_ok else 'FAIL'}")
    ok_all &= cover and res_ok
    out["checks"]["A"] = {"extent": ext, "cover": cover, "res_ok": res_ok}
    mz = D.map_lidar_z(args.map)
    z = mz if mz is not None else D.LIDAR_Z
    if mz is None:
        warns.append(f"지도 머리에 lidar_z 없음 → 저장소 로봇 라이다 {D.LIDAR_Z:g} m 단면 표로 판정")
    table = faces_for(z)
    if table is None:
        print(f"판정 안 함: 라이다 높이 {z:g} m 단면 표 없음(있는 높이 {sorted(FACES_BY_Z)}). faces 로 재서 FACES_BY_Z 에 넣어야 함")
        print("RESULT NOT_JUDGED")
        return 2
    print(f"   라이다 높이 {z:g} m ({'머리 주석' if mz is not None else '머리 없음, 로봇 값'})")
    # B. 지도 = 월드
    faces = {k: D.face_estimate(meta, occ, a, v, f, s) for k, (a, v, f, s) in table.items()}
    for k, (v, n, n_all) in faces.items():
        a, val = table[k][0], table[k][1]
        d = "못 읽음" if v is None else f"{v:+.3f} (차이 {v - val:+.3f})"
        print(f"B 면 {k:13} {a} 월드 {val:+.4f} 지도 {d}  읽은 줄 {n}/{n_all}")
    rows = []
    for name, fx, fy in CORNERS:
        world = tuple(None if f is None else table[f][1] for f in (fx, fy))
        got = tuple(None if f is None else faces[f][0] for f in (fx, fy))
        if any(f is not None and g is None for f, g in zip((fx, fy), got)):
            rows.append((name, world, got, None, False)); ok_all = False
            print(f"  모서리 {name}: 지도 못 읽음 → FAIL"); continue
        diff = [g - wv for g, wv in zip(got, world) if g is not None]
        dist = math.hypot(*diff); ok = dist <= args.tol; ok_all &= ok
        rows.append((name, world, got, dist, ok))
        print(f"  모서리 {name}: 차이 {', '.join(f'{d:+.3f}' for d in diff)} 거리 {dist:.3f} {'PASS' if ok else 'FAIL'} (기준 {args.tol})")
    out["checks"]["B"] = [{"name": r[0], "world": r[1], "map": r[2], "dist": r[3], "ok": r[4]} for r in rows]
    # C. 자유/미관측
    free, occm, unk = cell_classes(meta, img)
    xs, ys = _grid(meta, img.shape)
    floor = rect_mask(xs, ys, INTERIOR[0] + 0.10, INTERIOR[1] - 0.10, INTERIOR[2] + 0.10, INTERIOR[3] - 0.10)
    for r in STATIC_C:
        floor &= ~rect_mask(xs, ys, *c_rect_to_w(r, 0.10))
    n = int(floor.sum())
    fr = {k: float((m & floor).sum()) / max(n, 1) for k, m in (("free", free), ("occupied", occm), ("unknown", unk))}
    print(f"C 바닥 칸 {n}: free {fr['free']:.1%} occupied {fr['occupied']:.1%} unknown {fr['unknown']:.1%} (기록, 설계 기준 없음)")
    if fr["unknown"] > 0.10:
        warns.append(f"바닥 미관측 {fr['unknown']:.1%} > 10 %")
    if fr["occupied"] > 0.02:
        warns.append(f"바닥 점유(유령 장애물) {fr['occupied']:.1%} > 2 %")
    out["checks"]["C"] = {"cells": n, **fr}
    # D. 랙 하부
    hit = []
    for k, xc, yc in UPRIGHTS:
        wx, wy = c2w(xc, yc)
        m = rect_mask(xs, ys, wx - 0.035 - 0.05, wx + 0.035 + 0.05, wy - 0.035 - 0.05, wy + 0.035 + 0.05)
        hit.append(bool((m & occm).any()))
    rack_free = {}
    for k, cx in RACKS.items():
        m = rect_mask(xs, ys, *c_rect_to_w((cx - 0.35, cx + 0.35, -2.5, 1.5)))
        for _, uxc, uyc in [u for u in UPRIGHTS if u[0] == k]:
            wx, wy = c2w(uxc, uyc)
            m &= ~rect_mask(xs, ys, wx - 0.10, wx + 0.10, wy - 0.10, wy + 0.10)
        rack_free[k] = float((m & free).sum()) / max(int(m.sum()), 1)
    up_ok = all(hit)
    ok_all &= up_ok
    print(f"D 랙 기둥 점유 {sum(hit)}/{len(hit)} {'PASS' if up_ok else 'FAIL'}; 랙 바닥(기둥 둘레 제외) free 비율 "
          + ", ".join(f"{k} {v:.0%}" for k, v in rack_free.items()))
    warns.append("랙 하부: 2D 라이다에는 기둥만 보여 랙 바닥 안이 free 로 나옴(빔 z ≥ 0.10). 이 지도만으로 Nav2 를 쓰면 랙 밑으로 경로가 생길 수 있음 → 랙 keepout 마스크 필요")
    out["checks"]["D"] = {"uprights_hit": sum(hit), "uprights": len(hit), "rack_floor_free": rack_free}
    for wmsg in warns:
        print(f"WARN {wmsg}")
    out["warnings"] = warns
    out["result"] = "PASS" if ok_all else "FAIL"
    print(f"RESULT {out['result']}")
    if args.json:
        Path(args.json).write_text(json.dumps(out, ensure_ascii=False, indent=1, default=float))
    return 0 if ok_all else 1


def faces(args):
    """월드를 각 높이에서 잘라 FACES 표 값과 비교(지도 없이). 차이 0.004 m 넘으면 rc 1."""
    import xml.etree.ElementTree as ET
    import cv2
    import numpy as np
    import b_layout_clearance as B
    orig = B.resolve_uri

    def resolve(uri):        # rack_preview/models 먼저, 없으면 저장소 simulation/models
        p = orig(uri)
        m = __import__("re").match(r"model://([^/]+)(/.*)?", uri.strip())
        if m and (PREVIEW_MODELS / m.group(1)).exists():
            base = PREVIEW_MODELS / m.group(1)
            return base / m.group(2).lstrip("/") if m.group(2) and m.group(2) != "/" else base / "model.sdf"
        return p
    B.resolve_uri = resolve
    wld = ET.parse(WORLD).getroot().find("world")
    rc, res = 0, 0.0025
    for z, table in FACES_BY_Z.items():
        s = B.Slicer(z, "visual")
        for m in wld.findall("model"):
            s.model(m, np.eye(4), m.get("name"))
        for i in wld.findall("include"):
            s.include(i, np.eye(4))
        for msg in s.skipped:
            print(f"  경고 {msg}")
        for name, (axis, val, free, span) in table.items():
            got = []
            for a0, a1 in (span if isinstance(span, list) else [span]):
                x0, x1, y0, y1 = (val - 0.15, val + 0.15, a0, a1) if axis == "x" else (a0, a1, val - 0.15, val + 0.15)
                g = np.zeros((int(round((y1 - y0) / res)), int(round((x1 - x0) / res))), np.uint8)
                px = lambda p: [int(round((p[0] - x0) / res)), int(round((p[1] - y0) / res))]  # noqa: E731
                for poly in s.polys:
                    cv2.fillConvexPoly(g, cv2.convexHull(np.array([px(p) for p in poly], np.int32)), 255)
                for segs in s.meshes:
                    g |= B.fill_closed(segs, g.shape, px)
                lines = g > 0 if axis == "x" else (g > 0).T
                lo = x0 if axis == "x" else y0
                for row in lines:
                    idx = np.where(row)[0]
                    if idx.size:
                        got.append(lo + (idx.min() if free < 0 else idx.max() + 1) * res)
            if not got:
                print(f"z {z:g} {name:13} 단면에 면 없음 FAIL"); rc = 1; continue
            med = float(np.median(got)); ok = abs(med - val) <= 0.004
            rc |= 0 if ok else 1
            print(f"z {z:g} {name:13} 표 {val:+.4f} 단면 {med:+.4f} 차이 {med - val:+.4f} {'OK' if ok else 'DIFF'}")
    print("RESULT", "OK" if rc == 0 else "DIFF")
    return rc


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("check")
    c.add_argument("--map", required=True)
    c.add_argument("--tol", type=float, default=0.03)
    c.add_argument("--res", type=float, default=RES_EXPECTED)
    c.add_argument("--json", default=None, help="판정 결과 JSON 을 이 경로에 씀(선택)")
    sub.add_parser("faces")
    a = ap.parse_args()
    return check(a) if a.cmd == "check" else faces(a)


if __name__ == "__main__":
    sys.exit(main())
