#!/usr/bin/env python3
"""창고 지도 v1(sort_warehouse_racks_v1) 과 같은 격자의 진입금지(keepout) 마스크 (D QA, 2026-12-08). 운영 Nav2 미연결 후보.

옛 scripts/d_classroom_desk_keepout.py(보관함, 미추적)에 기대지 않고 이 파일만으로 돎. 월드 SDF 는 읽기만 함.
값 0 = keepout, 254 = free (trinary, negate 0). 칸 가운데가 사각형 안(경계 포함, 허용 1e-4 m)이면 keepout. 여유(padding) 없음:
로봇 크기 여유는 Nav2 inflation 몫.

막는 것(월드에서 읽음):
  rack_*      각 랙 link 의 c_underside_block 충돌 상자(외곽 0.70 × 4.00) — 모델·링크·충돌 자세 합성
  belt_rails  conveyor include 자세 + conveyor_belt_compact_6m frame.stl 겉모양 바닥 사각형(받침·옆 레일 전체)
좌표를 B 와 맞춘 뒤에만 넣는 것(--rect 로 줌, 주지 않으면 결과에 PENDING 으로 남김):
  arm_base    팔 받침(UR5e 받침) 발자국
  pallet_*    셀 파레트 접근·도킹 충돌을 고려한 구역

    PY=.venv/bin/python; K=evaluation/logistics/map_coords/warehouse_slam_v1/keepout
    $PY $K/wh_keepout_v1.py build --out <폴더>/sort_warehouse_racks_v1_keepout [--rect arm_base X0 X1 Y0 Y1 ...] [--json r.json]
    $PY $K/wh_keepout_v1.py check --mask <…>.yaml [--map <지도>.yaml] [--json r.json]   # 격자·값·사각형 칸 재확인(파일 안 씀)
"""
import argparse
import json
import math
import struct
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np


def _repo_root(start):
    for p in Path(start).resolve().parents:
        if (p / "simulation" / "rack_preview" / "worlds" / "sort_warehouse_racks.sdf").is_file():
            return p
    raise SystemExit(f"저장소 루트를 {start} 위에서 찾지 못함")


ROOT = _repo_root(__file__)
WORLD = ROOT / "simulation" / "rack_preview" / "worlds" / "sort_warehouse_racks.sdf"
MODELS = ROOT / "simulation" / "rack_preview" / "models"
RES, ORIGIN, SIZE = 0.025, (-7.475, -5.0), (400, 400)   # wh_v1.py BOUNDS 와 같음
OCC, FREE = 0, 254
TOL = 1e-4
MAP_ID = "sort_warehouse_racks_v1"
PENDING = ("arm_base", "pallet_p1", "pallet_p2")


def pose6(text):
    v = [float(s) for s in (text or "0 0 0 0 0 0").split()]
    v += [0.0] * (6 - len(v))
    if abs(v[3]) > 1e-6 or abs(v[4]) > 1e-6:
        raise SystemExit(f"멈춤: roll/pitch 가 0 이 아닌 자세 {v} (2D 합성 안 됨)")
    return v[0], v[1], v[5]


def compose(a, b):
    x, y, t = a
    c, s = math.cos(t), math.sin(t)
    return (x + c * b[0] - s * b[1], y + s * b[0] + c * b[1], t + b[2])


def corners_world(pose, sx, sy, cx=0.0, cy=0.0):
    pts = [compose(pose, (cx + dx, cy + dy, 0.0)) for dx in (-sx / 2, sx / 2) for dy in (-sy / 2, sy / 2)]
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    return min(xs), max(xs), min(ys), max(ys)


def stl_xy_bbox(path):
    d = path.read_bytes()
    n = struct.unpack("<I", d[80:84])[0]
    v = np.frombuffer(d[84:84 + n * 50], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))["v"].reshape(-1, 3)
    return float(v[:, 0].min()), float(v[:, 0].max()), float(v[:, 1].min()), float(v[:, 1].max())


def world_rects():
    root = ET.parse(WORLD).getroot()
    w = root.find("world")
    rects = []
    for m in w.findall("model"):
        name = m.get("name")
        if not name.startswith("rack_"):
            continue
        mp = pose6(m.findtext("pose"))
        for link in m.findall("link"):
            lp = compose(mp, pose6(link.findtext("pose")))
            for c in link.findall("collision"):
                if c.get("name") != "c_underside_block":
                    continue
                sx, sy, _ = (float(s) for s in c.find("geometry/box/size").text.split())
                rects.append({"name": name, "src": "c_underside_block", "rect": corners_world(compose(lp, pose6(c.findtext("pose"))), sx, sy)})
    conv = [i for i in w.findall("include") if i.findtext("uri") == "model://conveyor_belt_compact_6m"]
    if len(conv) != 1:
        raise SystemExit(f"멈춤: conveyor_belt_compact_6m include 가 {len(conv)}개")
    cp = pose6(conv[0].findtext("pose"))
    x0, x1, y0, y1 = stl_xy_bbox(MODELS / "conveyor_belt_compact_6m" / "meshes" / "frame.stl")
    rects.append({"name": "belt_rails", "src": "conveyor include + frame.stl xy bbox",
                  "rect": corners_world(cp, x1 - x0, y1 - y0, (x0 + x1) / 2, (y0 + y1) / 2)})
    if len([r for r in rects if r["name"].startswith("rack_")]) != 3:
        raise SystemExit("멈춤: 랙 c_underside_block 이 3개가 아님")
    return rects


def rasterize(rects):
    w, h = SIZE
    xs = ORIGIN[0] + (np.arange(w) + 0.5) * RES
    ys = ORIGIN[1] + (h - 1 - np.arange(h) + 0.5) * RES      # 0행 = 위
    X, Y = np.meshgrid(xs, ys)
    img = np.full((h, w), FREE, np.uint8)
    for r in rects:
        if "circle" in r:
            cx, cy, rad = r["circle"]
            img[(X - cx) ** 2 + (Y - cy) ** 2 <= (rad + TOL) ** 2] = OCC
            continue
        x0, x1, y0, y1 = r["rect"]
        img[(X >= x0 - TOL) & (X <= x1 + TOL) & (Y >= y0 - TOL) & (Y <= y1 + TOL)] = OCC
    return img


def write(out, img, rects, pending):
    out = Path(out)
    for s in (".pgm", ".yaml"):
        if out.with_suffix(s).exists():
            raise SystemExit(f"멈춤: {out.with_suffix(s)} 가 이미 있음(덮어쓰지 않음)")
    out.parent.mkdir(parents=True, exist_ok=True)
    h, w = img.shape
    head = (f"P5\n# CREATOR: wh_keepout_v1.py {RES:.3f} m/pix\n# keepout candidate for {MAP_ID}: "
            f"{','.join(r['name'] for r in rects)}; pending {','.join(pending) or 'none'}; NOT_SLAM no padding\n{w} {h}\n255\n")
    out.with_suffix(".pgm").write_bytes(head.encode() + img.tobytes())
    out.with_suffix(".yaml").write_text(
        f"# {MAP_ID} 과 같은 격자의 keepout 후보. 0 = keepout. 운영 Nav2 미연결. 미정(B 좌표 협의): {', '.join(pending) or '없음'}\n"
        f"image: {out.with_suffix('.pgm').name}\nmode: trinary\nresolution: {RES}\norigin: [{ORIGIN[0]}, {ORIGIN[1]}, 0.0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")


def read_pgm(path):
    d = Path(path).read_bytes()
    toks, i = [], 0
    while len(toks) < 4:
        while d[i:i + 1].isspace():
            i += 1
        if d[i:i + 1] == b"#":
            i = d.index(b"\n", i) + 1
            continue
        j = i
        while not d[j:j + 1].isspace():
            j += 1
        toks.append(d[i:j])
        i = j
    w, h = int(toks[1]), int(toks[2])
    return np.frombuffer(d[i + 1:i + 1 + w * h], np.uint8).reshape(h, w)


def read_yaml(path):
    import yaml
    return yaml.safe_load(Path(path).read_text())


def check_mask(mask_yaml, rects, map_yaml=None):
    m = read_yaml(mask_yaml)
    res = {"resolution_ok": abs(m["resolution"] - RES) < 1e-9,
           "origin_ok": all(abs(a - b) < 1e-9 for a, b in zip(m["origin"][:2], ORIGIN))}
    img = read_pgm(Path(mask_yaml).parent / m["image"])
    res["size_ok"] = img.shape == (SIZE[1], SIZE[0])
    res["values"] = sorted(int(v) for v in np.unique(img))
    res["values_ok"] = set(res["values"]) <= {OCC, FREE}
    res["rebuild_equal"] = bool(res["size_ok"] and np.array_equal(img, rasterize(rects)))
    # 사각형마다 안쪽 칸 수가 기대(넓이/칸 넓이)와 같은지, 바로 바깥 한 칸은 free 인지
    per = []
    for r in rects:
        if "circle" in r:
            cx, cy, rad = r["circle"]
            cc = int((cx - ORIGIN[0]) / RES)
            rr = SIZE[1] - 1 - int((cy - ORIGIN[1]) / RES)
            per.append({"name": r["name"], "circle": list(r["circle"]), "rect": [cx - rad, cx + rad, cy - rad, cy + rad],
                        "cells": int((rasterize([r]) == OCC).sum()), "all_keepout": bool(img[rr, cc] == OCC)})
            continue
        x0, x1, y0, y1 = r["rect"]
        c0, c1 = math.ceil((x0 - ORIGIN[0]) / RES - 0.5 - 1e-6), math.floor((x1 - ORIGIN[0]) / RES - 0.5 + 1e-6)
        r0, r1 = math.ceil((y0 - ORIGIN[1]) / RES - 0.5 - 1e-6), math.floor((y1 - ORIGIN[1]) / RES - 0.5 + 1e-6)
        rows = slice(SIZE[1] - 1 - r1, SIZE[1] - r0)
        inside = img[rows, c0:c1 + 1]
        per.append({"name": r["name"], "rect": [round(v, 4) for v in r["rect"]], "cells": int(inside.size),
                    "all_keepout": bool((inside == OCC).all())})
    res["rects"] = per
    if map_yaml:
        mm = read_yaml(map_yaml)
        res["map_grid_same"] = (abs(mm["resolution"] - RES) < 1e-9 and all(abs(a - b) < 1e-9 for a, b in zip(mm["origin"][:2], ORIGIN))
                                and read_pgm(Path(map_yaml).parent / mm["image"]).shape == img.shape)
    res["ok"] = bool(res["resolution_ok"] and res["origin_ok"] and res["values_ok"] and res["rebuild_equal"]
                     and all(p["all_keepout"] for p in per) and res.get("map_grid_same", True))
    return res


def ring_free(img, rects):
    """각 사각형 바로 바깥 한 칸 줄이 free 인지(다른 사각형·원과 겹치는 칸은 뺌). 여유 없이 정확히 막았는지 확인."""
    others_all = rasterize(rects)
    out = []
    w, h = SIZE
    for r in rects:
        if "circle" in r:
            cx, cy, rad = r["circle"]
            xs = ORIGIN[0] + (np.arange(w) + 0.5) * RES
            ys = ORIGIN[1] + (h - 1 - np.arange(h) + 0.5) * RES
            X, Y = np.meshgrid(xs, ys)
            d = np.hypot(X - cx, Y - cy)
            ring = (d > rad + TOL) & (d <= rad + RES * 1.5)
        else:
            own = rasterize([r]) == OCC
            grow = own.copy()
            grow[1:, :] |= own[:-1, :]
            grow[:-1, :] |= own[1:, :]
            grow[:, 1:] |= own[:, :-1]
            grow[:, :-1] |= own[:, 1:]
            ring = grow & ~own
        others = rasterize([o for o in rects if o is not r]) == OCC
        ring &= ~others
        out.append({"name": r["name"], "ring_cells": int(ring.sum()), "ring_all_free": bool((img[ring] == FREE).all())})
    return out


def independent(rects):
    """사각형·원 좌표를 다른 근거와 대조(같은 출처를 두 번 읽지 않음). 차이(m)와 기준 0.03 m(지도 = 월드 기준) 판정."""
    by = {r["name"]: r for r in rects}
    out = []
    root = ET.parse(WORLD).getroot().find("world")
    # 랙: 같은 링크의 기둥 충돌 상자 c_upright_* 의 바깥 둘레가 c_underside_block 안에 있고 0.03 m 안으로 닿는지
    for m in root.findall("model"):
        if not m.get("name", "").startswith("rack_") or m.get("name") not in by:
            continue
        mp = pose6(m.findtext("pose"))
        xs, ys = [], []
        for link in m.findall("link"):
            lp = compose(mp, pose6(link.findtext("pose")))
            for c in link.findall("collision"):
                if c.get("name", "").startswith("c_upright_"):
                    sx, sy, _ = (float(v) for v in c.find("geometry/box/size").text.split())
                    x0, x1, y0, y1 = corners_world(compose(lp, pose6(c.findtext("pose"))), sx, sy)
                    xs += [x0, x1]
                    ys += [y0, y1]
        a = by[m.get("name")]["rect"]
        b = (min(xs), max(xs), min(ys), max(ys))
        d = max(abs(u - v) for u, v in zip(a, b))
        inside = a[0] <= b[0] + TOL and b[1] <= a[1] + TOL and a[2] <= b[2] + TOL and b[3] <= a[3] + TOL
        out.append({"name": m.get("name"), "vs": "c_upright_* 바깥 둘레", "other": [round(v, 4) for v in b], "max_diff_m": round(d, 4),
                    "ok": bool(inside and d <= 0.03)})
    # 벨트: 검사기 단면 표(0.06 m)의 바깥 면 belt_west x 0.42·상류 끝 y −3.0025 가 사각형 경계와 0.03 m 안
    if "belt_rails" in by:
        a = by["belt_rails"]["rect"]
        d1, d2 = abs(a[0] - 0.42), abs(a[2] - (-3.0025))
        out.append({"name": "belt_rails", "vs": "QA 단면 belt_west 0.42 / belt_up_end −3.0025 (z 0.06)",
                    "max_diff_m": round(max(d1, d2), 4), "ok": bool(max(d1, d2) <= 0.03 and a[0] <= 0.42 + TOL and a[2] <= -3.0025 + TOL)})
    # 팔 받침: ur_description UR5e base 충돌 메시 수평 반지름(시뮬레이션 형상 근거만. 실제 받침은 미확정)
    if "arm_base" in by and "circle" in by["arm_base"]:
        mesh = Path("/opt/ros/jazzy/share/ur_description/meshes/ur5e/collision/base.stl")
        if mesh.is_file():
            d = mesh.read_bytes()
            if d[:5] == b"solid" and b"facet" in d[:300]:
                v = np.array([[float(t) for t in ln.split()[1:4]] for ln in d.decode().splitlines() if ln.strip().startswith("vertex")])
            else:
                n = struct.unpack("<I", d[80:84])[0]
                v = np.frombuffer(d[84:84 + n * 50], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))["v"].reshape(-1, 3).astype(float)
            rm = float(np.hypot(v[:, 0], v[:, 1]).max())
            cx, cy, rad = by["arm_base"]["circle"]
            dd = max(abs(rad - rm), math.hypot(cx, cy))
            out.append({"name": "arm_base", "vs": f"ur_description ur5e base.stl 반지름 {rm:.5f} (팔 base_link = world 원점, sim_sort_cell)",
                        "max_diff_m": round(dd, 5), "ok": bool(dd <= 0.03), "note": "시뮬레이션 형상 근거만; 실제 받침 규격 미확정"})
        else:
            out.append({"name": "arm_base", "vs": "ur_description 메시 없음", "ok": False})
    # 파레트: 운영 월드 include 자세 + pallet_bolt_ab 윗판 충돌 상자(0.48 × 0.48)
    pm = ROOT / "simulation" / "models" / "pallet_bolt_ab" / "model.sdf"
    top = ET.parse(pm).getroot().find(".//collision[@name='top']")
    tsx, tsy, _ = (float(v) for v in top.find("geometry/box/size").text.split())
    tp = pose6(top.findtext("pose"))
    for inc in root.findall("include"):
        nm = inc.findtext("name")
        if inc.findtext("uri") == "model://pallet_bolt_ab" and nm in by:
            b = corners_world(compose(pose6(inc.findtext("pose")), tp), tsx, tsy)
            a = by[nm]["rect"]
            d = max(abs(u - v) for u, v in zip(a, b))
            out.append({"name": nm, "vs": "운영 월드 include + pallet_bolt_ab top 0.48×0.48", "other": [round(v, 4) for v in b],
                        "max_diff_m": round(d, 4), "ok": bool(d <= 0.03)})
    named = {o["name"] for o in out}
    for r in rects:
        if r["name"] not in named:
            out.append({"name": r["name"], "vs": "독립 근거 없음", "ok": False})
    return out


def parse_extra(items, circles=()):
    rects = [{"name": c[0], "src": "--circle (D/B 협의 좌표)", "circle": tuple(float(x) for x in c[1:])} for c in circles or ()]
    for it in items or ():
        name, *v = it
        rects.append({"name": name, "src": "--rect (B 협의 좌표)", "rect": tuple(float(x) for x in v)})
    return rects


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    for n in ("build", "check"):
        p = sub.add_parser(n)
        p.add_argument("--rect", nargs=5, action="append", metavar=("NAME", "X0", "X1", "Y0", "Y1"))
        p.add_argument("--circle", nargs=4, action="append", metavar=("NAME", "X", "Y", "R"))
        p.add_argument("--json")
        if n == "build":
            p.add_argument("--out", required=True)
        else:
            p.add_argument("--mask", required=True)
            p.add_argument("--map")
    a = ap.parse_args()
    rects = world_rects() + parse_extra(a.rect, a.circle)
    pending = [p for p in PENDING if p not in {r["name"] for r in rects}]
    if a.cmd == "build":
        write(a.out, rasterize(rects), rects, pending)
        res = check_mask(Path(a.out).with_suffix(".yaml"), rects)
    else:
        res = check_mask(a.mask, rects, a.map)
    res["pending"] = pending
    img_now = read_pgm(Path(a.out).with_suffix(".pgm") if a.cmd == "build" else Path(a.mask).parent / read_yaml(a.mask)["image"])
    res["outer_ring"] = ring_free(img_now, rects)
    res["independent"] = independent(rects)
    res["mask_ok"] = res["ok"]
    res["ok"] = bool(res["mask_ok"] and not pending and all(x["ring_all_free"] for x in res["outer_ring"])
                     and all(x["ok"] for x in res["independent"]))
    res["status"] = "OK" if res["ok"] else ("PENDING" if pending else "NG")
    if a.json:
        Path(a.json).write_text(json.dumps(res, ensure_ascii=False, indent=1))
    for p in res["rects"]:
        print(f"  {p['name']:11} world x {p['rect'][0]:+.3f}~{p['rect'][1]:+.3f} y {p['rect'][2]:+.3f}~{p['rect'][3]:+.3f} 칸 {p['cells']} keepout {p['all_keepout']}")
    for x in res["outer_ring"]:
        print(f"  바깥 한 칸 {x['name']:11} {x['ring_cells']} 칸 free {x['ring_all_free']}")
    for x in res["independent"]:
        print(f"  독립 대조 {x['name']:11} {x.get('max_diff_m')} m {'OK' if x['ok'] else 'NG'} ({x['vs']})")
    print(f"값 {res['values']} 다시 만든 것과 같음 {res['rebuild_equal']} 미정 {pending}")
    print("RESULT", res["status"])
    return 0 if res["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
