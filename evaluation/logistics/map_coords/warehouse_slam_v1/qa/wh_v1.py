#!/usr/bin/env python3
"""창고 지도 v1(sort_warehouse_racks_v1) 기록 검사·교차 확인·지도 빌드 (D QA, 2026-12-08). Gazebo 없이 도는 부분만.

기록(rec.npz)은 읽기만 함. 지도·결과는 --out 으로 준 곳에만 쓰고, 이미 있으면 멈춤(덮어쓰기 없음).
지도 쌓기는 저장소 scripts/d_map_odom_grid.py 의 함수(world_track·interp_pose·fit_spin_center·pose_error·accumulate·classify·
write_map)를 그대로 씀. 판정 기준(벽 4·벨트 받침·충전 하우징 6점, 0.03 m)은 같은 폴더 check_warehouse_map.py 그대로.

    PY=.venv/bin/python; Q=evaluation/logistics/map_coords/warehouse_slam_v1/qa
    $PY $Q/wh_v1.py rec  <rec.npz>                                  # 한 기록의 무결성(스캔·odom·truth 간격, 라이다 높이)
    $PY $Q/wh_v1.py cross <rec1.npz> <rec2.npz> --out outputs/warehouse_slam_v1/qa/cross01
        # rec1 로 회전 중심 rc 를 맞추고 rec2 에 그대로 적용(hold-out) → 두 기록 각각 odom 격자 지도 + 6점 판정(M4)
        # + M2 「되돌아옴 일치」(같은 이름 경유점 odom−정답 ≤ 0.03 m, 두 판 공통 관측 칸 비교, 6점 면 두 기록 차 ≤ 0.03 m)
        # 전체 OK = 기록 무결 + M4 둘 다 + M2. 격자 일치율은 숫자만 보고(커트라인 없음)
    $PY $Q/wh_v1.py build <rec1.npz> <rec2.npz> --cross <cross 폴더>/cross.json --out <폴더>/sort_warehouse_racks_v1
        # cross.json 이 OK(기록 무결·M4 둘 다·M2)일 때만, 그 rc(rec1 에서)로 두 기록을 합쳐 쌓은 0.025 m trinary 지도.
        # 물체를 지도에 따로 칠하지 않음
"""
import argparse
import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np


def _repo_root(start):
    for p in Path(start).resolve().parents:
        if (p / "scripts" / "d_map_odom_grid.py").is_file():
            return p
    raise SystemExit(f"저장소 루트(scripts/d_map_odom_grid.py)를 {start} 위에서 찾지 못함")


HERE = Path(__file__).resolve().parent
ROOT = _repo_root(__file__)
sys.path.insert(0, str(ROOT / "scripts"))
import d_map_odom_grid as G   # noqa: E402

RES = 0.025
# 방 안쪽(world x −6.975~2.025, y −4.5~4.5) + 0.5 m. run02 odomgrid 와 같은 격자(칸 경계가 0.025 배수)
BOUNDS = (-7.475, -5.0, 2.525, 5.0)
MAX_RANGE = 8.0
MAP_ID = "sort_warehouse_racks_v1"
CHECKER = HERE / "check_warehouse_map.py"


def rec_check(path):
    """기록 무결성. 판정은 끊김·높이 기록 유무만(값을 보고 기준을 바꾸지 않음)."""
    r = np.load(path)
    out = {"rec": str(path), "files": sorted(r.files)}
    st = np.asarray(r["scan_t"])
    od = r["odom"][np.argsort(r["odom"][:, 0])]
    tr = r["truth"][np.argsort(r["truth"][:, 0])]
    sr = np.asarray(r["scan_r"])
    dur = float(st[-1] - st[0]) if st.size > 1 else 0.0

    def rate(ts):
        return float((len(ts) - 1) / (ts[-1] - ts[0])) if len(ts) > 1 and ts[-1] > ts[0] else 0.0

    out.update({
        "scans": int(st.size), "scan_hz": rate(st), "scan_max_gap_s": float(np.diff(st).max()) if st.size > 1 else None,
        "beams": int(sr.shape[1]) if sr.ndim == 2 else None,
        "valid_ratio": float(np.isfinite(sr).mean()) if sr.size else 0.0,
        "odom_hz": rate(od[:, 0]), "odom_max_gap_s": float(np.diff(od[:, 0]).max()),
        "truth_hz": rate(tr[:, 0]), "truth_max_gap_s": float(np.diff(tr[:, 0]).max()),
        "duration_s": dur, "start": [float(v) for v in r["start"]],
        "lidar_z": float(r["lidar_z"]) if "lidar_z" in r.files else None,
        "scan_world_z": float(r["scan_world_z"]) if "scan_world_z" in r.files else None,
        "scan_meta": [float(v) for v in r["scan_meta"]],
    })
    ok = (st.size > 0 and out["scan_max_gap_s"] is not None and out["scan_max_gap_s"] <= 0.5
          and out["odom_max_gap_s"] <= 0.5 and out["truth_max_gap_s"] <= 0.5
          and out["lidar_z"] is not None and out["scan_world_z"] is not None
          and abs(out["lidar_z"] - out["scan_world_z"]) <= 0.005
          and st[0] >= od[0, 0] - 0.5 and st[-1] <= od[-1, 0] + 0.5)
    out["ok"] = bool(ok)
    return out


def grids(recs, rc, t_ranges=None):
    """여러 기록을 같은 rc·같은 격자로 쌓은 hits·passes 합."""
    H = W = None
    hits_all = passes_all = None
    n_scans = 0
    for k, p in enumerate(recs):
        r = np.load(p)
        track = G.world_track(r, "odom", rc)
        t0, t1 = (t_ranges[k] if t_ranges else (-np.inf, np.inf))
        scans, poses = [], []
        for t, rr in zip(r["scan_t"], r["scan_r"]):
            if t0 <= t <= t1:
                q = G.interp_pose(track, t)
                if q is not None:
                    scans.append(rr)
                    poses.append(q)
        h, ps = G.accumulate(BOUNDS, RES, scans, poses, tuple(r["scan_meta"]), MAX_RANGE)
        hits_all = h if hits_all is None else hits_all + h
        passes_all = ps if passes_all is None else passes_all + ps
        n_scans += len(scans)
    return hits_all, passes_all, n_scans


def lidar_z_of(recs):
    zs = sorted({float(np.load(p)["lidar_z"]) for p in recs})
    if len(zs) != 1:
        raise SystemExit(f"멈춤: 기록들의 라이다 높이가 다름 {zs}")
    return zs[0]


def write(out, grid, note, comments):
    pgm, yml = G.write_map(out, grid, RES, BOUNDS[:2], note, comments)
    return pgm, yml


def run_checker(yml, json_out):
    p = subprocess.run([sys.executable, str(CHECKER), "check", "--map", str(yml), "--json", str(json_out)],
                       capture_output=True, text=True)
    return p.returncode, p.stdout


def face_evidence(yml, z):
    """6점 판정 면마다 칸줄별 추출 근거: 빈 쪽에서 처음 만난 점유 칸(판정에 쓰는 값)과 band 안 모든 점유 칸.
    벨트 상류 끝처럼 바깥 면과 안쪽 면이 band 안에 함께 있을 때 바깥(기하 정의) 면을 골랐는지 남김."""
    import importlib.util
    spec = importlib.util.spec_from_file_location("cwm", CHECKER)
    C = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(C)
    meta, img, occ = C.D.read_map(str(yml))
    table = C.faces_for(z)
    res = float(meta["resolution"])
    ox, oy = float(meta["origin"][0]), float(meta["origin"][1])
    h, w = occ.shape
    xs = ox + (np.arange(w) + 0.5) * res
    ys = oy + (h - np.arange(h) - 0.5) * res
    out = {}
    for name, (axis, value, free, span) in table.items():
        spans = [span] if isinstance(span[0], (int, float)) else list(span)
        lines = []
        along, across = (ys, xs) if axis == "x" else (xs, ys)
        idx_along = [i for i, v in enumerate(along) if any(a <= v <= b for a, b in spans)]
        idx_across = np.where(np.abs(across - value) <= 0.15)[0]
        for i in idx_along:
            col = occ[i, idx_across] if axis == "x" else occ[idx_across, i]
            hits = [round(float(across[j]), 4) for j, o in zip(idx_across, col) if o]
            if hits:
                first = min(hits) if free < 0 else max(hits)
                lines.append({"at": round(float(along[i]), 4), "first": first, "all": hits})
        firsts = [l["first"] for l in lines]
        est = C.D.face_estimate(meta, occ, axis, value, free, span)
        out[name] = {"axis": axis, "table": value, "free_side": free, "lines_with_hit": len(lines),
                     "first_median": float(np.median(firsts)) if firsts else None,
                     "estimate_used_by_qa": est[0] if est else None,
                     "first_values_hist": {str(v): firsts.count(v) for v in sorted(set(firsts))},
                     "other_surfaces_in_band": sorted({v for l in lines for v in l["all"] if v != l["first"]}),
                     "lines": lines}
    return out


TOL_M = 0.03          # 「지도 = 월드」·되돌아옴 기준(설계 §5.4 0.03 m). 데이터를 보고 바꾸지 않음
REVISIT_R = 0.10      # 경유점 근처 판정 반경(d_map_odom_grid.revisit_table 과 같음)


def load_waypoints(path):
    """기록 경로의 이름 붙은 경유점 P(world). builder 의 route.py 를 읽기만(실행은 모듈 정의뿐)."""
    import importlib.util
    spec = importlib.util.spec_from_file_location("wh_route", path)
    m = importlib.util.module_from_spec(spec)
    sys.dont_write_bytecode = True
    spec.loader.exec_module(m)
    return {k: tuple(v[:2]) for k, v in m.P.items()}


def revisits(rec, P, rc):
    """경유점마다 머문 구간(정답 기준 REVISIT_R 안) 가운데 시각의 odom−정답 (raw·rc 보정). d_map_odom_grid.revisit_table 방식."""
    tr = G.world_track(rec, "truth")
    od_raw = G.world_track(rec, "odom", (0.0, 0.0))
    od_rc = G.world_track(rec, "odom", rc)
    rows = []
    for name, (wx, wy) in P.items():
        idx = np.where(np.hypot(tr[:, 1] - wx, tr[:, 2] - wy) < REVISIT_R)[0]
        if idx.size == 0:
            continue
        for k, grp in enumerate(np.split(idx, np.where(np.diff(idx) > 1)[0] + 1), 1):
            t = tr[grp[len(grp) // 2], 0]
            q = G.interp_pose(tr, t)
            a, b = G.interp_pose(od_raw, t), G.interp_pose(od_rc, t)
            if None in (q, a, b):
                continue
            rows.append({"name": name, "visit": k, "t": round(float(t), 2),
                         "raw": [round(a[0] - q[0], 4), round(a[1] - q[1], 4)], "raw_m": round(math.hypot(a[0] - q[0], a[1] - q[1]), 4),
                         "rc": [round(b[0] - q[0], 4), round(b[1] - q[1], 4)], "rc_m": round(math.hypot(b[0] - q[0], b[1] - q[1]), 4),
                         "dyaw_deg": round(math.degrees(G.dm.wrap(b[2] - q[2])), 3)})
    return rows


def grid_compare(a, b):
    """두 기록 격자 비교. 판정 기준 없이 숫자만(전체 일치율 커트라인 없음). 관측 범위 차이와 분류 차이를 나눔."""
    both = (a != -1) & (b != -1)
    cov_only = int(((a != -1) & (b == -1)).sum()), int(((b != -1) & (a == -1)).sum())

    def near(m):
        g = m.copy()
        g[1:, :] |= m[:-1, :]
        g[:-1, :] |= m[1:, :]
        g[:, 1:] |= m[:, :-1]
        g[:, :-1] |= m[:, 1:]
        g[1:, 1:] |= m[:-1, :-1]
        g[:-1, :-1] |= m[1:, 1:]
        g[1:, :-1] |= m[:-1, 1:]
        g[:-1, 1:] |= m[1:, :-1]
        return g
    oa, ob = (a == 100) & both, (b == 100) & both
    return {
        "cells_known_both": int(both.sum()),
        "coverage_only_rec1": cov_only[0], "coverage_only_rec2": cov_only[1],
        "same_class_ratio_known_both": float((a[both] == b[both]).mean()) if both.any() else None,
        "occ_rec1_known_both": int(oa.sum()), "occ_rec2_known_both": int(ob.sum()),
        "occ_rec1_with_rec2_occ_within_1cell": float((oa & near(b == 100)).sum() / max(int(oa.sum()), 1)),
        "occ_rec2_with_rec1_occ_within_1cell": float((ob & near(a == 100)).sum() / max(int(ob.sum()), 1)),
        "occ_vs_free_conflict_cells": int(((a == 100) & (b == 0)).sum() + ((b == 100) & (a == 0)).sum()),
    }


def guard_new(path):
    if Path(path).exists():
        raise SystemExit(f"멈춤: {path} 가 이미 있음(덮어쓰지 않음)")


def cross(args):
    out = Path(args.out)
    guard_new(out)
    out.mkdir(parents=True)
    res = {"rec1": rec_check(args.rec1), "rec2": rec_check(args.rec2)}
    r1, r2 = np.load(args.rec1), np.load(args.rec2)
    rc1 = G.fit_spin_center(r1, t_to=args.calib_t_to)
    rc2 = G.fit_spin_center(r2, t_to=args.calib_t_to)       # 참고용(판정에는 rc1 만 씀)
    res["rc_from_rec1"] = rc1
    res["rc_from_rec2_reference"] = rc2
    res["rc_diff_m"] = math.hypot(rc1[0] - rc2[0], rc1[1] - rc2[1])
    for name, r in (("rec1", r1), ("rec2", r2)):
        for lab, rc in (("raw", (0.0, 0.0)), ("rc1", rc1)):
            mx, p95, yaw = G.pose_error(r, rc)
            res[f"pose_err_{name}_{lab}"] = {"max_m": mx, "p95_m": p95, "yaw_max_deg": yaw}
    lz = lidar_z_of([args.rec1, args.rec2])
    g = {}
    for name, p in (("rec1", args.rec1), ("rec2", args.rec2)):
        h, ps, n = grids([p], rc1)
        g[name] = G.classify(h, ps)
        note = (f"pose=odom rc=({rc1[0]:.6g},{rc1[1]:.6g}) from rec1 rec={G.rec_label(p)} max_range={MAX_RANGE:g} "
                f"robot={G.ROBOT_MODEL} lidar_z={lz:g} QA_CROSS NOT_FOR_OPS")
        _, yml = write(out / f"{name}_odomgrid", g[name], note, [f"{MAP_ID} 교차 확인용 격자({name}, rc 는 rec1 에서). 운영 지도 아님"])
        rc_, txt = run_checker(yml, out / f"{name}_qa.json")
        (out / f"{name}_qa.txt").write_text(txt)
        res[f"qa_{name}"] = {"rc": rc_, "result": json.loads((out / f"{name}_qa.json").read_text()).get("result")}
        ev = face_evidence(yml, lz)
        (out / f"{name}_face_evidence.json").write_text(json.dumps(ev, ensure_ascii=False, indent=1, default=float))
        res[f"faces_{name}"] = {k: {"table": v["table"], "first_median": v["first_median"], "qa": v["estimate_used_by_qa"],
                                    "lines": v["lines_with_hit"], "other_in_band": v["other_surfaces_in_band"][:6]}
                                for k, v in ev.items()}
    # ---- M2 「되돌아옴 일치」(§5.2): 같은 이름 경유점의 odom − 정답(rc1 보정, rec2 는 hold-out) + 두 기록 판 비교 ----
    m2 = {"waypoints_from": str(args.waypoints), "tol_m": TOL_M, "cell_m": RES}
    P = load_waypoints(args.waypoints)
    rv = {n: revisits(r, P, rc1) for n, r in (("rec1", r1), ("rec2", r2))}
    m2["revisit_rows"] = rv
    names = sorted({x["name"] for v in rv.values() for x in v})
    per = {}
    for n in names:
        rows = [(k, x) for k, v in rv.items() for x in v if x["name"] == n]
        vec = [x["rc"] for _, x in rows]
        spread = max((math.hypot(u[0] - v[0], u[1] - v[1]) for u in vec for v in vec), default=0.0)
        per[n] = {"visits": len(rows), "visits_rec1": sum(1 for k, _ in rows if k == "rec1"), "visits_rec2": sum(1 for k, _ in rows if k == "rec2"),
                  "max_rc_m": max(x["rc_m"] for _, x in rows), "max_raw_m": max(x["raw_m"] for _, x in rows),
                  "same_name_spread_rc_m": round(spread, 4)}
    m2["per_waypoint"] = per
    multi = {n: v for n, v in per.items() if v["visits"] >= 2}
    m2["waypoints_revisited"] = len(multi)
    m2["revisit_max_rc_m"] = max((v["max_rc_m"] for v in per.values()), default=None)
    m2["revisit_max_spread_rc_m"] = max((v["same_name_spread_rc_m"] for v in multi.values()), default=None)
    m2["grid"] = grid_compare(g["rec1"], g["rec2"])
    # 대표 고정 특징: 6점 면을 두 기록에서 따로 읽은 값의 차이(못 읽으면 미달)
    feat = {}
    for k in res["faces_rec1"]:
        u, v = res["faces_rec1"][k]["qa"], res["faces_rec2"][k]["qa"]
        feat[k] = {"rec1": u, "rec2": v, "diff_m": None if None in (u, v) else round(abs(u - v), 4),
                   "ok": None not in (u, v) and abs(u - v) <= TOL_M}
    m2["fixed_features"] = feat
    m2["ok"] = bool(len(multi) > 0 and all(x["rc_m"] <= TOL_M for v in rv.values() for x in v)
                    and all(v["same_name_spread_rc_m"] <= TOL_M for v in multi.values())
                    and all(f["ok"] for f in feat.values()))
    res["M2"] = m2
    res["M4_qa_both_pass"] = bool(res["qa_rec1"]["rc"] == 0 and res["qa_rec2"]["rc"] == 0)
    res["rec_integrity_ok"] = bool(res["rec1"]["ok"] and res["rec2"]["ok"])
    res["rc_policy"] = "rc fit on rec1 only; rec2 is hold-out (rc2 reported for reference, not used)"
    res["ok"] = bool(res["rec_integrity_ok"] and res["M4_qa_both_pass"] and m2["ok"])
    res["rec1_path"], res["rec2_path"] = str(Path(args.rec1).resolve()), str(Path(args.rec2).resolve())
    (out / "cross.json").write_text(json.dumps(res, ensure_ascii=False, indent=1, default=float))
    m2 = res["M2"]
    print(f"rc1 {rc1} (rec2 참고 {rc2}, 차 {res['rc_diff_m']:.4f} m)")
    for n in ("rec1", "rec2"):
        print(f"{n}: 무결성 {res[n]['ok']}, odom−정답 raw 최대 {res[f'pose_err_{n}_raw']['max_m']:.4f} / rc1 최대 {res[f'pose_err_{n}_rc1']['max_m']:.4f} m, QA {res[f'qa_{n}']['result']}")
    print(f"M2 재방문 경유점 {m2['waypoints_revisited']}, rc1 최대 {m2['revisit_max_rc_m']} m, 같은 이름 퍼짐 최대 {m2['revisit_max_spread_rc_m']} m (기준 {TOL_M})")
    print("M2 격자", json.dumps(m2["grid"], ensure_ascii=False))
    for k, f in m2["fixed_features"].items():
        print(f"  고정 특징 {k:14} rec1 {f['rec1']} rec2 {f['rec2']} 차 {f['diff_m']} {'OK' if f['ok'] else 'NG'}")
    print(f"M2 {'OK' if m2['ok'] else 'NG'} / M4 둘 다 {res['M4_qa_both_pass']} / 기록 {res['rec_integrity_ok']}")
    print("CROSS", "OK" if res["ok"] else "NG")
    return 0 if res["ok"] else 1


def build(args):
    out = Path(args.out)
    for s in (".pgm", ".yaml"):
        guard_new(out.with_suffix(s))
    out.parent.mkdir(parents=True, exist_ok=True)
    cj = json.loads(Path(args.cross).read_text())
    if not cj.get("ok"):
        raise SystemExit(f"멈춤: {args.cross} 의 교차 확인이 OK 가 아님(M2·M4·기록 모두 통과해야 최종 후보로 올림)")
    rc = tuple(cj["rc_from_rec1"])
    want = sorted([cj["rec1_path"], cj["rec2_path"]])
    if sorted(str(Path(p).resolve()) for p in args.recs) != want:
        raise SystemExit(f"멈춤: build 기록 {args.recs} 이 교차 확인한 기록 {want} 과 다름")
    lz = lidar_z_of(args.recs)
    h, ps, n = grids(args.recs, rc)
    grid = G.classify(h, ps)
    labels = "+".join(f"{Path(p).resolve().parent.parent.name}/{Path(p).name}" for p in args.recs)   # 예: rec1/rec.npz
    note = (f"pose=odom rc=({rc[0]:.6g},{rc[1]:.6g}) rec={labels} max_range={MAX_RANGE:g} robot={G.ROBOT_MODEL} "
            f"lidar_z={lz:g} map_id={MAP_ID}")
    comments = [f"map_id {MAP_ID}: odom 자세(rc 보정)로 쌓은 창고 점유 지도. 물체를 따로 칠하지 않음",
                f"근거: 교차 확인 {Path(args.cross).name} OK (rc 는 rec1 에서, rec2 hold-out)",
                "만든 도구: evaluation/logistics/map_coords/warehouse_slam_v1/qa/wh_v1.py build"]
    pgm, yml = write(out, grid, note, comments)
    print(f"지도 {yml}: 스캔 {n}, rc {rc}, 점유 {(grid == 100).sum()} 빈 {(grid == 0).sum()} 모름 {(grid == -1).sum()}")
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    e = sub.add_parser("evidence")
    e.add_argument("map")
    e.add_argument("--z", type=float, required=True)
    e.add_argument("--json", required=True)
    a = sub.add_parser("rec")
    a.add_argument("rec")
    c = sub.add_parser("cross")
    c.add_argument("rec1")
    c.add_argument("rec2")
    c.add_argument("--out", required=True)
    c.add_argument("--waypoints", default=str(HERE.parent / "record" / "route.py"), help="이름 붙은 경유점 P 가 있는 route.py")
    c.add_argument("--calib-t-to", type=float, default=None, help="rc 를 맞출 구간 끝(시뮬 s). 기본: 기록 전체")
    b = sub.add_parser("build")
    b.add_argument("recs", nargs="+")
    b.add_argument("--cross", required=True, help="cross 가 쓴 cross.json (ok 여야 함, rc 를 여기서 가져옴)")
    b.add_argument("--out", required=True)
    x = ap.parse_args()
    if x.cmd == "rec":
        r = rec_check(x.rec)
        print(json.dumps(r, ensure_ascii=False, indent=1))
        return 0 if r["ok"] else 1
    if x.cmd == "evidence":
        guard_new(x.json)
        ev = face_evidence(x.map, x.z)
        Path(x.json).write_text(json.dumps(ev, ensure_ascii=False, indent=1, default=float))
        for k, v in ev.items():
            print(f"{k:14} 표 {v['table']:+.4f} 첫 점유 중앙 {v['first_median']} QA {v['estimate_used_by_qa']} 줄 {v['lines_with_hit']} "
                  f"band 안 다른 면 {v['other_surfaces_in_band'][:4]}")
        return 0
    return cross(x) if x.cmd == "cross" else build(x)


if __name__ == "__main__":
    sys.exit(main())
