#!/usr/bin/env python3
"""창고 v1 nav2 시험용 정확한 2D 형상 검사 (D, builder2, 2026-12-08). 격자를 거치지 않음(두 번 양자화 없음).

- world_obstacles(): 월드 SDF(+ include 모델, + launch 가 생성하는 팔 받침 원판 추정)의 충돌 형상을 z 0~0.30 m 와
  겹치는 것만 2D 볼록 다각형으로. box 는 자세(xy·yaw) 그대로 사각형, cylinder 는 외접 16각형, mesh(STL)는 z 범위 안
  꼭짓점의 볼록 껍질. roll·pitch 가 0 이 아닌 형상은 바닥 투영 상자(8 꼭짓점 껍질)로 보수적으로.
- footprint(x, y, yaw, half): 로봇 외곽 사각형 꼭짓점
- poly_gap(a, b): 두 볼록 다각형 사이 최소 거리(겹치면 음수 아님 0 과 overlap=True)
- sweep(path): 점 열(x, y[, yaw])을 0.01 m·1° 이하 간격으로 보간(선분 사이도 검사)
- keepout_centers(mask, poly): 마스크 칸 가운데가 다각형 안이고 값이 keepout 인 칸 수(칸 가운데 직접 판정)
"""
import math
import re
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

Z_RANGE = (0.0, 0.30)       # 바퀴·라이다·차체·든 파레트(윗판 0.16 + 상자 0.08) 높이까지
ARM_BASE = (0.0, 0.0, 0.0755)  # wh_nav2_v1.ARM_BASE 와 같음(main·builder3 값)


def _T(text, deg=False):
    v = [float(t) for t in (text or "0 0 0 0 0 0").split()] + [0.0] * 6
    x, y, z, r, p, w = v[:6]
    if deg:
        r, p, w = (math.radians(a) for a in (r, p, w))
    cr, sr, cp, sp, cw, sw = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(w), math.sin(w)
    return [[cw * cp, cw * sp * sr - sw * cr, cw * sp * cr + sw * sr, x],
            [sw * cp, sw * sp * sr + cw * cr, sw * sp * cr - cw * sr, y],
            [-sp, cp * sr, cp * cr, z], [0, 0, 0, 1]]


def _mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def _apply(T, p):
    return tuple(T[i][0] * p[0] + T[i][1] * p[1] + T[i][2] * p[2] + T[i][3] for i in range(3))


def _pose(el):
    p = el.find("pose")
    return _T(p.text if p is not None else None, p is not None and p.get("degrees", "false").lower() == "true")


def hull(pts):
    pts = sorted(set((round(a, 6), round(b, 6)) for a, b in pts))
    if len(pts) < 3:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 0:
            up.pop()
        up.append(p)
    return lo[:-1] + up[:-1]


def _read_stl(path):
    data = Path(path).read_bytes()
    if data[:5] == b"solid" and b"facet" in data[:400]:
        v = [float(t) for t in re.findall(rb"vertex\s+(\S+)\s+(\S+)\s+(\S+)", data) for t in t]
        return [tuple(v[i:i + 3]) for i in range(0, len(v), 3)]
    n = struct.unpack("<I", data[80:84])[0]
    out = []
    for k in range(n):
        f = struct.unpack("<12f", data[84 + k * 50:84 + k * 50 + 48])
        out += [f[3:6], f[6:9], f[9:12]]
    return out


class _World:
    def __init__(self, model_dirs, warn):
        self.dirs, self.warn, self.obs = [Path(d) for d in model_dirs], warn, []

    def resolve(self, uri):
        m = re.match(r"model://([^/]+)(/.*)?", uri.strip())
        if not m:
            return None
        for d in self.dirs:
            base = d / m.group(1)
            if base.exists():
                if m.group(2):
                    return base / m.group(2).lstrip("/")
                cfg = base / "model.config"
                if cfg.exists():
                    s = ET.parse(cfg).getroot().findtext("sdf")
                    if s:
                        return base / s.strip()
                return base / "model.sdf"
        return None

    def model(self, el, T, name):
        T = _mul(T, _pose(el))
        for link in el.findall("link"):
            TL = _mul(T, _pose(link))
            for c in link.findall("collision"):
                self.geom(c.find("geometry"), _mul(TL, _pose(c)), f"{name}/{link.get('name')}/{c.get('name')}")
        for sub in el.findall("model"):
            self.model(sub, T, f"{name}/{sub.get('name')}")
        for inc in el.findall("include"):
            self.include(inc, T)

    def include(self, inc, T, skip=()):
        name = inc.findtext("name") or inc.findtext("uri")
        if name in skip:
            return
        path = self.resolve(inc.findtext("uri", ""))
        if path is None or not path.exists():
            self.warn.append(f"include {name}: 모델 못 찾음")
            return
        m = ET.parse(path).getroot().find("model")
        if inc.find("pose") is not None:
            m = ET.fromstring(ET.tostring(m))
            for p in m.findall("pose"):
                m.remove(p)
            T = _mul(T, _pose(inc))
        self.model_dir = path.parent
        self.model(m, T, name)

    def add_solid(self, corners3, name):
        z = [c[2] for c in corners3]
        if max(z) < Z_RANGE[0] or min(z) > Z_RANGE[1]:
            return
        self.obs.append({"name": name, "poly": hull([(c[0], c[1]) for c in corners3])})

    def geom(self, g, T, name):
        if g is None:
            return
        if g.find("box") is not None:
            sx, sy, sz = (float(v) / 2 for v in g.find("box/size").text.split())
            self.add_solid([_apply(T, (a, b, c)) for a in (-sx, sx) for b in (-sy, sy) for c in (-sz, sz)], name)
        elif g.find("cylinder") is not None:
            r, L = float(g.findtext("cylinder/radius")), float(g.findtext("cylinder/length"))
            R = r / math.cos(math.pi / 16)
            self.add_solid([_apply(T, (R * math.cos(2 * math.pi * k / 16), R * math.sin(2 * math.pi * k / 16), h))
                            for k in range(16) for h in (-L / 2, L / 2)], name)
        elif g.find("mesh") is not None:
            uri = g.findtext("mesh/uri", "")
            path = self.resolve(uri) if uri.startswith("model://") else None
            if path is None or not path.exists() or path.suffix.lower() != ".stl":
                self.warn.append(f"{name}: 메시 {uri} 못 읽음")
                return
            sc = [float(v) for v in (g.findtext("mesh/scale") or "1 1 1").split()]
            pts = [_apply(T, (v[0] * sc[0], v[1] * sc[1], v[2] * sc[2])) for v in _read_stl(path)]
            pts = [p for p in pts if Z_RANGE[0] <= p[2] <= Z_RANGE[1]]
            if len(pts) >= 3:
                self.obs.append({"name": name, "poly": hull([(p[0], p[1]) for p in pts])})
        elif g.find("plane") is not None:
            return
        else:
            self.warn.append(f"{name}: 모르는 형상")


def world_obstacles(world, model_dirs, skip=("amr1",), arm=True, warn=None):
    warn = [] if warn is None else warn
    w = _World(model_dirs, warn)
    root = ET.parse(world).getroot().find("world")
    I = _T(None)
    for m in root.findall("model"):
        if m.get("name") != "ground_plane":
            w.model(m, I, m.get("name"))
    for inc in root.findall("include"):
        w.include(inc, I, skip)
    if arm:
        x, y, r = ARM_BASE
        R = r / math.cos(math.pi / 16)
        w.obs.append({"name": "arm_base(추정)", "poly": [(x + R * math.cos(2 * math.pi * k / 16), y + R * math.sin(2 * math.pi * k / 16))
                                                       for k in range(16)]})
    return w.obs


def footprint(x, y, yaw, half=(0.20, 0.15)):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * a - s * b, y + s * a + c * b) for a, b in ((half[0], half[1]), (-half[0], half[1]),
                                                               (-half[0], -half[1]), (half[0], -half[1]))]


def _seg_pt(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    L2 = dx * dx + dy * dy or 1e-18
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def _overlap(A, B):
    for P in (A, B):
        for i in range(len(P)):
            a, b = P[i], P[(i + 1) % len(P)]
            nx, ny = b[1] - a[1], a[0] - b[0]
            pa = [nx * p[0] + ny * p[1] for p in A]
            pb = [nx * p[0] + ny * p[1] for p in B]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True


def poly_gap(A, B):
    """(최소 거리 m, 겹침?). 겹치면 (0.0, True)."""
    if len(A) >= 3 and len(B) >= 3 and _overlap(A, B):
        return 0.0, True
    d = min(min(_seg_pt(p, B[i], B[(i + 1) % len(B)]) for i in range(len(B))) for p in A)
    d = min(d, min(min(_seg_pt(p, A[i], A[(i + 1) % len(A)]) for i in range(len(A))) for p in B))
    return d, False


def sweep(pts, step=0.01, ang=math.radians(1.0)):
    """[(x, y, yaw)] 를 선분 사이까지 촘촘히. yaw 가 None 이면 진행 방향."""
    out = []
    for i in range(len(pts) - 1):
        (x0, y0, a0), (x1, y1, a1) = pts[i], pts[i + 1]
        h = math.atan2(y1 - y0, x1 - x0) if (x1, y1) != (x0, y0) else (a0 or 0.0)
        a0 = h if a0 is None else a0
        a1 = h if a1 is None else a1
        da = math.atan2(math.sin(a1 - a0), math.cos(a1 - a0))
        n = max(1, int(math.ceil(max(math.hypot(x1 - x0, y1 - y0) / step, abs(da) / ang))))
        for k in range(n):
            u = k / n
            out.append((x0 + u * (x1 - x0), y0 + u * (y1 - y0), a0 + u * da))
    if pts:
        x, y, a = pts[-1]
        out.append((x, y, a if a is not None else (out[-1][2] if out else 0.0)))
    return out


def keepout_centers(mask, poly, out=None):
    """다각형 안에 가운데가 있는 keepout 칸 수. mask = wh_nav2_v1._load_mask 결과. out 이 list 면 칸 가운데 좌표도 넣음."""
    xs, ys = [p[0] for p in poly], [p[1] for p in poly]
    res, ox, oy = mask["res"], mask["ox"], mask["oy"]
    c0, c1 = int(math.floor((min(xs) - ox) / res)), int(math.ceil((max(xs) - ox) / res))
    r0, r1 = int(math.floor((min(ys) - oy) / res)), int(math.ceil((max(ys) - oy) / res))
    n = 0
    for r in range(max(r0, 0), min(r1, mask["h"] - 1) + 1):
        for c in range(max(c0, 0), min(c1, mask["w"] - 1) + 1):
            cx, cy = ox + (c + 0.5) * res, oy + (r + 0.5) * res
            if not _inside((cx, cy), poly):
                continue
            v = mask["pix"][(mask["h"] - 1 - r) * mask["w"] + c]
            if (v == 0) if not mask["negate"] else (v == 255):
                n += 1
                if out is not None:
                    out.append((round(cx, 4), round(cy, 4)))
    return n


def _inside(p, poly):
    s = None
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        cr = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
        if abs(cr) < 1e-12:
            continue
        if s is None:
            s = cr > 0
        elif (cr > 0) != s:
            return False
    return True


def check_path(poses, obstacles, half=(0.20, 0.15), mask=None, ignore=()):
    """poses [(x, y, yaw|None)] → 최소 거리·겹침 수·가장 가까운 장애물·keepout 칸 가운데 수."""
    best = (1e9, None, None)
    hits, ko, n = 0, 0, 0
    obs = [o for o in obstacles if not any(k in o["name"] for k in ignore)]
    for x, y, a in sweep(poses):
        n += 1
        fp = footprint(x, y, a, half)
        fx, fy = [p[0] for p in fp], [p[1] for p in fp]
        hit = False
        for o in obs:
            ox_, oy_ = [p[0] for p in o["poly"]], [p[1] for p in o["poly"]]
            if min(ox_) - max(fx) > best[0] or min(fx) - max(ox_) > best[0] or \
               min(oy_) - max(fy) > best[0] or min(fy) - max(oy_) > best[0]:
                continue
            d, ov = poly_gap(fp, o["poly"])
            hit |= ov
            if d < best[0]:
                best = (d, o["name"], (round(x, 3), round(y, 3), round(a, 3)))
        hits += hit
        if mask is not None:
            ko += keepout_centers(mask, fp) > 0
    return {"samples": n, "min_gap_m": round(best[0], 4), "nearest": best[1], "at": best[2], "overlap_samples": hits,
            "keepout_samples": ko if mask is not None else None}
