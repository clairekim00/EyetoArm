"""지점 그래프(`config/logistics/graph.yaml`) 읽기·검증·경로·VDA order 변환 (지도·좌표 기능, 담당자 D).

설계: docs/design/D담당_지도_좌표_상세설계.md §6.1(그래프 규칙)·§9.3(graph.yaml 모양).
표준 라이브러리와 PyYAML만 쓴다. ROS·Gazebo 불필요.

- node 좌표: 자리 node(`slot: true`)는 layout.yaml 자리 pose, 그 밖(PRE_*·TP_*·AISLE_*)은 graph.yaml 값.
  layout.yaml 에 같은 이름의 approach_points·aisle_nodes 가 남아 있으면 값이 같은지 검사한다.
- edge 방향: 로봇 앞 방향 = 진행 방향(reverse 면 진행 방향 + π).
- 회전(앞 방향이 바뀜)은 TP_*·AISLE_* node 에서만 허용한다.
- zones: edge 선분이 layout.yaml 구역 다각형과 겹치면(경계 닿음 포함) 그 구역 id.
- passes_slots: edge 선분이 출발·도착이 아닌 다른 자리(그 점 또는 파레트 윗판, 자리 θ 기준)와 겹치면 그 자리 id.
  출발·도착과 같은 점에 있는 자리(CHARGER_1·PARK)는 빼고 본다. 경로 찾기는 점유된 자리를 지나는 edge를 피할 수 있다.
- VDA order 에는 edge 의 reverse·docking 이 들어가지 않는다. A 연결부가 graph.yaml 을 직접 읽어
  edge 별 동작(앞으로·뒤로·도킹)을 정한다(A 협업 요청 D-17).

CLI:
    python -m eyetoarm.logistics.graph_tools check
    python -m eyetoarm.logistics.graph_tools path CELL_1 SHIP_1
    python -m eyetoarm.logistics.graph_tools vda CELL_1 SHIP_1 [--order-id ID]
"""
from __future__ import annotations

import argparse
import heapq
import json
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

ROOT = Path(__file__).resolve().parents[3]
LAYOUT_PATH = ROOT / "config" / "logistics" / "layout.yaml"
GRAPH_PATH = ROOT / "config" / "logistics" / "graph.yaml"

VDA_VERSION = "3.0.0"
LENGTH_SOURCES = ("STRAIGHT", "NAV2_PLAN", "DRIVEN")
TURN_PREFIXES = ("TP_", "AISLE_")
POS_TOL_M = 1e-6
ANGLE_TOL_RAD = 1e-3      # layout 각도는 소수 4자리(1.5708)라 π/2 와 7e-6 차이
LENGTH_TOL_M = 0.0005     # length_m 은 소수 3자리


class GraphError(ValueError):
    """graph.yaml·layout.yaml 을 읽을 수 없거나 모양이 틀림."""


@dataclass(frozen=True)
class Node:
    node_id: str
    x: float
    y: float
    theta: float | None
    slot: bool


@dataclass(frozen=True)
class Edge:
    edge_id: str
    start: str
    end: str
    length_m: float
    length_source: str
    zones: tuple[str, ...]
    docking: bool
    reverse: bool
    passes_slots: tuple[str, ...] = ()


@dataclass
class Graph:
    map_id: str
    nodes: dict[str, Node]
    edges: dict[str, Edge]
    zones: dict[str, list[tuple[float, float]]] = field(default_factory=dict)
    deck_size_m: tuple[float, float] = (0.48, 0.48)

    def out_edges(self, node_id: str) -> list[Edge]:
        return [e for e in self.edges.values() if e.start == node_id]

    def in_edges(self, node_id: str) -> list[Edge]:
        return [e for e in self.edges.values() if e.end == node_id]


@dataclass(frozen=True)
class Path_:
    nodes: tuple[str, ...]
    edges: tuple[Edge, ...]

    @property
    def length_m(self) -> float:
        return sum(e.length_m for e in self.edges)

    @property
    def zones(self) -> tuple[str, ...]:
        return _union(e.zones for e in self.edges)

    @property
    def passes_slots(self) -> tuple[str, ...]:
        """경로가 지나가는(멈추지 않는) 자리. 그 자리가 비어 있어야 갈 수 있음."""
        return _union(e.passes_slots for e in self.edges)


def _union(groups) -> tuple[str, ...]:
    out: list[str] = []
    for g in groups:
        for z in g:
            if z not in out:
                out.append(z)
    return tuple(out)


# ---- 읽기 ----

def load_yaml(path: Path | str) -> dict[str, Any]:
    with open(path, encoding="utf-8") as f:
        d = yaml.safe_load(f)
    if not isinstance(d, dict):
        raise GraphError(f"{path}: YAML 맨 위가 사전이 아님")
    return d


def _num(v: Any, what: str) -> float:
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        raise GraphError(f"{what}: 숫자가 아님 ({v!r})")
    return float(v)


def layout_slots(layout: dict[str, Any]) -> dict[str, dict[str, Any]]:
    return {s["slot_id"]: s for s in layout.get("slots") or []}


def layout_zones(layout: dict[str, Any]) -> dict[str, list[tuple[float, float]]]:
    out = {}
    for z in layout.get("zones") or []:
        poly = [(_num(p[0], z["zone_id"]), _num(p[1], z["zone_id"])) for p in z["polygon"]]
        if len(poly) < 3:
            raise GraphError(f"{z['zone_id']}: 다각형 꼭짓점이 3개보다 적음")
        out[z["zone_id"]] = poly
    return out


def build_graph(graph_doc: dict[str, Any], layout: dict[str, Any]) -> Graph:
    """graph.yaml 과 layout.yaml 사전에서 Graph 를 만든다. 자리 node 좌표는 layout 에서 해석."""
    slots = layout_slots(layout)
    nodes: dict[str, Node] = {}
    for n in graph_doc.get("nodes") or []:
        if not isinstance(n, dict):
            raise GraphError(f"node 가 사전이 아님: {n!r}")
        nid = n.get("node_id")
        if not isinstance(nid, str) or not nid:
            raise GraphError(f"node_id 없음: {n!r}")
        if nid in nodes:
            raise GraphError(f"node_id 중복: {nid}")
        if n.get("slot"):
            if nid not in slots:
                raise GraphError(f"{nid}: slot: true 인데 layout.yaml 자리에 없음")
            for k in ("x", "y", "theta"):
                if k in n:
                    raise GraphError(f"{nid}: 자리 node 는 좌표를 layout.yaml 에서만 읽음({k} 적지 않음)")
            p = slots[nid]["pose"]
            nodes[nid] = Node(nid, _num(p["x"], nid), _num(p["y"], nid), _num(p["theta"], nid), True)
        else:
            th = n.get("theta")
            nodes[nid] = Node(nid, _num(n.get("x"), f"{nid}.x"), _num(n.get("y"), f"{nid}.y"),
                              None if th is None else _num(th, f"{nid}.theta"), False)
    edges: dict[str, Edge] = {}
    for e in graph_doc.get("edges") or []:
        if not isinstance(e, dict):
            raise GraphError(f"edge 가 사전이 아님: {e!r}")
        eid = e.get("edge_id")
        for k in ("edge_id", "start", "end"):
            if not isinstance(e.get(k), str) or not e.get(k):
                raise GraphError(f"edge {eid!r}: {k} 없음")
        if "length_m" not in e:
            raise GraphError(f"edge {eid}: length_m 없음")
        if eid in edges:
            raise GraphError(f"edge_id 중복: {eid}")
        edges[eid] = Edge(
            edge_id=eid, start=e["start"], end=e["end"],
            length_m=_num(e["length_m"], f"{eid}.length_m"),
            length_source=e.get("length_source", ""),
            zones=tuple(e.get("zones") or ()),
            docking=bool(e.get("docking", False)), reverse=bool(e.get("reverse", False)),
            passes_slots=tuple(e.get("passes_slots") or ()))
    deck = (layout.get("pallet") or {}).get("deck_size_m") or [0.48, 0.48]
    return Graph(map_id=str(graph_doc.get("map_id", "")), nodes=nodes, edges=edges,
                 zones=layout_zones(layout),
                 deck_size_m=(_num(deck[0], "deck_size_m"), _num(deck[1], "deck_size_m")))


def load_graph(graph_path: Path | str = GRAPH_PATH, layout_path: Path | str = LAYOUT_PATH) -> tuple[Graph, dict, dict]:
    """(Graph, graph 사전, layout 사전)."""
    g = load_yaml(graph_path)
    lay = load_yaml(layout_path)
    return build_graph(g, lay), g, lay


# ---- 기하 ----

def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def angle_eq(a: float, b: float, tol: float = ANGLE_TOL_RAD) -> bool:
    return abs(wrap(a - b)) <= tol


def straight_length(g: Graph, start: str, end: str) -> float:
    a, b = g.nodes[start], g.nodes[end]
    return math.hypot(b.x - a.x, b.y - a.y)


def edge_heading(g: Graph, e: Edge) -> float:
    """그 edge 를 지나는 동안 로봇 앞 방향(rad). reverse 면 진행 방향의 반대."""
    a, b = g.nodes[e.start], g.nodes[e.end]
    h = math.atan2(b.y - a.y, b.x - a.x)
    return wrap(h + math.pi) if e.reverse else h


def _orient(a, b, c) -> float:
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _on_segment(a, b, p, eps: float = 1e-12) -> bool:
    return (min(a[0], b[0]) - eps <= p[0] <= max(a[0], b[0]) + eps
            and min(a[1], b[1]) - eps <= p[1] <= max(a[1], b[1]) + eps)


def segments_intersect(p1, p2, q1, q2, eps: float = 1e-12) -> bool:
    """닫힌 선분 두 개가 만나는지(끝점 닿음·겹침 포함)."""
    d1, d2 = _orient(q1, q2, p1), _orient(q1, q2, p2)
    d3, d4 = _orient(p1, p2, q1), _orient(p1, p2, q2)
    if ((d1 > eps and d2 < -eps) or (d1 < -eps and d2 > eps)) and \
       ((d3 > eps and d4 < -eps) or (d3 < -eps and d4 > eps)):
        return True
    return ((abs(d1) <= eps and _on_segment(q1, q2, p1)) or (abs(d2) <= eps and _on_segment(q1, q2, p2))
            or (abs(d3) <= eps and _on_segment(p1, p2, q1)) or (abs(d4) <= eps and _on_segment(p1, p2, q2)))


def point_in_polygon(p, poly) -> bool:
    """점이 다각형 안 또는 경계 위인지."""
    n = len(poly)
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        if abs(_orient(a, b, p)) <= 1e-12 and _on_segment(a, b, p):
            return True
    inside = False
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        if (y1 > p[1]) != (y2 > p[1]):
            xi = x1 + (p[1] - y1) * (x2 - x1) / (y2 - y1)
            if p[0] < xi:
                inside = not inside
    return inside


def segment_hits_polygon(a, b, poly) -> bool:
    if point_in_polygon(a, poly) or point_in_polygon(b, poly):
        return True
    n = len(poly)
    return any(segments_intersect(a, b, poly[i], poly[(i + 1) % n]) for i in range(n))


def deck_polygon(g: Graph, slot_id: str) -> list[tuple[float, float]]:
    """자리에 놓인 파레트 윗판(자리 θ 기준, +x_p = 자리 앞)의 네 꼭짓점."""
    n = g.nodes[slot_id]
    hx, hy = g.deck_size_m[0] / 2, g.deck_size_m[1] / 2
    c, s = math.cos(n.theta or 0.0), math.sin(n.theta or 0.0)
    return [(n.x + c * px - s * py, n.y + s * px + c * py)
            for px, py in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy))]


def compute_passes_slots(g: Graph, start: str, end: str) -> tuple[str, ...]:
    """edge 선분이 지나가는 다른 자리(출발·도착 및 그와 같은 점에 있는 자리 제외)."""
    a, b = g.nodes[start], g.nodes[end]
    pa, pb = (a.x, a.y), (b.x, b.y)
    out = []
    for sid in sorted(g.nodes):
        n = g.nodes[sid]
        if not n.slot or sid in (start, end):
            continue
        if any(abs(n.x - q.x) <= POS_TOL_M and abs(n.y - q.y) <= POS_TOL_M for q in (a, b)):
            continue   # CHARGER_1 ↔ PARK 처럼 같은 점의 다른 자리
        if segment_hits_polygon(pa, pb, deck_polygon(g, sid)):
            out.append(sid)
    return tuple(out)


def compute_zones(g: Graph, start: str, end: str) -> tuple[str, ...]:
    a, b = g.nodes[start], g.nodes[end]
    pa, pb = (a.x, a.y), (b.x, b.y)
    return tuple(zid for zid in sorted(g.zones) if segment_hits_polygon(pa, pb, g.zones[zid]))


# ---- 검증 ----

def validate(g: Graph, layout: dict[str, Any] | None = None) -> list[str]:
    """규칙 위반 목록(빈 목록이면 통과). §6.1 규칙 + 12/4 작업 기준."""
    errs: list[str] = []
    slots = layout_slots(layout) if layout is not None else {}

    # node 좌표: layout 에 남은 approach_points·aisle_nodes 와 같은지
    if layout is not None:
        ref: dict[str, tuple[float, float, float | None]] = {}
        for a in layout.get("approach_points") or []:
            p = a["pose"]
            ref[a["node_id"]] = (p["x"], p["y"], p.get("theta"))
        for a in layout.get("aisle_nodes") or []:
            ref[a["node_id"]] = (a["x"], a["y"], None)
        for nid, (x, y, th) in ref.items():
            n = g.nodes.get(nid)
            if n is None:
                errs.append(f"{nid}: layout.yaml 에 있는데 graph.yaml node 에 없음")
                continue
            if abs(n.x - x) > POS_TOL_M or abs(n.y - y) > POS_TOL_M:
                errs.append(f"{nid}: graph ({n.x}, {n.y}) ≠ layout ({x}, {y})")
            if (th is None) != (n.theta is None) or (th is not None and not angle_eq(n.theta, th)):
                errs.append(f"{nid}: theta graph {n.theta} ≠ layout {th}")
        # 운반 자리는 모두 node, 운반 안 하는 자리는 node 아님
        for sid, s in slots.items():
            if s.get("transport") and sid not in g.nodes:
                errs.append(f"{sid}: 운반 자리인데 graph node 없음")
            if not s.get("transport") and sid in g.nodes:
                errs.append(f"{sid}: 운반하지 않는 자리인데 graph node 있음")

    for nid, n in g.nodes.items():
        if not n.slot and not (nid.startswith("PRE_") or nid.startswith(TURN_PREFIXES)):
            errs.append(f"{nid}: 지점 이름은 PRE_*·TP_*·AISLE_*")
        if nid.startswith("PRE_") and n.theta is None:
            errs.append(f"{nid}: 접근점에 theta 없음")

    # edge 하나씩
    for eid, e in g.edges.items():
        if e.start not in g.nodes or e.end not in g.nodes:
            errs.append(f"{eid}: 없는 node ({e.start} → {e.end})")
            continue
        if eid != f"{e.start}__{e.end}":
            errs.append(f"{eid}: edge_id 는 '{e.start}__{e.end}'")
        if e.length_source not in LENGTH_SOURCES:
            errs.append(f"{eid}: length_source {e.length_source!r} ∉ {LENGTH_SOURCES}")
        if e.length_source == "STRAIGHT":
            want = straight_length(g, e.start, e.end)
            if abs(e.length_m - want) > LENGTH_TOL_M:
                errs.append(f"{eid}: length_m {e.length_m} ≠ 직선 {want:.3f}")
        if e.length_m <= 0:
            errs.append(f"{eid}: length_m ≤ 0")
        if straight_length(g, e.start, e.end) <= POS_TOL_M:
            errs.append(f"{eid}: 출발·도착이 같은 점(길이 0 edge)")
            continue
        want_p = compute_passes_slots(g, e.start, e.end)
        if tuple(sorted(e.passes_slots)) != want_p:
            errs.append(f"{eid}: passes_slots {list(e.passes_slots)} ≠ 계산 {list(want_p)}")
        want_z = compute_zones(g, e.start, e.end)
        if tuple(sorted(e.zones)) != want_z:
            errs.append(f"{eid}: zones {list(e.zones)} ≠ 계산 {list(want_z)}")
        s, t = g.nodes[e.start], g.nodes[e.end]
        h = edge_heading(g, e)
        if t.slot:   # 진입: 접근점 → 자리, 앞으로, 자리 θ 방향
            if not e.docking or e.reverse:
                errs.append(f"{eid}: 자리 진입은 docking: true reverse: false")
            if not e.start.startswith("PRE_"):
                errs.append(f"{eid}: 자리 진입은 접근점(PRE_*)에서만")
            if not angle_eq(h, t.theta):
                errs.append(f"{eid}: 진입 방향 {h:.4f} ≠ 자리 θ {t.theta:.4f}(반대 방향 진입 금지)")
        elif s.slot:   # 나오기: 자리 → 접근점, 뒤로
            if e.end != f"PRE_{e.start}":
                errs.append(f"{eid}: 자리에서 나오면 그 자리 접근점(PRE_{e.start})으로만")
            if e.docking or not e.reverse:
                errs.append(f"{eid}: 자리에서 나오기는 docking: false reverse: true")
            if not angle_eq(h, s.theta):
                errs.append(f"{eid}: 나오는 동안 앞 방향 {h:.4f} ≠ 자리 θ {s.theta:.4f}")
        elif e.docking:
            errs.append(f"{eid}: 자리로 가지 않는 edge 에 docking: true")

    # 회전은 TP_*·AISLE_* 에서만: 그 밖 node 에서 들어오는 앞 방향과 나가는 앞 방향이 같아야 함
    for nid, n in g.nodes.items():
        if nid.startswith(TURN_PREFIXES):
            continue
        heads = [edge_heading(g, e) for e in g.in_edges(nid) + g.out_edges(nid)
                 if e.start in g.nodes and e.end in g.nodes]
        if n.theta is not None:
            heads.append(n.theta)
        for h in heads[1:]:
            if not angle_eq(h, heads[0]):
                errs.append(f"{nid}: 회전 지점이 아닌데 앞 방향이 바뀜 ({heads[0]:.4f} / {h:.4f})")
                break

    # 모든 자리가 통로와 양방향으로 이어짐(통로 node 에서 가고 돌아올 수 있음)
    aisles = [nid for nid in g.nodes if nid.startswith(TURN_PREFIXES)]
    if aisles:
        hub = aisles[0]
        fwd, back = _reach(g, hub, reverse=False), _reach(g, hub, reverse=True)
        for nid in g.nodes:
            if nid not in fwd:
                errs.append(f"{nid}: 통로({hub})에서 갈 수 없음")
            if nid not in back:
                errs.append(f"{nid}: 통로({hub})로 돌아올 수 없음")
    else:
        errs.append("통로 node(TP_*·AISLE_*) 없음")
    return errs


def _reach(g: Graph, src: str, reverse: bool) -> set[str]:
    seen = {src}
    stack = [src]
    while stack:
        u = stack.pop()
        for e in g.edges.values():
            a, b = (e.end, e.start) if reverse else (e.start, e.end)
            if a == u and b not in seen:
                seen.add(b)
                stack.append(b)
    return seen


# ---- 경로 ----

def shortest_path(g: Graph, start: str, goal: str, occupied: set[str] | frozenset[str] | tuple = ()) -> Path_:
    """length_m 합이 가장 짧은 경로(Dijkstra). 중간에 다른 자리 node 는 지나지 않는다.

    occupied: 파레트 등으로 차 있는 자리. 그 자리를 지나는(passes_slots) edge 는 쓰지 않는다.
    """
    for nid in (start, goal):
        if nid not in g.nodes:
            raise GraphError(f"없는 node: {nid}")
    blocked = set(occupied)
    dist = {start: 0.0}
    prev: dict[str, Edge] = {}
    pq = [(0.0, start)]
    while pq:
        d, u = heapq.heappop(pq)
        if u == goal:
            break
        if d > dist.get(u, math.inf):
            continue
        if u != start and g.nodes[u].slot:
            continue   # 자리는 지나가지 않음(도착점만)
        for e in sorted(g.out_edges(u), key=lambda e: e.edge_id):
            if blocked.intersection(e.passes_slots):
                continue
            nd = d + e.length_m
            if nd < dist.get(e.end, math.inf) - 1e-12:
                dist[e.end] = nd
                prev[e.end] = e
                heapq.heappush(pq, (nd, e.end))
    if goal not in dist:
        extra = f" (점유 {sorted(blocked)})" if blocked else ""
        raise GraphError(f"{start} → {goal} 경로 없음{extra}")
    edges: list[Edge] = []
    u = goal
    while u != start:
        e = prev[u]
        edges.append(e)
        u = e.start
    edges.reverse()
    return Path_(nodes=(start,) + tuple(e.end for e in edges), edges=tuple(edges))


# ---- VDA ----

def to_vda_order(g: Graph, path: Path_, order_id: str, *, header_id: int = 0,
                 timestamp: str = "1970-01-01T00:00:00.000Z", manufacturer: str = "",
                 serial_number: str = "", order_update_id: int = 0) -> dict[str, Any]:
    """경로를 VDA 5050 `order` 로. node sequenceId 0, 2, 4…, edge 1, 3, 5… 모두 released.

    edge 의 reverse(뒤로)·docking 은 order 에 넣지 않는다(VDA orientation 필드도 쓰지 않음).
    A 연결부가 graph.yaml 을 직접 읽어 edge 별 동작(앞으로·뒤로·도킹)을 정한다(A 협업 요청 D-17).
    """
    nodes = []
    for i, nid in enumerate(path.nodes):
        n = g.nodes[nid]
        pos: dict[str, Any] = {"x": n.x, "y": n.y}
        if n.theta is not None:
            pos["theta"] = n.theta
        pos["mapId"] = g.map_id
        nodes.append({"nodeId": nid, "sequenceId": 2 * i, "released": True,
                      "nodePosition": pos, "actions": []})
    edges = [{"edgeId": e.edge_id, "sequenceId": 2 * i + 1, "released": True,
              "startNodeId": e.start, "endNodeId": e.end, "length": e.length_m, "actions": []}
             for i, e in enumerate(path.edges)]
    return {"headerId": header_id, "timestamp": timestamp, "version": VDA_VERSION,
            "manufacturer": manufacturer, "serialNumber": serial_number,
            "orderId": order_id, "orderUpdateId": order_update_id, "nodes": nodes, "edges": edges}


# ---- graph.yaml edge 만들기(수작업 확인용) ----

def edge_dict(g: Graph, start: str, end: str, *, docking: bool = False, reverse: bool = False) -> dict[str, Any]:
    """graph.yaml 에 적을 edge 한 줄(직선 길이·계산 zones)."""
    d = {"edge_id": f"{start}__{end}", "start": start, "end": end,
         "length_m": round(straight_length(g, start, end), 3), "length_source": "STRAIGHT",
         "zones": list(compute_zones(g, start, end)), "docking": docking, "reverse": reverse}
    passes = compute_passes_slots(g, start, end)
    if passes:
        d["passes_slots"] = list(passes)
    return d


# ---- CLI ----

def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m eyetoarm.logistics.graph_tools")
    ap.add_argument("--graph", default=str(GRAPH_PATH))
    ap.add_argument("--layout", default=str(LAYOUT_PATH))
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("check", help="graph.yaml 규칙 검사")
    for name in ("path", "vda"):
        p = sub.add_parser(name)
        p.add_argument("start")
        p.add_argument("goal")
        p.add_argument("--occupied", default="", help="차 있는 자리, 쉼표로(예 SHIP_1)")
        if name == "vda":
            p.add_argument("--order-id", default=None)
    a = ap.parse_args(argv)
    g, _, lay = load_graph(a.graph, a.layout)
    if a.cmd == "check":
        errs = validate(g, lay)
        for e in errs:
            print("FAIL", e)
        print(f"{'OK' if not errs else 'NG'}: node {len(g.nodes)}, edge {len(g.edges)}, map_id {g.map_id}")
        return 0 if not errs else 1
    occupied = {x for x in a.occupied.split(",") if x}
    try:
        path = shortest_path(g, a.start, a.goal, occupied)
    except GraphError as ex:
        print(f"NG: {ex}")
        return 1
    if a.cmd == "path":
        print(" → ".join(path.nodes))
        print(f"length_m {path.length_m:.3f}, zones {list(path.zones)}, passes_slots {list(path.passes_slots)}")
        return 0
    order = to_vda_order(g, path, a.order_id or f"{a.start}_to_{a.goal}")
    json.dump(order, sys.stdout, ensure_ascii=False, indent=2)
    print()
    return 0


if __name__ == "__main__":
    sys.exit(main())
