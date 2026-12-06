"""src/eyetoarm/logistics/graph_tools.py 와 config/logistics/graph.yaml·layout.yaml 시험 (지도·좌표 기능 D, 12/4 지점 그래프).

Gazebo·ROS 없이 순수 함수만 봄. 실행: python -m pytest -q tests/logistics
"""
from __future__ import annotations

import copy
import json
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from eyetoarm.logistics import graph_tools as T  # noqa: E402

EXAMPLE = ROOT / "evaluation" / "logistics" / "map_coords" / "vda_order_example_CELL_1_to_SHIP_1.json"


def real():
    return T.load_graph()


class RealGraph(unittest.TestCase):
    """실제 graph.yaml 이 규칙을 지키고 도구 계산과 같음."""

    def setUp(self):
        self.g, self.gd, self.lay = real()

    def test_validate_passes(self):
        self.assertEqual(T.validate(self.g, self.lay), [])

    def test_counts_and_map_id(self):
        self.assertEqual(len(self.g.nodes), 18)
        self.assertEqual(len(self.g.edges), 34)
        self.assertEqual(self.g.map_id, self.lay["map_id"])
        self.assertEqual(self.g.map_id, "sort_classroom_v1")

    def test_transport_slots_are_nodes(self):
        slots = T.layout_slots(self.lay)
        want = {sid for sid, s in slots.items() if s["transport"]}
        self.assertEqual(want, {"CELL_1", "CELL_2", "CHARGER_1", "PARK", "SHIP_1", "SHIP_2"})
        self.assertEqual({n for n, v in self.g.nodes.items() if v.slot}, want)
        self.assertNotIn("CELL_NUT", self.g.nodes)

    def test_every_slot_connected_both_ways_via_approach(self):
        for nid, n in self.g.nodes.items():
            if not n.slot:
                continue
            pre = f"PRE_{nid}"
            ein, eout = self.g.edges[f"{pre}__{nid}"], self.g.edges[f"{nid}__{pre}"]
            self.assertEqual((ein.docking, ein.reverse), (True, False), nid)
            self.assertEqual((eout.docking, eout.reverse), (False, True), nid)
            for aisle in ("TP_CELL_1", "TP_SHIP", "AISLE_M_B"):
                T.shortest_path(self.g, aisle, nid)
                T.shortest_path(self.g, nid, aisle)

    def test_entry_edges_follow_slot_theta(self):
        for e in self.g.edges.values():
            if self.g.nodes[e.end].slot:
                self.assertAlmostEqual(T.wrap(T.edge_heading(self.g, e) - self.g.nodes[e.end].theta), 0, places=3)

    def test_cell_straight_d17(self):
        for i in (1, 2):
            fwd, back = self.g.edges[f"TP_CELL_{i}__PRE_CELL_{i}"], self.g.edges[f"PRE_CELL_{i}__TP_CELL_{i}"]
            self.assertEqual(fwd.length_m, 4.15)
            self.assertEqual(back.length_m, 4.15)
            self.assertFalse(fwd.reverse)
            self.assertTrue(back.reverse)

    def test_yaml_edges_equal_tool(self):
        for e in self.gd["edges"]:
            want = T.edge_dict(self.g, e["start"], e["end"], docking=e["docking"], reverse=e["reverse"])
            self.assertEqual({**e, "length_m": round(e["length_m"], 3)}, want, e["edge_id"])

    def test_zones_only_on_docking_cell_edges(self):
        zoned = {e.edge_id: e.zones for e in self.g.edges.values() if e.zones}
        self.assertEqual(zoned, {
            "PRE_CELL_1__CELL_1": ("HZ_CELL_1",), "CELL_1__PRE_CELL_1": ("HZ_CELL_1",),
            "PRE_CELL_2__CELL_2": ("HZ_CELL_2",), "CELL_2__PRE_CELL_2": ("HZ_CELL_2",)})

    def test_graph_coords_equal_layout(self):
        for a in self.lay["approach_points"]:
            n = self.g.nodes[a["node_id"]]
            self.assertEqual((n.x, n.y, n.theta), (a["pose"]["x"], a["pose"]["y"], a["pose"]["theta"]))
        for a in self.lay["aisle_nodes"]:
            n = self.g.nodes[a["node_id"]]
            self.assertEqual((n.x, n.y, n.theta), (a["x"], a["y"], None))


class Paths(unittest.TestCase):
    def setUp(self):
        self.g, _, _ = real()

    def test_cell_1_to_ship_1(self):
        p = T.shortest_path(self.g, "CELL_1", "SHIP_1")
        self.assertEqual(p.nodes, ("CELL_1", "PRE_CELL_1", "TP_CELL_1", "AISLE_R_B", "AISLE_M_B",
                                   "TP_SHIP", "PRE_SHIP_1", "SHIP_1"))
        self.assertAlmostEqual(p.length_m, 20.185, places=6)
        self.assertEqual(p.zones, ("HZ_CELL_1",))

    def test_ship_2_to_charger_1(self):
        p = T.shortest_path(self.g, "SHIP_2", "CHARGER_1")
        self.assertEqual(p.nodes, ("SHIP_2", "PRE_SHIP_2", "PRE_SHIP_1", "TP_SHIP", "PRE_CHARGER_1", "CHARGER_1"))
        self.assertAlmostEqual(p.length_m, 5.85, places=6)
        self.assertEqual(p.zones, ())

    def test_path_does_not_pass_through_slots(self):
        p = T.shortest_path(self.g, "CHARGER_1", "PARK")   # 같은 자리, 접근점 경유
        self.assertEqual(p.nodes, ("CHARGER_1", "PRE_CHARGER_1", "TP_SHIP", "PRE_PARK", "PARK"))
        for n in p.nodes[1:-1]:
            self.assertFalse(self.g.nodes[n].slot)

    def test_passes_slots_in_path(self):
        p = T.shortest_path(self.g, "TP_SHIP", "SHIP_2")
        self.assertEqual(p.passes_slots, ("SHIP_1",))
        self.assertEqual(T.shortest_path(self.g, "CELL_1", "SHIP_1").passes_slots, ())

    def test_occupied_ship_1_blocks_ship_2(self):
        with self.assertRaises(T.GraphError):
            T.shortest_path(self.g, "CELL_1", "SHIP_2", occupied={"SHIP_1"})
        with self.assertRaises(T.GraphError):
            T.shortest_path(self.g, "SHIP_2", "CHARGER_1", occupied={"SHIP_1"})
        # SHIP_1 자체로는 갈 수 있음(지나가지 않음)
        T.shortest_path(self.g, "CELL_1", "SHIP_1", occupied={"SHIP_1"})
        # 다른 자리가 차 있는 것은 상관없음
        T.shortest_path(self.g, "CELL_1", "SHIP_2", occupied={"CELL_2", "CHARGER_1"})

    def test_unknown_node(self):
        with self.assertRaises(T.GraphError):
            T.shortest_path(self.g, "CELL_1", "CELL_NUT")


class Vda(unittest.TestCase):
    def setUp(self):
        self.g, _, _ = real()
        self.order = T.to_vda_order(self.g, T.shortest_path(self.g, "CELL_1", "SHIP_1"), "EXAMPLE_CELL_1_to_SHIP_1")

    def test_shape(self):
        o = self.order
        self.assertEqual([n["sequenceId"] for n in o["nodes"]], list(range(0, 16, 2)))
        self.assertEqual([e["sequenceId"] for e in o["edges"]], list(range(1, 15, 2)))
        for n in o["nodes"]:
            self.assertTrue(n["released"])
            self.assertEqual(n["nodePosition"]["mapId"], "sort_classroom_v1")
        for i, e in enumerate(o["edges"]):
            self.assertEqual(e["startNodeId"], o["nodes"][i]["nodeId"])
            self.assertEqual(e["endNodeId"], o["nodes"][i + 1]["nodeId"])
            self.assertEqual(e["edgeId"], f"{e['startNodeId']}__{e['endNodeId']}")
            self.assertGreater(e["length"], 0)
        first = o["nodes"][0]["nodePosition"]
        self.assertEqual((first["x"], first["y"], first["theta"]), (0.16, -0.5, 1.5708))
        tp = next(n for n in o["nodes"] if n["nodeId"] == "TP_CELL_1")
        self.assertNotIn("theta", tp["nodePosition"])   # 회전 지점은 방향 자유

    def test_example_file_matches_tool(self):
        with open(EXAMPLE, encoding="utf-8") as f:
            self.assertEqual(json.load(f), self.order)


class RealPassesSlots(unittest.TestCase):
    def test_only_ship_row_edges_pass_ship_1(self):
        g, _, _ = real()
        passing = {e.edge_id: e.passes_slots for e in g.edges.values() if e.passes_slots}
        self.assertEqual(passing, {"PRE_SHIP_1__PRE_SHIP_2": ("SHIP_1",), "PRE_SHIP_2__PRE_SHIP_1": ("SHIP_1",)})

    def test_colocated_charger_park_not_passed(self):
        g, _, _ = real()
        self.assertEqual(T.compute_passes_slots(g, "PRE_CHARGER_1", "CHARGER_1"), ())
        self.assertEqual(T.compute_passes_slots(g, "PRE_PARK", "PARK"), ())


class Rules(unittest.TestCase):
    """검증이 틀린 그래프를 잡는지 (실제 파일을 고친 사본으로)."""

    def setUp(self):
        _, self.gd, self.lay = real()

    def check(self, gd, lay=None):
        lay = self.lay if lay is None else lay
        return T.validate(T.build_graph(gd, lay), lay)

    def edge(self, gd, eid):
        return next(e for e in gd["edges"] if e["edge_id"] == eid)

    def test_reverse_direction_entry_rejected(self):
        gd = copy.deepcopy(self.gd)
        gd["nodes"].append({"node_id": "PRE_X", "x": 0.16, "y": 0.15, "theta": 1.5708})
        gd["edges"].append({"edge_id": "PRE_X__CELL_1", "start": "PRE_X", "end": "CELL_1", "length_m": 0.65,
                            "length_source": "STRAIGHT", "zones": ["HZ_CELL_1"], "docking": True, "reverse": False})
        errs = self.check(gd)
        self.assertTrue(any("반대 방향 진입" in e for e in errs), errs)

    def test_entry_must_be_forward(self):
        gd = copy.deepcopy(self.gd)
        self.edge(gd, "PRE_SHIP_1__SHIP_1")["reverse"] = True
        self.assertTrue(any("PRE_SHIP_1__SHIP_1" in e for e in self.check(gd)))

    def test_rotation_outside_turn_node_rejected(self):
        # PRE_SHIP_2 → PRE_SHIP_1 를 앞으로 달리면 PRE_SHIP_1 에서 돌아야 함
        gd = copy.deepcopy(self.gd)
        self.edge(gd, "PRE_SHIP_2__PRE_SHIP_1")["reverse"] = False
        errs = self.check(gd)
        self.assertTrue(any("회전 지점이 아닌데" in e for e in errs), errs)

    def test_edge_id_rule(self):
        gd = copy.deepcopy(self.gd)
        self.edge(gd, "TP_SHIP__AISLE_M_B")["edge_id"] = "TP_SHIP-AISLE_M_B"
        self.assertTrue(any("edge_id" in e for e in self.check(gd)))

    def test_length_mismatch(self):
        gd = copy.deepcopy(self.gd)
        self.edge(gd, "TP_SHIP__AISLE_M_B")["length_m"] = 0.6
        self.assertTrue(any("length_m" in e for e in self.check(gd)))

    def test_missing_zone_and_extra_zone(self):
        gd = copy.deepcopy(self.gd)
        self.edge(gd, "PRE_CELL_1__CELL_1")["zones"] = []
        self.edge(gd, "TP_CELL_1__PRE_CELL_1")["zones"] = ["HZ_CELL_1"]
        errs = self.check(gd)
        self.assertTrue(any(e.startswith("PRE_CELL_1__CELL_1: zones") for e in errs), errs)
        self.assertTrue(any(e.startswith("TP_CELL_1__PRE_CELL_1: zones") for e in errs), errs)

    def test_one_way_slot_rejected(self):
        gd = copy.deepcopy(self.gd)
        gd["edges"] = [e for e in gd["edges"] if e["edge_id"] != "SHIP_2__PRE_SHIP_2"]
        self.assertIn("SHIP_2: 통로(TP_CELL_1)로 돌아올 수 없음", self.check(gd))

    def test_graph_layout_coord_mismatch(self):
        gd = copy.deepcopy(self.gd)
        next(n for n in gd["nodes"] if n["node_id"] == "TP_CELL_1")["x"] = 0.19
        self.assertTrue(any(e.startswith("TP_CELL_1: graph") for e in self.check(gd)))

    def test_passes_slots_missing(self):
        gd = copy.deepcopy(self.gd)
        del self.edge(gd, "PRE_SHIP_1__PRE_SHIP_2")["passes_slots"]
        self.assertTrue(any(e.startswith("PRE_SHIP_1__PRE_SHIP_2: passes_slots") for e in self.check(gd)))

    def test_passes_slots_wrong(self):
        gd = copy.deepcopy(self.gd)
        self.edge(gd, "TP_SHIP__PRE_SHIP_1")["passes_slots"] = ["SHIP_2"]
        self.edge(gd, "PRE_SHIP_2__PRE_SHIP_1")["passes_slots"] = ["SHIP_2"]
        errs = self.check(gd)
        self.assertTrue(any(e.startswith("TP_SHIP__PRE_SHIP_1: passes_slots") for e in errs), errs)
        self.assertTrue(any(e.startswith("PRE_SHIP_2__PRE_SHIP_1: passes_slots") for e in errs), errs)

    def test_zero_length_edge_rejected(self):
        gd = copy.deepcopy(self.gd)
        gd["edges"].append({"edge_id": "PRE_CHARGER_1__PRE_PARK", "start": "PRE_CHARGER_1", "end": "PRE_PARK",
                            "length_m": 0.0, "length_source": "STRAIGHT", "zones": [], "docking": False, "reverse": False})
        self.assertTrue(any("길이 0" in e for e in self.check(gd)))

    def test_slot_to_slot_edge_rejected(self):
        gd = copy.deepcopy(self.gd)
        gd["edges"].append({"edge_id": "SHIP_1__SHIP_2", "start": "SHIP_1", "end": "SHIP_2", "length_m": 1.15,
                            "length_source": "STRAIGHT", "zones": [], "docking": True, "reverse": False})
        errs = [e for e in self.check(gd) if e.startswith("SHIP_1__SHIP_2")]
        self.assertTrue(errs)
        self.assertTrue(any("접근점(PRE_*)에서만" in e for e in errs), errs)

    def test_slot_exit_must_go_to_own_approach(self):
        gd = copy.deepcopy(self.gd)
        gd["edges"].append({"edge_id": "SHIP_2__PRE_SHIP_1", "start": "SHIP_2", "end": "PRE_SHIP_1", "length_m": 1.8,
                            "length_source": "STRAIGHT", "zones": [], "passes_slots": ["SHIP_1"],
                            "docking": False, "reverse": True})
        self.assertTrue(any("SHIP_2__PRE_SHIP_1: 자리에서 나오면 그 자리 접근점(PRE_SHIP_2)" in e for e in self.check(gd)))

    def test_missing_edge_fields_are_graph_errors(self):
        for key in ("edge_id", "start", "end", "length_m"):
            with self.subTest(key=key):
                gd = copy.deepcopy(self.gd)
                del self.edge(gd, "TP_SHIP__AISLE_M_B")[key]
                with self.assertRaises(T.GraphError):
                    T.build_graph(gd, self.lay)
        gd = copy.deepcopy(self.gd)
        del gd["nodes"][0]["node_id"]
        with self.assertRaises(T.GraphError):
            T.build_graph(gd, self.lay)

    def test_slot_node_coords_only_from_layout(self):
        gd = copy.deepcopy(self.gd)
        next(n for n in gd["nodes"] if n["node_id"] == "CELL_1")["x"] = 0.16
        with self.assertRaises(T.GraphError):
            T.build_graph(gd, self.lay)


class Geometry(unittest.TestCase):
    SQ = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]

    def test_segment_polygon(self):
        hit = T.segment_hits_polygon
        self.assertTrue(hit((0.5, -1), (0.5, 0.5), self.SQ))      # 끝점 안
        self.assertTrue(hit((-1, 0.5), (2, 0.5), self.SQ))        # 가로지름
        self.assertTrue(hit((0.5, -1), (0.5, 0.0), self.SQ))      # 경계에 닿음
        self.assertFalse(hit((0.5, -1), (0.5, -0.01), self.SQ))
        self.assertFalse(hit((-1, 2), (2, 2), self.SQ))
        self.assertTrue(hit((0.2, 0.2), (0.8, 0.8), self.SQ))     # 통째로 안
        self.assertTrue(hit((-1, 2), (1, 0), [(1.0, 0.0), (2.0, 0.0), (2.0, 1.0)]))   # 꼭짓점 (1, 0)에만 닿음
        self.assertTrue(hit((-1, 1), (2, -2), self.SQ))           # 꼭짓점 (0, 0)에만 닿음
        self.assertFalse(hit((-1, 0.99), (0.99, -1), self.SQ))    # 꼭짓점 바로 바깥을 지나감(x + y = −0.01)
        self.assertTrue(hit((-0.5, 0.0), (1.5, 0.0), self.SQ))    # 아래 변을 따라 겹침(공선)
        self.assertTrue(hit((1.0, 2.0), (1.0, 0.5), self.SQ))     # 오른쪽 변 일부와 겹침(공선)
        self.assertFalse(hit((1.5, 0.0), (3.0, 0.0), self.SQ))    # 같은 직선이지만 떨어져 있음

    def test_zones_vertex_and_collinear(self):
        lay = {"slots": [], "zones": [{"zone_id": "Z", "polygon": [[0, 0], [1, 0], [1, 1], [0, 1]]}]}
        nodes = [{"node_id": "AISLE_A", "x": -1.0, "y": 1.0}, {"node_id": "AISLE_B", "x": 2.0, "y": -2.0},
                 {"node_id": "AISLE_C", "x": -0.5, "y": 0.0}, {"node_id": "AISLE_D", "x": 1.5, "y": 0.0},
                 {"node_id": "AISLE_E", "x": -1.0, "y": 0.99}, {"node_id": "AISLE_F", "x": 0.99, "y": -1.0}]
        g = T.build_graph({"map_id": "t", "nodes": nodes, "edges": []}, lay)
        self.assertEqual(T.compute_zones(g, "AISLE_A", "AISLE_B"), ("Z",))   # 꼭짓점만
        self.assertEqual(T.compute_zones(g, "AISLE_C", "AISLE_D"), ("Z",))   # 변을 따라
        self.assertEqual(T.compute_zones(g, "AISLE_E", "AISLE_F"), ())


class LayoutValues(unittest.TestCase):
    """12/4 layout.yaml 변경(DA-08·BD-05·BA-07) 값."""

    def setUp(self):
        self.lay = T.load_yaml(T.LAYOUT_PATH)
        self.slots = T.layout_slots(self.lay)

    def test_da08_heights(self):
        self.assertEqual(self.lay["pallet"]["deck_top_z_m"], 0.100)
        half = self.lay["bin_size_m"][2] / 2
        for sid in ("CELL_1", "CELL_2"):
            for b in self.slots[sid]["bins"]:
                self.assertEqual(b["ref_center_m"][2], 0.14)
                self.assertAlmostEqual(b["ref_center_m"][2], self.lay["pallet"]["deck_top_z_m"] + half)
        self.assertEqual(self.slots["CELL_NUT"]["bins"][0]["ref_center_m"][2], 0.04)

    def test_bins_follow_pallet_offset(self):
        for sid in ("CELL_1", "CELL_2"):
            p = self.slots[sid]["pose"]
            c, s = math.cos(p["theta"]), math.sin(p["theta"])
            for b in self.slots[sid]["bins"]:
                ox, oy = self.lay["bin_on_pallet"][b["part_class"]]["offset_m"]
                self.assertAlmostEqual(b["ref_center_m"][0], p["x"] + c * ox - s * oy, places=3, msg=(sid, b))
                self.assertAlmostEqual(b["ref_center_m"][1], p["y"] + s * ox + c * oy, places=3, msg=(sid, b))

    def test_cell_x_016(self):
        for sid in ("CELL_1", "CELL_2"):
            self.assertEqual(self.slots[sid]["pose"]["x"], 0.16)
            self.assertAlmostEqual(self.slots[sid]["classroom_pose"]["y"], 0.16 + 2.975)
        for z in self.lay["zones"]:
            xs = [q[0] for q in z["polygon"]]
            self.assertEqual((min(xs), max(xs)), (-0.14, 0.46))

    def test_charger_forward_entry(self):
        for sid in ("CHARGER_1", "PARK"):
            self.assertAlmostEqual(self.slots[sid]["pose"]["theta"], math.pi / 2, places=4)
            self.assertAlmostEqual(self.slots[sid]["classroom_pose"]["theta"] - math.pi / 2,
                                   self.slots[sid]["pose"]["theta"], places=4)   # theta_w = theta_c − π/2
        g, _, _ = real()
        e = g.edges["PRE_CHARGER_1__CHARGER_1"]
        self.assertFalse(e.reverse)
        self.assertAlmostEqual(T.edge_heading(g, e), math.pi / 2, places=6)


if __name__ == "__main__":
    unittest.main()
