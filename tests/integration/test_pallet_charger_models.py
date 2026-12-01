"""파레트·충전소 모델과 파레트 붙이기 설정 파일 회귀 시험(4~5주차 로봇 실행 기능, #506).

SDF 글을 직접 읽어 구조·치수·충돌 모양을 확인한다. 치수 상수(scripts/pallet_sdf.py)와 만들어진 SDF가 같은지,
이동 로봇(amr_lowdeck)이 다리 사이로 들어가고 들기 판이 파레트 밑면에 닿지 않는지,
scripts/amr_sdf.py가 만드는 DetachableJoint 플러그인·브리지 토픽이 이름공간 아래인지도 본다.
`gz sdf -k` 검사는 gz 명령이 있는 환경(WSL)에서만 돈다. Gazebo는 띄우지 않는다.
"""

import importlib.util
import os
import shutil
import subprocess
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
MODELS = ROOT / "simulation/models"
AMR_SDF = MODELS / "amr_lowdeck/model.sdf"
STATION = MODELS / "charging_station/model.sdf"
WORLD = ROOT / "simulation/worlds/amr_pallet_test.sdf"
LAUNCH = ROOT / "scripts/amr_spawn.launch.py"
BODY_MARGIN = 0.05     # 다리 안쪽 폭 여유(한쪽, m): Nav2 정차 허용 0.05 m(#470 3.2절)


def load(name):
    """scripts/<name>.py를 모듈로 읽는다(scripts는 패키지가 아님)."""
    spec = importlib.util.spec_from_file_location(name, ROOT / f"scripts/{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def floats(text):
    """공백으로 나뉜 수 글을 실수 목록으로."""
    return [float(v) for v in text.split()]


def model_root(path):
    """SDF 파일의 model 요소."""
    return ET.parse(path).getroot().find("model")


def collisions(model):
    """{충돌 이름: (중심 xyz, 크기 xyz)} — 모두 상자여야 한다."""
    out = {}
    for col in model.iter("collision"):
        box = col.find("geometry/box/size")
        assert box is not None, f"collision {col.get('name')} is not a box"
        pose = floats(col.findtext("pose", "0 0 0 0 0 0"))[:3]
        out[col.get("name")] = (pose, floats(box.text))
    return out


class PalletModels(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.ps = load("pallet_sdf")
        cls.amr = model_root(AMR_SDF)

    def pallet(self, name):
        """파레트 모델 요소."""
        return model_root(MODELS / name / "model.sdf")

    def test_files_match_generator(self):
        """simulation/models/pallet*/ 파일이 pallet_sdf.py 출력과 같다(치수를 한 곳에서 바꿈)."""
        self.assertEqual(self.ps.names(), ["pallet", "pallet_bolt_a", "pallet_bolt_b", "pallet_nut"])
        for name in self.ps.names():
            self.assertEqual((MODELS / name / "model.sdf").read_text(encoding="utf-8"), self.ps.model_sdf(name), name)
            self.assertEqual((MODELS / name / "model.config").read_text(encoding="utf-8"), self.ps.model_config(name))
        self.assertEqual(self.ps.main(["--check"]), 0)

    def test_one_link_named_link_and_few_box_collisions(self):
        """링크는 link 하나(DetachableJoint child_link), 충돌은 상자만 5개(파레트)·10개(상자 포함), 메시 충돌 없음."""
        for name in self.ps.names():
            model = self.pallet(name)
            self.assertEqual([l.get("name") for l in model.findall("link")], ["link"])
            self.assertIsNone(model.find("static"), "pallet must be dynamic (carried)")
            cols = collisions(model)
            self.assertEqual(len(cols), 10 if name in self.ps.BINS else 5, name)
            self.assertFalse(any(c.find("geometry/mesh") is not None for c in model.iter("collision")))

    def test_dimensions_match_constants(self):
        """윗판·다리 크기와 위치가 상수와 같다: 윗판 밑면 UNDERSIDE_Z, 다리는 네 귀퉁이에서 바닥까지."""
        ps = self.ps
        cols = collisions(self.pallet("pallet"))
        (tx, ty, tz), tsize = cols["top"]
        self.assertEqual(tsize, [ps.TOP_X, ps.TOP_Y, ps.TOP_T])
        self.assertAlmostEqual(tz - ps.TOP_T / 2, ps.UNDERSIDE_Z)
        legs = {k: v for k, v in cols.items() if k.startswith("leg_")}
        self.assertEqual(len(legs), 4)
        for (x, y, z), size in legs.values():
            self.assertEqual(size, [ps.LEG, ps.LEG, ps.UNDERSIDE_Z])
            self.assertAlmostEqual(z - size[2] / 2, 0.0)
            self.assertAlmostEqual(abs(x) + ps.LEG / 2, ps.TOP_X / 2)
            self.assertAlmostEqual(abs(y) + ps.LEG / 2, ps.TOP_Y / 2)

    def test_robot_fits_between_legs(self):
        """다리 안쪽 폭이 로봇 몸체 폭 + 양쪽 여유보다 넓고, 몸체 길이보다도 넓다(어느 쪽으로도 들어감)."""
        body = floats(self.amr.find("link[@name='base_link']/collision[@name='body']/geometry/box/size").text)
        gap_x, gap_y = self.ps.leg_inner_gap()
        self.assertGreaterEqual(min(gap_x, gap_y), body[1] + 2 * BODY_MARGIN - 1e-9)
        self.assertGreater(min(gap_x, gap_y), body[0])

    def test_lift_plate_stays_under_pallet(self):
        """들기 판 윗면은 내림 0.17 m·올림 0.20 m이고, 올렸을 때도 파레트 밑면(0.20 m) 위로 올라가지 않는다."""
        lift = self.amr.find("link[@name='lift_link']")
        center = floats(lift.findtext("pose"))[2]
        thick = floats(lift.find("visual[@name='plate']/geometry/box/size").text)[2]
        travel = float(self.amr.find("joint[@name='lift_joint']/axis/limit/upper").text)
        lowered_top = center + thick / 2
        self.assertAlmostEqual(lowered_top, 0.17)
        self.assertGreaterEqual(self.ps.UNDERSIDE_Z - lowered_top, travel - 1e-9)
        body_top = 0.085 + floats(self.amr.find("link[@name='base_link']/collision[@name='body']/geometry/box/size").text)[2] / 2
        self.assertGreater(self.ps.UNDERSIDE_Z, body_top + 0.02)

    def test_bin_matches_sort_bin_models(self):
        """상자 조각은 sort_bin_* 모델과 같은 크기·상대 위치이고 윗판 위에 놓이며, 색도 같다."""
        for name, (bin_model, amb, dif) in self.ps.BINS.items():
            ref = collisions(model_root(MODELS / bin_model / "model.sdf"))
            got = collisions(self.pallet(name))
            pairs = {"floor": "bin_floor", "wall_py": "bin_wall_py", "wall_ny": "bin_wall_ny",
                     "wall_px": "bin_wall_px", "wall_nx": "bin_wall_nx"}
            for r, g in pairs.items():
                (rx, ry, rz), rsize = ref[r]
                (gx, gy, gz), gsize = got[g]
                for a, b in zip(rsize, gsize):
                    self.assertAlmostEqual(a, b, msg=(name, g))
                self.assertAlmostEqual(gx, rx)
                self.assertAlmostEqual(gy, ry)
                self.assertAlmostEqual(gz - self.ps.top_z(), rz, msg=(name, g))
            ref_mat = model_root(MODELS / bin_model / "model.sdf").find("link/visual/material")
            mat = self.pallet(name).find("link/visual[@name='bin_visual']/material")
            self.assertEqual(floats(mat.findtext("ambient"))[:3], floats(ref_mat.findtext("ambient"))[:3])
            self.assertEqual(floats(mat.findtext("diffuse"))[:3], floats(ref_mat.findtext("diffuse"))[:3])

    def test_mass_and_inertia_are_physical(self):
        """질량은 양수이고 SDF와 계산값이 같으며, 관성은 양수이고 삼각 부등식을 지킨다."""
        for name in self.ps.names():
            m, cz, ixx, iyy, izz = self.ps.mass_properties(name in self.ps.BINS)
            inertial = self.pallet(name).find("link/inertial")
            self.assertAlmostEqual(float(inertial.findtext("mass")), m, places=5)
            self.assertAlmostEqual(floats(inertial.findtext("pose"))[2], cz, places=5)
            self.assertGreater(m, 0)
            self.assertTrue(ixx > 0 and iyy > 0 and izz > 0)
            self.assertLessEqual(izz, ixx + iyy)
            self.assertLessEqual(ixx, iyy + izz)
            self.assertLessEqual(iyy, ixx + izz)

    def test_provisional_values_are_marked(self):
        """가안 치수·질량에 「가안」과 담당자 D와 정한다는 표시가 생성 SDF와 스크립트에 있다."""
        text = (MODELS / "pallet/model.sdf").read_text(encoding="utf-8")
        self.assertIn("가안", text)
        self.assertIn("담당자 D", text)
        src = (ROOT / "scripts/pallet_sdf.py").read_text(encoding="utf-8")
        self.assertIn("가안", src)
        self.assertIn("#470", src)


class PalletAttachHelper(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.helper = load("amr_sdf")

    def test_base_model_has_no_detachable_plugin(self):
        """기본 model.sdf에는 DetachableJoint가 없다(파레트 이름은 생성할 때 amr_sdf.py가 넣음)."""
        model = model_root(AMR_SDF)
        self.assertFalse([p for p in model.findall("plugin") if "detachable" in p.get("filename", "")])

    def test_one_plugin_per_pallet_under_namespace(self):
        """파레트마다 플러그인 하나, 부모 lift_link·자식 링크 link, 토픽 세 개가 amr1/pallet/<파레트>/ 아래다."""
        pallets = ["pallet_bolt_a", "pallet_bolt_b", "pallet_nut"]
        model = ET.fromstring(self.helper.namespaced_sdf_text("amr1", pallets=pallets)).find("model")
        plugs = [p for p in model.findall("plugin") if p.get("filename") == "gz-sim-detachable-joint-system"]
        self.assertEqual([p.findtext("child_model") for p in plugs], pallets)
        for p, name in zip(plugs, pallets):
            self.assertEqual(p.get("name"), "gz::sim::systems::DetachableJoint")
            self.assertEqual(p.findtext("parent_link"), "lift_link")
            self.assertEqual(p.findtext("child_link"), "link")
            for kind, tag in (("attach", "attach_topic"), ("detach", "detach_topic"), ("state", "output_topic")):
                self.assertEqual(p.findtext(tag), f"amr1/pallet/{name}/{kind}")
        self.assertIsNotNone(model.find("link[@name='lift_link']"))

    def test_no_pallets_keeps_old_output(self):
        """파레트를 주지 않으면 이름공간 사본은 #474 때와 같다(플러그인 없음)."""
        model = ET.fromstring(self.helper.namespaced_sdf_text("amr1")).find("model")
        self.assertFalse([p for p in model.findall("plugin") if "detachable" in p.get("filename", "")])
        self.assertEqual(self.helper.namespaced_sdf_text(""), AMR_SDF.read_text(encoding="utf-8"))

    def test_bridge_adds_pallet_topics(self):
        """브리지는 파레트마다 attach·detach(ROS→Gazebo, Empty)와 state(Gazebo→ROS, 문자열)를 더한다."""
        ents = {e["ros_topic_name"]: e for e in self.helper.bridge_entries("amr1", ["pallet_nut"])}
        self.assertEqual(len(ents), len(self.helper.TOPICS) + 3)
        for kind in ("attach", "detach"):
            e = ents[f"pallet/pallet_nut/{kind}"]
            self.assertEqual((e["direction"], e["ros_type_name"], e["gz_type_name"]),
                             ("ROS_TO_GZ", "std_msgs/msg/Empty", "gz.msgs.Empty"))
            self.assertEqual(e["gz_topic_name"], f"amr1/pallet/pallet_nut/{kind}")
        state = ents["pallet/pallet_nut/state"]
        self.assertEqual((state["direction"], state["ros_type_name"], state["gz_type_name"]),
                         ("GZ_TO_ROS", "std_msgs/msg/String", "gz.msgs.StringMsg"))
        self.assertEqual(len(self.helper.bridge_entries("amr1")), len(self.helper.TOPICS))

    def test_attach_request_uses_entity_id(self):
        """실행 중 붙이기 요청은 로봇을 엔티티 번호로 가리키고(이름은 8.15에서 실패) 플러그인과 토픽을 담는다."""
        req = self.helper.attach_system_request(12, "amr1", "pallet_bolt_a")
        self.assertTrue(req.startswith("entity { id: 12 }"))
        self.assertIn('filename: "gz-sim-detachable-joint-system"', req)
        self.assertIn("<child_model>pallet_bolt_a</child_model>", req)
        self.assertIn("amr1/pallet/pallet_bolt_a/attach", req)
        for bad in (0, -1, "amr1", True):
            with self.assertRaises(ValueError):
                self.helper.attach_system_request(bad, "amr1", "pallet_bolt_a")

    def test_model_entity_id_parsed_from_gz_model(self):
        """`gz model -m` 출력의 `Model: [번호]`를 읽고, 없으면 ValueError."""
        self.assertEqual(self.helper.model_entity_id("Requesting state for world [w]...\n\nModel: [12]\n  - Name: amr1\n"), 12)
        with self.assertRaises(ValueError):
            self.helper.model_entity_id("Requesting state ...\nNo model named <amr1> was found")

    def test_bad_pallet_names_rejected(self):
        """빈 이름·슬래시·공백이 든 파레트 이름과 모르는 토픽 종류는 ValueError."""
        for bad in ("", "a/b", "a b"):
            with self.assertRaises(ValueError):
                self.helper.pallet_topic("amr1", bad, "attach")
        with self.assertRaises(ValueError):
            self.helper.pallet_topic("amr1", "pallet_nut", "lift")
        self.assertEqual(self.helper.pallet_topic("", "pallet_nut", "state"), "pallet/pallet_nut/state")

    def test_launch_declares_pallet_arguments(self):
        """launch에 pallets·pallet_plugins_in_sdf 인자가 있고 기본은 SDF에 넣지 않음이다."""
        text = LAUNCH.read_text(encoding="utf-8")
        self.assertIn('DeclareLaunchArgument("pallets", default_value=""', text)
        self.assertIn('DeclareLaunchArgument("pallet_plugins_in_sdf", default_value="false"', text)


class ChargingStationAndWorld(unittest.TestCase):
    def test_station_static_with_one_post_collision(self):
        """충전소는 정적이고 충돌은 뒤 기둥 상자 하나뿐이다(패드는 겉모양만이라 로봇이 올라섬)."""
        model = model_root(STATION)
        self.assertEqual(model.findtext("static"), "true")
        cols = collisions(model)
        self.assertEqual(list(cols), ["post"])
        pad = model.find("link/visual[@name='pad']")
        self.assertIsNotNone(pad)

    def test_post_clear_of_parked_robot(self):
        """원점에 선 로봇(몸체 반 길이 0.20 m)과 기둥 앞면 사이에 틈이 있고, 기둥은 라이다 높이(0.08 m)를 덮는다."""
        (x, _, z), (sx, _, sz) = collisions(model_root(STATION))["post"]
        body = floats(model_root(AMR_SDF).find("link[@name='base_link']/collision[@name='body']/geometry/box/size").text)
        self.assertGreater(abs(x) - sx / 2, body[0] / 2)
        self.assertLessEqual(z - sz / 2, 0.08)
        self.assertGreaterEqual(z + sz / 2, 0.08)

    def test_station_notes_reference_radius(self):
        """충전 반경 참고값 0.8 m와 범위 밖(배터리 노드)이 주석에만 있다."""
        text = STATION.read_text(encoding="utf-8")
        self.assertIn("0.8 m", text)
        self.assertIn("범위 밖", text)

    def test_world_places_three_pallets_and_station(self):
        """시험 월드에 파레트 3개(상자 3색)와 충전소 1개가 있고, 볼트 A 파레트는 로봇 정면 +x 1.0 m다."""
        world = ET.parse(WORLD).getroot().find("world")
        inc = {i.findtext("name"): (i.findtext("uri"), floats(i.findtext("pose"))) for i in world.findall("include")}
        self.assertEqual(set(inc), {"pallet_bolt_a", "pallet_bolt_b", "pallet_nut", "charging_station"})
        for name, (uri, _) in inc.items():
            self.assertEqual(uri, f"model://{name}")
        self.assertEqual(inc["pallet_bolt_a"][1][:2], [1.0, 0.0])
        ys = sorted(inc[n][1][1] for n in ("pallet_bolt_a", "pallet_bolt_b", "pallet_nut"))
        self.assertTrue(all(b - a > 0.48 for a, b in zip(ys, ys[1:])), ys)
        self.assertEqual(float(world.find("physics/max_step_size").text), 0.001)
        self.assertEqual(float(world.find("physics/real_time_factor").text), 1.0)

    @unittest.skipUnless(shutil.which("gz"), "gz 명령 없음")
    def test_gz_sdf_check(self):
        """gz sdf -k가 파레트 4개·충전소·시험 월드·파레트 플러그인을 넣은 로봇 사본을 모두 Valid로 본다."""
        helper = load("amr_sdf")
        robot = Path(helper.make_robot_sdf("amr1", pallets=["pallet_bolt_a", "pallet_bolt_b", "pallet_nut"]))
        env = dict(os.environ, SDF_PATH=str(MODELS))
        files = [MODELS / n / "model.sdf" for n in load("pallet_sdf").names()] + [STATION, WORLD, robot]
        try:
            for f in files:
                done = subprocess.run(["gz", "sdf", "-k", str(f)], capture_output=True, text=True, timeout=60, env=env)
                self.assertEqual(done.returncode, 0, f"{f}: {done.stdout}{done.stderr}")
                self.assertIn("Valid", done.stdout)
        finally:
            robot.unlink()


if __name__ == "__main__":
    unittest.main()
