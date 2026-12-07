"""색으로 상자를 찾아 「현재 놓을 상자 표」에 맞춰 내는 노드 (B파트 담당자, 인식·주행).

계획 §2.8.3, E 협업 요청 EB-01, B 인식·주행 상세설계 §5, D 지도·좌표 상세설계 §7.3(BinObservation 필드 안).

입력
  /overview_cam/image          sensor_msgs/Image (분류 셀 고정 관전 카메라 960x720, sim_sort_cell.launch.py 브리지)
  /central_agent/place_table   eyetoarm_interfaces/PlaceTable (E). 없으면(인터페이스 미빌드·E 미실행) 세 색 모두 찾음
출력 (임시: 메시지 정의 전까지 JSON 문자열. 필드는 D §7.3 BinObservation 안과 같은 이름)
  /b/bin_observations          std_msgs/String, JSON:
    {"stamp_ns":…, "observations":[{stamp_ns, frame_id, camera, color, part_class, slot_id, generation,
      center_m[3], top_z_m, yaw_rad, confidence, found, bin_id, u, v, area_px, plane_z_m}]}
    - center_m: 색 영역 중심 픽셀을 world 평면 z = plane_z_m(상자 바닥 높이)에 내린 점(m). world = base_link.
    - top_z_m·yaw_rad: 아직 재지 않음 → null(D §7.3 「모르면 NaN」, D §7.1 7번: 자리 표 기준 높이를 씀).
    - 못 찾으면 found=false, center_m=null.

카메라 자세는 TF에 없어(overview_cam은 Gazebo 영상만 냄, sort_cell.sdf 94~95행) SDF 값으로 계산한다:
    world → camera_link : sort_cell.sdf 100행 pose (1.489 0.131 1.04, rpy 0 0.6025 3.1237)
    camera_link → 광학   : overview_camera/model.sdf 31행 rpy(-π/2, 0, -π/2)
    K                    : 960x720, horizontal_fov 1.0034063702 (model.sdf 24~25행), 왜곡 0

자리별 찾기 (D 요청 DB-05, --layout):
  D config/logistics/layout.yaml의 slots[].bins[] = (slot_id, 종류)별 상자 기준 가운데. 셀에 같은 색 상자가 둘이라
  (slot_id, 종류)마다 그 색 영역 중 기준에서 R_MATCH_M(0.10 m, D §7.2) 안의 가장 가까운 것을 고름.
  평면 높이 = 기준 가운데 z − 상자 높이 반(BIN_HALF_H_M) = 상자 바닥(파레트 윗면 0.100 m, A #542).
  - 표(E PlaceTable)가 있으면 그 항목의 slot_id로, 없으면 layout의 모든 (자리, 종류)를 냄
  - 기준이 카메라 화면 밖이면 found=false, in_view=false (강의실 월드 너트 상자 (0.55, 4.87)는 overview_cam 밖)
  - layout에 없는 slot_id(옛 이름 등)는 예전처럼 그 색의 가장 큰 영역

아직 안 한 것(TODO)
  - 상자 윗면 높이·yaw 측정

    source /opt/ros/jazzy/setup.bash && source robot_ws/install/setup.bash   # PlaceTable을 쓰려면
    python3 scripts/b_color_bin_observer.py [--plane-z 0.100]     # 상자 바닥 높이(기본 0, 파레트 윗면 0.100, A #542)
    python3 scripts/b_color_bin_observer.py --layout config/logistics/layout.yaml   # 자리별 찾기(DB-05)
    python3 scripts/b_color_bin_observer.py --image <저장 영상.png>  # ROS 없이 영상 한 장
    python3 scripts/b_color_bin_observer.py --selftest   # ROS 없이 투영 영상으로 색 찾기·좌표 확인
"""
import argparse
import json
import sys

from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))
from eyetoarm.calibration.profile import from_fov  # noqa: E402
from eyetoarm.transforms.planar_transform import make_T, pixels_to_w, rot_rpy, w_to_image  # noqa: E402

CAMERA = "overview_cam"
FRAME_ID = "world"
PROFILE = from_fov(960, 720, 1.0034063702, "overview_cam_optical_frame")
T_W_C = (make_T(rot_rpy(0.0, 0.6025, 3.1237), [1.489, 0.131, 1.04])
         @ make_T(rot_rpy(-np.pi / 2, 0.0, -np.pi / 2), [0.0, 0.0, 0.0]))
# 색 영역 중심을 내릴 평면 = 상자 바닥 높이(m). sort_cell 실제 영상 측정(2026-12-02): 평면 0.00 → 볼트 A 1.1 cm·
# 볼트 B 0.4 cm·너트 6.3 cm, 0.04 → 2.5·2.6·2.9 cm. 놓는 목표는 볼트만(D §7)이라 0.00. 파레트 위 상자면 0.100(A #542 파레트 윗면)
PLANE_Z_M = 0.0

# 상자 색 → OpenCV HSV(H 0~179) 구간. sort_cell 관전 카메라 실제 영상에서 잰 값(2026-12-02):
#   볼트 A 파랑 H≈105 / 볼트 B 초록 H 74~75·S 100~108 / 너트 주황 H≈18.
#   벨트도 초록(H 68~69, S 151~156)이라 초록은 S 상한 130으로 벨트를 뺌(벨트 픽셀 0개 확인).
COLOR_HSV = {
    "blue": ((95, 80, 60), (125, 255, 255)),
    "green": ((72, 85, 60), (80, 130, 255)),
    "orange": ((5, 80, 60), (25, 255, 255)),
}
DEFAULT_TABLE = {  # 표가 없을 때: 부품 종류 → (색, bin_id, 세대, slot_id)
    "BOLT_A": ("blue", "sort_bin_bolt_a", 0, ""),
    "BOLT_B": ("green", "sort_bin_bolt_b", 0, ""),
    "NUT": ("orange", "sort_bin_nut", 0, ""),
}
MIN_AREA_PX = 200
R_MATCH_M = 0.10         # 기준 가운데에서 이 거리 안만 같은 상자로 봄 (D §7.2 r_match)
BIN_HALF_H_M = 0.04      # 상자 높이 0.08의 반 (D layout.yaml bin_size_m)
PART_COLOR = {"BOLT_A": "blue", "BOLT_B": "green", "NUT": "orange"}   # 계획 §2.8.3


def load_refs(path):
    """layout.yaml → {(slot_id, part_class): (x, y, z)} 상자 기준 가운데(world)."""
    import yaml
    d = yaml.safe_load(Path(path).read_text())
    refs = {}
    for slot in d.get("slots", []):
        for b in slot.get("bins", []) or []:
            refs[(slot["slot_id"], b["part_class"])] = tuple(float(v) for v in b["ref_center_m"])
    return refs


def table_from_refs(refs):
    """표가 없을 때: layout의 모든 (자리, 종류) → [(종류, 색, bin_id, 세대, slot_id)]."""
    return [(pc, PART_COLOR.get(pc, ""), "", 0, slot) for (slot, pc) in sorted(refs)]


def find_blobs(bgr: np.ndarray, color: str):
    """해당 색 영역들의 (u, v, 넓이), 넓이 큰 순. MIN_AREA_PX 미만은 뺌."""
    lo, hi = COLOR_HSV[color]
    mask = cv2.inRange(cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV), np.array(lo), np.array(hi))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in contours:
        area = cv2.contourArea(c)
        if area >= MIN_AREA_PX:
            m = cv2.moments(c)
            out.append((m["m10"] / m["m00"], m["m01"] / m["m00"], area))
    return sorted(out, key=lambda b: -b[2])


def in_view(point):
    """world 점이 카메라 앞·화면 안인지."""
    pc = np.linalg.inv(T_W_C) @ np.array([*point, 1.0])
    if pc[2] <= 0:
        return False
    u, v = w_to_image([point], PROFILE.K, PROFILE.dist, T_W_C)[0]
    return bool(0 <= u < PROFILE.width and 0 <= v < PROFILE.height)   # numpy bool이면 JSON으로 못 냄(DB-10 Gazebo에서 확인)


def find_color(bgr: np.ndarray, color: str):
    """가장 큰 해당 색 영역의 중심 (u, v, 넓이). 없으면 None."""
    lo, hi = COLOR_HSV[color]
    mask = cv2.inRange(cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV), np.array(lo), np.array(hi))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    c = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(c)
    if area < MIN_AREA_PX:
        return None
    m = cv2.moments(c)
    return m["m10"] / m["m00"], m["m01"] / m["m00"], area


def observe(bgr, table, stamp_ns=0, plane_z=PLANE_Z_M, refs=None):
    """table: {종류: (색, bin_id, 세대, slot_id)} 또는 [(종류, 색, bin_id, 세대, slot_id)]. refs: load_refs 결과."""
    rows = [(k, *v) for k, v in table.items()] if isinstance(table, dict) else list(table)
    refs = refs or {}
    out = []
    for part_class, color, bin_id, generation, slot_id in rows:
        ref = refs.get((slot_id, part_class))
        z = plane_z if ref is None else round(ref[2] - BIN_HALF_H_M, 4)
        visible = True if ref is None else in_view(ref)
        hit, center = None, None
        if color in COLOR_HSV and visible:
            if ref is None:
                hit = find_color(bgr, color)
                if hit is not None:
                    x, y = pixels_to_w([[hit[0], hit[1]]], PROFILE.K, PROFILE.dist, T_W_C, z)[0]
                    center = [round(float(x), 4), round(float(y), 4), z]
            else:
                best = None
                for b in find_blobs(bgr, color):
                    x, y = pixels_to_w([[b[0], b[1]]], PROFILE.K, PROFILE.dist, T_W_C, z)[0]
                    d = float(np.hypot(x - ref[0], y - ref[1]))
                    if d <= R_MATCH_M and (best is None or d < best[0]):
                        best = (d, b, [round(float(x), 4), round(float(y), 4), z])
                if best is not None:
                    hit, center = best[1], best[2]
        out.append({
            "stamp_ns": stamp_ns, "frame_id": FRAME_ID, "camera": CAMERA, "color": color,
            "part_class": part_class, "slot_id": slot_id, "generation": int(generation),
            "center_m": center, "top_z_m": None, "yaw_rad": None,
            "confidence": 0.0 if hit is None else 1.0,  # 아직 이진값(찾음/못 찾음)
            "found": hit is not None, "bin_id": bin_id, "plane_z_m": z, "in_view": visible,
            "u": None if hit is None else round(hit[0], 1),
            "v": None if hit is None else round(hit[1], 1),
            "area_px": None if hit is None else int(hit[2]),
        })
    return out


def selftest():
    """sort_cell 상자 자리(frames.yaml bins)의 z=PLANE_Z_M 사각형을 같은 카메라로 투영해 그리고, 되돌린 좌표를 비교."""
    img = np.full((PROFILE.height, PROFILE.width, 3), 128, np.uint8)
    # 색 = 실제 렌더 영상에서 잰 HSV 중앙값(COLOR_HSV 주석)
    truth = {"BOLT_A": ((0.72, -0.05), (105, 131, 170), 1.5708), "BOLT_B": ((0.72, 0.17), (74, 101, 190), 1.5708),
             "NUT": ((0.55, 0.70), (18, 140, 140), 0.0)}
    for (cx, cy), hsv, yaw in truth.values():
        bgr = cv2.cvtColor(np.uint8([[hsv]]), cv2.COLOR_HSV2BGR)[0, 0].tolist()
        c, s_ = np.cos(yaw), np.sin(yaw)
        corners = [(cx + c * dx - s_ * dy, cy + s_ * dx + c * dy, PLANE_Z_M)
                   for dx, dy in ((-0.08, -0.06), (0.08, -0.06), (0.08, 0.06), (-0.08, 0.06))]
        px = w_to_image(corners, PROFILE.K, PROFILE.dist, T_W_C).astype(np.int32)
        cv2.fillPoly(img, [px], bgr)
    ok = True
    for o in observe(img, DEFAULT_TABLE):
        (tx, ty), _, _ = truth[o["part_class"]]
        err = None if o["center_m"] is None else float(np.hypot(o["center_m"][0] - tx, o["center_m"][1] - ty))
        good = err is not None and err < 0.01
        ok &= good
        print(o["part_class"], o["color"], o["center_m"], "truth", (tx, ty), "err_m", None if err is None else round(err, 4))
    print("selftest", "OK" if ok else "FAIL")
    return 0 if ok else 1


def run_ros(plane_z, refs=None):
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    try:
        from eyetoarm_interfaces.msg import PlaceTable
    except ImportError:
        PlaceTable = None

    PLANE_Z = plane_z

    class Observer(Node):
        def __init__(self):
            super().__init__("b_color_bin_observer")
            self.bridge = CvBridge()
            self.table = table_from_refs(refs) if refs else dict(DEFAULT_TABLE)
            self.pub = self.create_publisher(String, "/b/bin_observations", 10)
            self.create_subscription(Image, "/overview_cam/image", self.on_image, 1)
            if PlaceTable is not None:
                self.create_subscription(PlaceTable, "/central_agent/place_table", self.on_table, 10)
            else:
                self.get_logger().warn("eyetoarm_interfaces 없음 → 놓을 상자 표 없이 세 색 모두 찾음")

        def on_table(self, msg):
            # 활성 상자만, 종류별 세대 그대로. 표가 바뀌면 다음 영상부터 새 세대로 냄(옛 세대 관측은 내지 않음).
            self.table = [(e.part_class, e.color, e.bin_id, e.generation, e.slot_id) for e in msg.entries if e.active]

        def on_image(self, msg):
            bgr = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            self.pub.publish(String(data=json.dumps(
                {"stamp_ns": stamp_ns, "observations": observe(bgr, self.table, stamp_ns, PLANE_Z, refs)},
                ensure_ascii=False)))

    rclpy.init()
    node = Observer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--selftest", action="store_true", help="ROS 없이 투영 영상으로 색 찾기·좌표 확인")
    ap.add_argument("--plane-z", type=float, default=PLANE_Z_M, help="색 영역 중심을 내릴 world 평면 높이(m)")
    ap.add_argument("--image", help="ROS 없이 저장한 영상 한 장을 관측해 JSON 출력")
    ap.add_argument("--layout", help="D layout.yaml — (자리, 종류)별 상자 기준 가운데로 찾음(DB-05)")
    a = ap.parse_args()
    refs = load_refs(a.layout) if a.layout else None
    if a.selftest:
        sys.exit(selftest())
    if a.image:
        table = table_from_refs(refs) if refs else DEFAULT_TABLE
        print(json.dumps(observe(cv2.imread(a.image), table, 0, a.plane_z, refs), ensure_ascii=False, indent=1))
        sys.exit(0)
    sys.exit(run_ros(a.plane_z, refs))
