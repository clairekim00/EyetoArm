"""라이다로 파레트 다리 2개를 찾아 도킹 목표 자세를 내는 노드 (B파트 담당자, 인식·주행).

B 상세설계 §4.1 2번(정렬 확인), D 지도·좌표 상세설계 §6.4 ①(도킹 마지막 정렬은 파레트 인식 기준 — B 동의 2026-12-02).
opennav_docking의 SimpleNonChargingDock이 `use_external_detection_pose: true`일 때 읽는 토픽으로 낸다.

입력   /amr1/scan                 sensor_msgs/LaserScan (앞쪽 −90°~+90°, lidar_link)
출력   /amr1/detected_dock_pose   geometry_msgs/PoseStamped (lidar_link 기준 파레트 가운데, 방향 = 로봇이 들어갈 방향)
       → 도킹 서버가 fixed_frame(odom)으로 바꿔 씀. 도킹 목표 = 파레트 가운데에 base_link(D §6.3)

찾는 법
  1. 스캔 점을 이웃 거리로 묶고 폭이 좁은 덩어리(다리 0.03 m)만 다리 후보로 둠
  2. 두 후보 사이가 다리 중심 간격 0.45 m(A 파레트: 다리 중심 ±0.225 m, BA-03)에 가까운 짝을 찾음
  3. 짝의 가운데에서 로봇 반대쪽 법선 방향으로 ±0.225 m → 앞 다리 짝이면 +, 뒤 다리 짝이면 − 가 파레트 가운데
  4. 처음에는 법선이 로봇 앞 방향과 가장 가깝고 가까운 짝의 「앞 다리」 가설, 그 뒤로는 직전 추정에 가장 가까운 가설
     (들어가는 동안 앞 다리가 옆으로 빠져 안 보여도 뒤 다리 짝으로 이어짐)

    source /opt/ros/jazzy/setup.bash
    python3 scripts/b_pallet_dock_detector.py [--ns amr1]
    python3 scripts/b_pallet_dock_detector.py --selftest   # ROS 없이 합성 스캔으로 확인
"""
import argparse
import math
import sys

import numpy as np

LEG_HALF_SPACING_M = 0.225   # 다리 중심 ±0.225 m (A 상세설계 §4.2, BA-03)
PAIR_SPACING_M = 2 * LEG_HALF_SPACING_M
PAIR_TOL_M = 0.04            # 짝 간격 허용(가안: 다리 폭 0.03 + 스캔 오차)
LEG_MAX_WIDTH_M = 0.08       # 다리 후보 덩어리 최대 폭(가안)
LEG_HALF_WIDTH_M = 0.015     # 라이다는 다리 앞면만 봄 → 덩어리 중심을 광선 방향으로 다리 반 폭만큼 밀어 다리 중심으로
CLUSTER_GAP_M = 0.05         # 이웃 점을 한 덩어리로 묶는 거리(가안)
MAX_RANGE_M = 2.0            # 이보다 먼 점은 보지 않음(준비 자세 0.65 m 앞이면 충분, 가안)
MAX_FIRST_ANGLE_RAD = math.radians(35)   # 첫 추정: 파레트 방향이 로봇 앞에서 이 각도 안(가안)
TRACK_GATE_M = 0.15          # 그 뒤: 직전 추정에서 이 거리 안의 가설만(가안, 10 Hz·저속이면 한 번에 수 cm)
TRACK_GATE_YAW_RAD = math.radians(20)    # 그 뒤: 방향도 이 안. 파레트가 정사각이라 옆 다리 짝(앞·뒤 다리)도 간격 0.45 m로
                                         # 가운데는 맞고 방향만 90° 틀린 가설이 나오기 때문(합성 스캔 시험에서 확인)


def scan_points(ranges, angle_min, angle_inc, range_min, range_max):
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_inc * np.arange(r.size)
    ok = np.isfinite(r) & (r >= range_min) & (r <= min(range_max, MAX_RANGE_M))
    return np.column_stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])])


def leg_candidates(pts):
    """스캔 순서대로 이웃 점을 묶어 폭이 좁은 덩어리의 중심을 돌려준다."""
    if len(pts) == 0:
        return []
    groups, cur = [], [pts[0]]
    for p in pts[1:]:
        if np.hypot(*(p - cur[-1])) <= CLUSTER_GAP_M:
            cur.append(p)
        else:
            groups.append(cur)
            cur = [p]
    groups.append(cur)
    out = []
    for g in groups:
        g = np.asarray(g)
        if np.hypot(*(g[-1] - g[0])) <= LEG_MAX_WIDTH_M:
            c = g.mean(axis=0)
            out.append(c + LEG_HALF_WIDTH_M * c / np.hypot(*c))
    return out


def hypotheses(legs):
    """다리 짝마다 (가운데 x, y, yaw, 앞다리 가설인지, 짝 가운데까지 거리) 목록."""
    out = []
    for i in range(len(legs)):
        for j in range(i + 1, len(legs)):
            p, q = legs[i], legs[j]
            if abs(np.hypot(*(q - p)) - PAIR_SPACING_M) > PAIR_TOL_M:
                continue
            m = (p + q) / 2
            d = (q - p) / np.hypot(*(q - p))
            n = np.array([d[1], -d[0]])
            if n @ m < 0:
                n = -n                      # 로봇에서 멀어지는 쪽
            yaw = math.atan2(n[1], n[0])
            dist = float(np.hypot(*m))
            for front, sign in ((True, 1.0), (False, -1.0)):
                c = m + sign * LEG_HALF_SPACING_M * n
                out.append((float(c[0]), float(c[1]), yaw, front, dist))
    return out


def _dyaw(a, b):
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


def choose(hyps, last):
    """직전 추정(last = (x, y, yaw) 또는 None)에 맞는 가설 하나. 없으면 None."""
    if last is None:
        firsts = [h for h in hyps if h[3] and abs(h[2]) <= MAX_FIRST_ANGLE_RAD]
        return min(firsts, key=lambda h: (abs(h[2]), h[4]), default=None)
    near = [h for h in hyps if math.hypot(h[0] - last[0], h[1] - last[1]) <= TRACK_GATE_M
            and _dyaw(h[2], last[2]) <= TRACK_GATE_YAW_RAD]
    return min(near, key=lambda h: math.hypot(h[0] - last[0], h[1] - last[1]), default=None)


def synth_scan(robot_x, robot_y, robot_yaw, pallet_x, pallet_y, pallet_yaw, lidar_x=0.19):
    """파레트 다리 4개(0.03 m 사각 기둥을 원으로 근사)만 있는 합성 스캔 (−90°~+90°, 181점)."""
    ang = np.radians(np.linspace(-90, 90, 181))
    lx = robot_x + lidar_x * math.cos(robot_yaw)
    ly = robot_y + lidar_x * math.sin(robot_yaw)
    legs = []
    for sx in (1, -1):
        for sy in (1, -1):
            ox, oy = sx * LEG_HALF_SPACING_M, sy * LEG_HALF_SPACING_M
            legs.append((pallet_x + ox * math.cos(pallet_yaw) - oy * math.sin(pallet_yaw),
                         pallet_y + ox * math.sin(pallet_yaw) + oy * math.cos(pallet_yaw)))
    ranges = np.full(ang.size, np.inf)
    for k, a in enumerate(ang):
        dx, dy = math.cos(robot_yaw + a), math.sin(robot_yaw + a)
        for cx, cy in legs:
            fx, fy = cx - lx, cy - ly
            t = fx * dx + fy * dy
            if t <= 0:
                continue
            if (fx - t * dx) ** 2 + (fy - t * dy) ** 2 <= 0.015 ** 2:
                ranges[k] = min(ranges[k], t - 0.015)
    return ranges, -math.pi / 2, math.radians(1.0), lx, ly


def selftest():
    """준비 자세(파레트 가운데 0.65 m 앞, 옆 0.03 m·3° 틀어짐)에서 파레트 가운데까지 직진하며 추정 오차를 본다."""
    pallet = (1.0, 0.0, 0.0)
    last, worst, n_ok, n = None, 0.0, 0, 0
    for s in np.linspace(0.0, 0.65, 27):
        rx, ry, ryaw = 1.0 - 0.65 + s, 0.03, math.radians(3)
        ranges, amin, ainc, lx, ly = synth_scan(rx, ry, ryaw, *pallet)
        pts = scan_points(ranges, amin, ainc, 0.05, 8.0)
        h = choose(hypotheses(leg_candidates(pts)), last)
        n += 1
        if h is None:
            continue
        last = (h[0], h[1], h[2])
        # lidar 기준 → world
        wx = lx + h[0] * math.cos(ryaw) - h[1] * math.sin(ryaw)
        wy = ly + h[0] * math.sin(ryaw) + h[1] * math.cos(ryaw)
        wyaw = ryaw + h[2]
        err = math.hypot(wx - pallet[0], wy - pallet[1])
        worst = max(worst, err)
        n_ok += 1
        if abs(math.atan2(math.sin(wyaw), math.cos(wyaw))) > math.radians(2):
            print(f"yaw err at s={s:.2f}: {math.degrees(wyaw):.2f} deg")
            worst = max(worst, 1.0)
    print(f"detected {n_ok}/{n} steps, worst center error {worst * 1000:.1f} mm")
    ok = n_ok >= n - 2 and worst < 0.01
    print("selftest", "OK" if ok else "FAIL")
    return 0 if ok else 1


def run_ros(ns):
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan

    class Detector(Node):
        def __init__(self):
            super().__init__("b_pallet_dock_detector", namespace=ns)
            self.last = None
            self.pub = self.create_publisher(PoseStamped, "detected_dock_pose", 10)
            self.create_subscription(LaserScan, "scan", self.on_scan, 10)

        def on_scan(self, msg):
            pts = scan_points(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max)
            h = choose(hypotheses(leg_candidates(pts)), self.last)
            if h is None:
                self.last = None          # 놓치면 다음에는 처음 규칙으로 다시 찾음
                return
            self.last = (h[0], h[1], h[2])
            out = PoseStamped()
            out.header = msg.header
            out.pose.position.x, out.pose.position.y = h[0], h[1]
            out.pose.orientation.z, out.pose.orientation.w = math.sin(h[2] / 2), math.cos(h[2] / 2)
            self.pub.publish(out)

    rclpy.init()
    node = Detector()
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
    ap.add_argument("--selftest", action="store_true", help="ROS 없이 합성 스캔으로 확인")
    ap.add_argument("--ns", default="amr1", help="로봇 이름공간")
    a = ap.parse_args()
    sys.exit(selftest() if a.selftest else run_ros(a.ns))
