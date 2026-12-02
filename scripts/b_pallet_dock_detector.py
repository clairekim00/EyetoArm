"""라이다로 파레트 다리 2개를 찾아 도킹 목표 자세를 내는 노드 (B파트 담당자, 인식·주행).

B 상세설계 §4.1 2번(정렬 확인), D 지도·좌표 상세설계 §6.4 ①(도킹 마지막 정렬은 파레트 인식 기준 — B 동의 2026-12-02).
opennav_docking의 SimpleNonChargingDock이 `use_external_detection_pose: true`일 때 읽는 토픽으로 낸다.

입력   /amr1/scan                 sensor_msgs/LaserScan (앞쪽 −90°~+90°, lidar_link)
출력   /amr1/detected_dock_pose   geometry_msgs/PoseStamped (lidar_link 기준 파레트 가운데, 방향 = 로봇이 들어갈 방향)
       → 도킹 서버가 fixed_frame(odom)으로 바꿔 씀. 도킹 목표 = 파레트 가운데에 base_link(D §6.3)

찾는 법
  1. 스캔 점을 이웃 거리로 묶고 폭이 좁은 덩어리(다리 0.03 m)만 다리 후보로 둠
  2. 두 후보 사이가 다리 중심 간격 0.45 m(A 파레트: 다리 중심 ±0.225 m, BA-03)에 가까운 짝을 찾음
  3. 짝의 가운데에서 로봇 앞쪽 법선 방향으로 ±0.225 m → 앞 다리 짝이면 +, 뒤 다리 짝이면 − 가 파레트 가운데
     (로봇은 파레트에 앞으로만 들어감, D §6.1. 「로봇에서 먼 쪽」으로 정하면 뒤 다리가 라이다 바로 앞일 때 뒤집힘 — #275)
  4. 처음에는 법선이 로봇 앞 방향과 가장 가깝고 가까운 짝의 「앞 다리」 가설, 그 뒤로는 직전 추정에 위치·방향이 가까운 가설
     (들어가는 동안 앞 다리가 옆으로 빠져 안 보여도 뒤 다리 짝으로 이어짐)
  5. 직전 추정은 odom 기준으로 들고 있다가 오도메트리로 옮겨 비교함. 몇 스캔 놓쳐도 지우지 않음(#275):
     로봇이 파레트 밑(가운데에서 UNDER_PALLET_M 안)이면 계속 유지, 밖이면 TRACK_HOLD_S 동안 못 보면 지움.
     놓친 동안은 아무것도 내지 않음 → 도킹 서버가 external_detection_timeout(1.0 s) 뒤 멈춤(잘못된 값으로 들어가지 않음)
  6. 파레트를 들고 있으면(A lift/load_state `attached: true`) 아무것도 내지 않음(#277: 들고 있는 파레트를 계속 추적해
     「가운데 = 로봇 자신」을 내던 문제). 그동안 추정은 「파레트 가운데 = 로봇 가운데」(D §6.3)로 따라 옮겨 둠 → 내려놓고
     뗀 직후(로봇이 파레트 밑)에도 맞는 추정에서 이어짐(지워 두면 뗀 직후 0.46 m 착각 — Gazebo에서 확인). 새 도킹 요청이 오면 추정을 지움 — 단 로봇이 이미 파레트 밑이면
     지우지 않음(그 자리 재시도에서 처음 규칙을 쓰면 #275의 0.45 m 착각이 다시 생김)
입력 추가  /amr1/odom                        nav_msgs/Odometry (추정을 로봇 움직임만큼 옮김)
          /amr1/lift/load_state             std_msgs/String JSON {"attached", "pallet_id", "lifted"} (A, TRANSIENT_LOCAL)
          /amr1/dock_robot/_action/status   action_msgs/GoalStatusArray (새 도킹 요청 알기)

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
LIDAR_X_M = 0.19             # base_link → lidar_link (A amr_lowdeck, B 상세설계 §2.1)
TRACK_HOLD_S = 3.0           # 파레트 밖에서 이만큼 못 보면 추정을 지움(가안). 도킹 서버 시간 제한 1.0 s보다 길게 → 서버가 먼저 멈춤
UNDER_PALLET_M = 0.35        # base_link가 추정 가운데에서 이 안이면 「파레트 밑」(가안: 다리 줄 0.225 + 몸체 반 길이 0.20 − 여유)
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
            if n[0] < 0:
                n = -n                      # 로봇 앞쪽(라이다 +x) = 들어가는 방향(#275)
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


def _compose(a, b):
    """2D 자세 a∘b. 자세 = (x, y, yaw)."""
    c, s_ = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s_ * b[1], a[1] + s_ * b[0] + c * b[1], a[2] + b[2])


def _inverse(a):
    c, s_ = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s_ * a[1], s_ * a[0] - c * a[1], -a[2])


class Tracker:
    """파레트 추정을 odom 기준으로 들고 다니는 추적기. update()는 라이다 기준 가설 하나 또는 None."""

    def __init__(self):
        self.est = None      # odom 기준 파레트 가운데 (x, y, yaw)
        self.seen_t = None   # 마지막으로 본 시각 (s)

    def reset(self):
        self.est, self.seen_t = None, None

    def is_under(self, odom):
        """로봇(base_link)이 추정한 파레트 밑에 있는지."""
        if self.est is None:
            return False
        base = odom or (0.0, 0.0, 0.0)
        return math.hypot(self.est[0] - base[0], self.est[1] - base[1]) <= UNDER_PALLET_M

    def new_dock_request(self, odom):
        """새 도킹 요청: 파레트 밑이 아니면 옛 추정을 지움(#277). 밑이면 유지(#275 재시도)."""
        if not self.is_under(odom):
            self.reset()

    def update(self, pts, odom, t, carrying=False):
        """pts: 라이다 기준 점들, odom: base_link의 odom 자세(없으면 None → 움직임 없다고 봄), t: 시각(s),
        carrying: 파레트를 들고 있음(A attached) → 추정 = 로봇 가운데로 옮겨 두고 None(#277)."""
        base = odom or (0.0, 0.0, 0.0)
        if carrying:
            self.est, self.seen_t = base, t
            return None
        lidar = _compose(base, (LIDAR_X_M, 0.0, 0.0))
        last = None
        if self.est is not None:
            under = math.hypot(self.est[0] - base[0], self.est[1] - base[1]) <= UNDER_PALLET_M
            if not under and t - self.seen_t > TRACK_HOLD_S:
                self.reset()
            else:
                last = _compose(_inverse(lidar), self.est)
        h = choose(hypotheses(leg_candidates(pts)), last)
        if h is not None:
            self.est, self.seen_t = _compose(lidar, h[:3]), t
        return h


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


def _entry_run(drop=lambda s: False, dt=0.1):
    """준비 자세(파레트 가운데 0.65 m 앞, 옆 0.03 m·3° 틀어짐)에서 가운데까지 직진. drop(s)가 참인 스캔은 비움.
    (본 횟수, 스캔 수, 최악 가운데 오차 m, 최악 방향 오차 rad)"""
    pallet = (1.0, 0.0, 0.0)
    tr, worst, worst_yaw, n_ok, n = Tracker(), 0.0, 0.0, 0, 0
    for k, s in enumerate(np.linspace(0.0, 0.65, 27)):
        robot = (1.0 - 0.65 + s, 0.03, math.radians(3))
        ranges, amin, ainc, lx, ly = synth_scan(*robot, *pallet)
        pts = scan_points(ranges, amin, ainc, 0.05, 8.0)
        if drop(s):
            pts = pts[:0]
        h = tr.update(pts, robot, k * dt)
        n += 1
        if h is None:
            continue
        w = _compose(_compose(robot, (LIDAR_X_M, 0.0, 0.0)), h[:3])
        worst = max(worst, math.hypot(w[0] - pallet[0], w[1] - pallet[1]))
        worst_yaw = max(worst_yaw, _dyaw(w[2], pallet[2]))
        n_ok += 1
    return n_ok, n, worst, worst_yaw


def selftest():
    ok = True
    cases = [
        ("straight", {}, True),
        # #275: 앞 다리가 빠진 뒤(가운데 0.33~0.42 m 앞) 스캔 몇 장을 놓쳐도 같은 파레트로 이어야 함
        ("#275 drop scans late", {"drop": lambda s: 0.33 <= s <= 0.42}, False),
        # #275: 파레트 밑에서 오래(수 초) 놓쳐도 추정을 지우지 않아야 함
        ("#275 long drop under pallet", {"drop": lambda s: 0.45 <= s <= 0.60, "dt": 1.0}, False),
    ]
    for name, kw, need_all in cases:
        n_ok, n, worst, wyaw = _entry_run(**kw)
        good = worst < 0.01 and wyaw < math.radians(2) and (n_ok >= n - 2 if need_all else n_ok > 0)
        ok &= good
        print(f"[{name}] detected {n_ok}/{n}, worst {worst * 1000:.1f} mm, {math.degrees(wyaw):.2f} deg",
              "OK" if good else "FAIL")
    ok &= _selftest_277()
    print("selftest", "OK" if ok else "FAIL")
    return 0 if ok else 1


def _selftest_277():
    """#277: 운반 중에는 내지 않고, 내려놓고 뗀 직후에는 맞는 가운데에서 이어지며,
    새 도킹 요청 때 파레트 밖이면 지우고 밑이면 유지."""
    ok = True
    pick = (1.0, 0.0, 0.0)
    drop = (2.0, 0.5, 0.3)                                    # 들고 옮겨 내려놓은 자리
    tr = Tracker()
    tr.est, tr.seen_t = pick, 0.0                             # 들기 직전 추정
    ranges, amin, ainc, _, _ = synth_scan(*pick, *pick)
    pts = scan_points(ranges, amin, ainc, 0.05, 8.0)
    tr2 = Tracker()
    tr2.est, tr2.seen_t = pick, 0.0
    h_old = tr2.update(pts, pick, 0.1)                        # 예전 동작(들기 모름): 자기 가운데를 냄
    outs = []
    for k, f in enumerate(np.linspace(0.0, 1.0, 11)):         # 들고 pick → drop 으로 이동
        robot = tuple(a + f * (b - a) for a, b in zip(pick, drop))
        r, amin, ainc, _, _ = synth_scan(*robot, *robot)
        outs.append(tr.update(scan_points(r, amin, ainc, 0.05, 8.0), robot, 1.0 + k * 0.1, carrying=True))
    silent = all(o is None for o in outs)
    r, amin, ainc, lx, ly = synth_scan(*drop, *drop)          # 뗀 직후, 로봇은 파레트 밑
    h = tr.update(scan_points(r, amin, ainc, 0.05, 8.0), drop, 3.0)
    err = None
    if h is not None:
        w = _compose(_compose(drop, (LIDAR_X_M, 0.0, 0.0)), h[:3])
        err = math.hypot(w[0] - drop[0], w[1] - drop[1])
    good = h_old is not None and silent and err is not None and err < 0.01
    ok &= good
    print(f"[#277 carrying] without load_state -> {tuple(round(v, 3) for v in h_old[:2])} (robot itself);"
          f" while attached silent={silent}; right after detach err="
          f"{'none' if err is None else f'{err * 1000:.1f} mm'}", "OK" if good else "FAIL")
    # 새 도킹 요청: 파레트 밖(0.65 m 앞)이면 지움, 밑(0.05 m 앞)이면 유지
    tr = Tracker()
    tr.est, tr.seen_t = pick, 0.0
    tr.new_dock_request((0.35, 0.0, 0.0))
    cleared_outside = tr.est is None
    tr.est, tr.seen_t = pick, 0.0
    tr.new_dock_request((0.95, 0.0, 0.0))
    kept_under = tr.est is not None
    good = cleared_outside and kept_under
    ok &= good
    print(f"[#277 new dock request] outside -> cleared {cleared_outside}, under -> kept {kept_under}",
          "OK" if good else "FAIL")
    return ok


def run_ros(ns):
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.node import Node
    import json

    from action_msgs.msg import GoalStatus, GoalStatusArray
    from nav_msgs.msg import Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String

    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    class Detector(Node):
        def __init__(self):
            super().__init__("b_pallet_dock_detector", namespace=ns)
            self.tracker = Tracker()
            self.odom = None
            self.carrying = False
            self.dock_goals = set()
            self.pub = self.create_publisher(PoseStamped, "detected_dock_pose", 10)
            self.create_subscription(Odometry, "odom", self.on_odom, 10)
            self.create_subscription(String, "lift/load_state", self.on_load_state, latched)
            # 액션 상태 토픽(액션 서버가 보관 QoS로 냄)으로 새 도킹 요청을 앎
            self.create_subscription(GoalStatusArray, "dock_robot/_action/status", self.on_dock_status, latched)
            self.create_subscription(LaserScan, "scan", self.on_scan, 10)

        def on_odom(self, msg):
            q = msg.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

        def on_load_state(self, msg):
            try:
                attached = json.loads(msg.data).get("attached")
            except (ValueError, AttributeError):
                attached = None
            if not isinstance(attached, bool):
                self.get_logger().warn(f"load_state attached를 읽지 못함, 그대로 둠: {msg.data!r}")
                return
            if attached != self.carrying:
                self.get_logger().info("파레트 붙음 → 추적 멈춤" if attached else "파레트 뗌 → 추적 다시")
            self.carrying = attached

        def on_dock_status(self, msg):
            active = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)
            for st in msg.status_list:
                gid = bytes(st.goal_info.goal_id.uuid)
                if st.status in active and gid not in self.dock_goals:
                    self.dock_goals.add(gid)
                    under = self.tracker.is_under(self.odom)
                    self.tracker.new_dock_request(self.odom)
                    self.get_logger().info("새 도킹 요청 → " + ("파레트 밑이라 추정 유지" if under else "옛 추정 지움"))

        def on_scan(self, msg):
            pts = scan_points(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max)
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            h = self.tracker.update(pts, self.odom, t, carrying=self.carrying)
            if h is None:
                return                    # 놓쳤거나 들고 있는 중: 내지 않음(#275·#277)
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
