"""B 시험 스크립트 공용 — Gazebo 정답 자세 읽기와 오차 계산 (B파트 담당자, 인식·주행).

b_dock_trials.py·b_nav_trials.py·b_amcl_accuracy.py가 같이 쓴다. ROS 없이 불러올 수 있다.
로봇 모델 원점 = base_link(simulation/models/amr_lowdeck/model.sdf 7행), world 숫자 = map 숫자(D §5.1).
"""
import math
import re
import subprocess


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


_NUM = r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?"
_TRIPLE = rf"\[\s*({_NUM})\s+({_NUM})\s+({_NUM})\s*\]"
# 「- Pose [ XYZ (m) ] [ RPY (rad) ]:」 줄 뒤의 대괄호 두 묶음(x y z, roll pitch yaw)만 읽음 — 앞뒤 경고 줄 숫자는 무시(#308-6)
_POSE_RE = re.compile(rf"Pose\b[^\n]*\n\s*{_TRIPLE}\s*{_TRIPLE}")


def parse_gz_pose(text):
    """`gz model -m NAME -p` 출력 → (x, y, yaw). 「Pose」 줄 바로 뒤 [x y z] [roll pitch yaw]. 못 읽으면 None."""
    m = _POSE_RE.search(text)
    if m is None:
        return None
    x, y, _z, _r, _p, yaw = map(float, m.groups())
    return x, y, yaw


def gz_pose(model):
    """Gazebo 모델 자세 (x, y, yaw) world. gz가 없거나 모델이 없으면 None."""
    try:
        out = subprocess.run(["gz", "model", "-m", model, "-p"], capture_output=True, text=True, timeout=10).stdout
    except (OSError, subprocess.TimeoutExpired):
        return None
    if f"Name: {model}" not in out:
        return None
    return parse_gz_pose(out)


def pose_errors(pose, ref):
    """pose·ref = (x, y, yaw). → (앞뒤 m, 옆 m, 각도 °), ref 방향 기준(앞 +, 왼쪽 +)."""
    dx, dy = pose[0] - ref[0], pose[1] - ref[1]
    c, s = math.cos(ref[2]), math.sin(ref[2])
    return c * dx + s * dy, -s * dx + c * dy, math.degrees(wrap(pose[2] - ref[2]))


def yaw_of(q):
    """geometry_msgs Quaternion(또는 x·y·z·w 속성이 있는 것) → yaw."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def parse_xyyaw(s):
    v = [float(t) for t in s.split(",")]
    if len(v) != 3:
        raise ValueError("x,y,yaw 세 값")
    return tuple(v)


def stats(values):
    """(최소, 최대, 평균, 절댓값 최대). 빈 목록이면 None."""
    v = [x for x in values if x is not None]
    if not v:
        return None
    return min(v), max(v), sum(v) / len(v), max(abs(x) for x in v)


def stamp_age_s(now_ns, stamp_ns):
    """node 시계 지금 − 메시지 시각(s). 시계가 아직 0(sim 시계 못 받음)이거나 시각이 0이면 None."""
    if not now_ns or not stamp_ns:
        return None
    return (now_ns - stamp_ns) * 1e-9


def tf_lookup(node, target="map", source="base_link", max_age_s=None):
    """node 이름공간의 tf·tf_static(/amr1/tf)을 듣고, 부르면 최신 target→source 자세 (x, y, yaw)를 돌려주는 함수.

    amcl_pose는 로봇이 update_min_d·update_min_a만큼 움직여야 새로 나와 멈춘 뒤에는 옛 값일 수 있음.
    Nav2가 실제로 쓰는 위치는 TF map→base_link(= AMCL map→odom + odom)라 이것도 같이 잰다. 못 구하면 None.
    max_age_s를 주면 node 시계 기준 그보다 오래된 TF는 None(node가 sim 시간을 써야 뜻이 있음, #308-5).
    돌려주는 함수의 `.stamped()`는 ((x, y, yaw), TF 시각 ns, 나이 s 또는 None) 또는 None.
    """
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rclpy.time import Time
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer, TransformException

    buf = Buffer()
    # tf2_ros.TransformListener는 /tf·/tf_static(절대 이름)을 들으므로, 이름공간 토픽(tf → /amr1/tf)을 직접 구독해 넣음
    node.create_subscription(TFMessage, "tf", lambda m: [buf.set_transform(t, "b") for t in m.transforms], 100)
    node.create_subscription(TFMessage, "tf_static", lambda m: [buf.set_transform_static(t, "b") for t in m.transforms],
                             QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def stamped():
        try:
            t = buf.lookup_transform(target, source, Time())
        except TransformException:   # 아직 없음·끊김·외삽 → None. 그 밖의 예외(프로그램 오류)는 그대로 올림
            return None
        st = t.header.stamp
        stamp_ns = st.sec * 1_000_000_000 + st.nanosec
        age = stamp_age_s(node.get_clock().now().nanoseconds, stamp_ns)
        if max_age_s is not None and age is not None and age > max_age_s:
            return None
        return (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)), stamp_ns, age

    def lookup():
        r = stamped()
        return r[0] if r else None
    lookup.stamped = stamped
    return lookup
