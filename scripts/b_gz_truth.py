"""B 시험 스크립트 공용 — Gazebo 정답 자세 읽기와 오차 계산 (B파트 담당자, 인식·주행).

b_dock_trials.py·b_nav_trials.py·b_amcl_accuracy.py가 같이 쓴다. ROS 없이 불러올 수 있다.
로봇 모델 원점 = base_link(simulation/models/amr_lowdeck/model.sdf 7행), world 숫자 = map 숫자(D §5.1).
"""
import math
import re
import subprocess


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def parse_gz_pose(text):
    """`gz model -m NAME -p` 출력 → (x, y, yaw). 마지막 숫자 6개가 x y z roll pitch yaw. 못 읽으면 None."""
    nums = re.findall(r"[-+]?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?", text)
    if len(nums) < 6:
        return None
    x, y, _z, _r, _p, yaw = map(float, nums[-6:])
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


def tf_lookup(node, target="map", source="base_link"):
    """node 이름공간의 tf·tf_static(/amr1/tf)을 듣고, 부르면 최신 target→source 자세 (x, y, yaw)를 돌려주는 함수.

    amcl_pose는 로봇이 update_min_d·update_min_a만큼 움직여야 새로 나와 멈춘 뒤에는 옛 값일 수 있음.
    Nav2가 실제로 쓰는 위치는 TF map→base_link(= AMCL map→odom + odom)라 이것도 같이 잰다. 못 구하면 None.
    """
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rclpy.time import Time
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer

    buf = Buffer()
    # tf2_ros.TransformListener는 /tf·/tf_static(절대 이름)을 들으므로, 이름공간 토픽(tf → /amr1/tf)을 직접 구독해 넣음
    node.create_subscription(TFMessage, "tf", lambda m: [buf.set_transform(t, "b") for t in m.transforms], 100)
    node.create_subscription(TFMessage, "tf_static", lambda m: [buf.set_transform_static(t, "b") for t in m.transforms],
                             QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def lookup():
        try:
            t = buf.lookup_transform(target, source, Time())
        except Exception:   # tf2 예외 여러 종류: 아직 없음·끊김 → None
            return None
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)
    return lookup
