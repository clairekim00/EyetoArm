"""이동 로봇(amr_lowdeck) SDF에 이름공간을 붙인 사본과 ros_gz_bridge 설정을 만든다(4~5주차 C 기능).

amr_ws_ref `amr_bringup/launch/robot_sdf.py`와 같은 방식이다(읽고 다시 씀, 파일 복사 아님).
- Gazebo 쪽 토픽 앞에 `<namespace>/`를 붙인다(예: amr1/cmd_vel, amr1/scan, amr1/lift/cmd_pos).
- TF는 토픽만 `/<namespace>/tf`로 나누고 프레임 이름(odom, base_link, lidar_link, imu_link)은 그대로 둔다.
  여러 대일 때 Nav2를 로봇마다 이름공간 안에서 띄우고 /tf를 그 이름공간의 tf로 바꿔 쓰는 방식을 전제로 한다.
- ROS 쪽 브리지 토픽은 상대 이름이라 브리지 노드를 `<namespace>` 안에서 띄우면 /amr1/cmd_vel처럼 된다.
"""
import os
import tempfile
from pathlib import Path

MODEL = Path(__file__).resolve().parent.parent / "simulation" / "models" / "amr_lowdeck" / "model.sdf"
TOPICS = ("cmd_vel", "odom", "tf", "scan", "imu", "joint_states", "lift/cmd_pos")
# 몸체 링크에 붙은 센서 프레임: (이름, x, y, z) — model.sdf 센서 pose와 같아야 한다(시험이 대조함)
SENSOR_FRAMES = (("lidar_link", 0.19, 0.0, 0.08), ("imu_link", 0.0, 0.0, 0.05))


def namespaced_sdf_text(namespace: str, base_sdf: Path = MODEL) -> str:
    """모델 SDF 글을 읽어 Gazebo 토픽에 이름공간 접두어를 붙인 글을 돌려준다. 빈 이름공간이면 그대로."""
    text = base_sdf.read_text(encoding="utf-8")
    if not namespace:
        return text
    p = namespace.strip("/") + "/"
    for tag in ("topic", "odom_topic", "tf_topic"):
        for name in TOPICS:
            text = text.replace(f"<{tag}>{name}</{tag}>", f"<{tag}>{p}{name}</{tag}>")
    return text


def make_robot_sdf(namespace: str, base_sdf: Path = MODEL) -> str:
    """이름공간을 붙인 SDF를 임시 파일로 쓰고 그 경로를 돌려준다(ros_gz_sim create -file 용)."""
    fd, path = tempfile.mkstemp(prefix=f"amr_{namespace.strip('/') or 'robot'}_", suffix=".sdf")
    with os.fdopen(fd, "w", encoding="utf-8") as f:
        f.write(namespaced_sdf_text(namespace, base_sdf))
    return path


def bridge_entries(namespace: str) -> list[dict]:
    """parameter_bridge 설정 목록. ROS 쪽은 상대 이름(노드 이름공간 아래), Gazebo 쪽은 접두어를 붙인 이름."""
    p = namespace.strip("/") + "/" if namespace else ""

    def e(ros, gz, rtype, gtype, direction="GZ_TO_ROS"):
        return {"ros_topic_name": ros, "gz_topic_name": p + gz, "ros_type_name": rtype,
                "gz_type_name": gtype, "direction": direction}

    return [
        e("cmd_vel", "cmd_vel", "geometry_msgs/msg/TwistStamped", "gz.msgs.Twist", "ROS_TO_GZ"),
        e("odom", "odom", "nav_msgs/msg/Odometry", "gz.msgs.Odometry"),
        e("tf", "tf", "tf2_msgs/msg/TFMessage", "gz.msgs.Pose_V"),
        e("scan", "scan", "sensor_msgs/msg/LaserScan", "gz.msgs.LaserScan"),
        e("imu", "imu", "sensor_msgs/msg/Imu", "gz.msgs.IMU"),
        e("joint_states", "joint_states", "sensor_msgs/msg/JointState", "gz.msgs.Model"),
        e("lift/cmd_pos", "lift/cmd_pos", "std_msgs/msg/Float64", "gz.msgs.Double", "ROS_TO_GZ"),
    ]


def bridge_yaml(namespace: str) -> str:
    """bridge_entries를 parameter_bridge config_file 형식(YAML 목록) 글로 만든다(외부 라이브러리 없이)."""
    lines = []
    for ent in bridge_entries(namespace):
        lines.append(f"- ros_topic_name: \"{ent['ros_topic_name']}\"")
        for key in ("gz_topic_name", "ros_type_name", "gz_type_name", "direction"):
            lines.append(f"  {key}: \"{ent[key]}\"")
    return "\n".join(lines) + "\n"


def write_bridge_yaml(namespace: str) -> str:
    """브리지 설정을 임시 YAML 파일로 쓰고 경로를 돌려준다."""
    fd, path = tempfile.mkstemp(prefix=f"amr_{namespace.strip('/') or 'robot'}_bridge_", suffix=".yaml")
    with os.fdopen(fd, "w", encoding="utf-8") as f:
        f.write(bridge_yaml(namespace))
    return path
