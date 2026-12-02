"""AMCL 위치 오차 기록 — /amr1/amcl_pose를 Gazebo 정답 자세와 주기적으로 비교한다 (B파트 담당자, 인식·주행).

B 상세설계 §7 검증 2단계, §9 열린 질문 6(뒤를 못 보는 라이다로 AMCL이 충분한지, 12/7 D와 측정).
로봇을 움직이지 않는다: 다른 창에서 Nav2 목표·키보드로 몰고 다니는 동안 켜 둔다.

  - PERIOD마다 정답(`gz model -p`)과 마지막 amcl_pose를 비교 (오차 = AMCL − 정답, 정답 방향 기준 앞뒤·옆·각도)
  - amcl_pose는 로봇이 움직일 때만 갱신되어(update_min_d 0.25 m·update_min_a 0.2 rad) 늦거나 옛 값일 수 있음
    → TF map→base_link(Nav2가 실제로 쓰는 위치)의 오차를 함께 적고, 요약은 TF 오차 기준
    → /amr1/odom 속도가 STILL_V·STILL_W 아래인 「멈춤」 표본을 따로 모아 요약
  - 지도 숫자 = world 숫자(D §5.1)일 때만 뜻이 있음. 아니면 일정한 치우침으로 보임

    source /opt/ros/jazzy/setup.bash
    python3 scripts/b_amcl_accuracy.py --duration 300 --csv amcl.csv
"""
import argparse
import csv
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from b_gz_truth import gz_pose, pose_errors, stats, tf_lookup, yaw_of  # noqa: E402

STILL_V = 0.01     # m/s
STILL_W = 0.02     # rad/s
KEYS = ["t_s", "still", "truth_x", "truth_y", "truth_yaw", "tf_long_mm", "tf_lat_mm", "tf_dist_mm", "tf_yaw_deg",
        "amcl_long_mm", "amcl_lat_mm", "amcl_dist_mm", "amcl_yaw_deg", "amcl_age_s", "cov_xx", "cov_yy", "cov_yawyaw"]


def _err(prefix, est, truth):
    if est is None:
        return {f"{prefix}_{k}": None for k in ("long_mm", "lat_mm", "dist_mm", "yaw_deg")}
    lo, la, yw = pose_errors(est, truth)
    return {f"{prefix}_long_mm": round(lo * 1000, 1), f"{prefix}_lat_mm": round(la * 1000, 1),
            f"{prefix}_dist_mm": round(math.hypot(lo, la) * 1000, 1), f"{prefix}_yaw_deg": round(yw, 2)}


def sample_row(truth, amcl, still, tf=None):
    """정답·AMCL·TF (x, y, yaw) → 기록 칸. tf는 None일 수 있음."""
    return ({"still": still, "truth_x": round(truth[0], 4), "truth_y": round(truth[1], 4),
             "truth_yaw": round(truth[2], 4)} | _err("tf", tf, truth) | _err("amcl", amcl, truth))


def summarize(rows):
    lines = []
    for name, sel in (("멈춤", [r for r in rows if r["still"]]), ("전체", rows)):
        lines.append(f"{name} 표본 {len(sel)}")
        for key, unit in (("tf_dist_mm", "mm"), ("tf_long_mm", "mm"), ("tf_lat_mm", "mm"), ("tf_yaw_deg", "°"),
                          ("amcl_dist_mm", "mm"), ("amcl_yaw_deg", "°")):
            s = stats([r[key] for r in sel])
            if s:
                lines.append(f"  {key}: {s[0]:+.1f} ~ {s[1]:+.1f} {unit}, 평균 {s[2]:+.1f}, |최대| {s[3]:.1f}")
    return "\n".join(lines)


def run_ros(a):
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    rclpy.init()
    node = rclpy.create_node("b_amcl_accuracy", namespace=a.ns)
    last = {}

    def on_amcl(m):
        p = m.pose.pose
        c = m.pose.covariance
        last["amcl"] = (p.position.x, p.position.y, yaw_of(p.orientation))
        last["cov"] = (c[0], c[7], c[35])
        last["t"] = time.monotonic()

    def on_odom(m):
        last["v"] = (abs(m.twist.twist.linear.x), abs(m.twist.twist.angular.z))

    node.create_subscription(PoseWithCovarianceStamped, "amcl_pose", on_amcl,
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                        durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(Odometry, "odom", on_odom, 10)
    loc = tf_lookup(node)
    rows = []
    t0 = time.monotonic()
    try:
        while time.monotonic() - t0 < a.duration:
            end = time.monotonic() + a.period
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
            truth = gz_pose(a.robot_model)
            if truth is None or "amcl" not in last:
                print("정답 자세 또는 amcl_pose 없음 — 기다림", flush=True)
                continue
            v, w = last.get("v", (math.inf, math.inf))
            row = {"t_s": round(time.monotonic() - t0, 1)} | sample_row(truth, last["amcl"], v < STILL_V and w < STILL_W, loc())
            row |= {"amcl_age_s": round(time.monotonic() - last["t"], 1),
                    "cov_xx": round(last["cov"][0], 5), "cov_yy": round(last["cov"][1], 5),
                    "cov_yawyaw": round(last["cov"][2], 5)}
            print(" ".join(f"{k}={row[k]}" for k in KEYS), flush=True)
            rows.append(row)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    print(summarize(rows))
    if a.csv:
        with open(a.csv, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=KEYS)
            w.writeheader()
            w.writerows(rows)
        print(f"CSV → {a.csv}")
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--duration", type=float, default=120.0, help="기록 시간(s, 벽시계)")
    ap.add_argument("--period", type=float, default=1.0, help="표본 간격(s)")
    ap.add_argument("--robot-model", default="amr1", help="Gazebo 로봇 모델 이름")
    ap.add_argument("--ns", default="amr1", help="로봇 이름공간")
    ap.add_argument("--csv", help="결과 CSV 경로")
    return run_ros(ap.parse_args(argv))


if __name__ == "__main__":
    sys.exit(main())
