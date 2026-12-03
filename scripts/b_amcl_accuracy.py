"""AMCL 위치 오차 기록 — /amr1/amcl_pose를 Gazebo 정답 자세와 주기적으로 비교한다 (B파트 담당자, 인식·주행).

B 상세설계 §7 검증 2단계, §9 열린 질문 6(뒤를 못 보는 라이다로 AMCL이 충분한지, 12/7 D와 측정).
로봇을 움직이지 않는다: 다른 창에서 Nav2 목표·키보드로 몰고 다니는 동안 켜 둔다.

  - PERIOD마다 정답(`gz model -p`)과 마지막 amcl_pose를 비교 (오차 = AMCL − 정답, 정답 방향 기준 앞뒤·옆·각도)
  - amcl_pose는 로봇이 움직일 때만 갱신되어(update_min_d 0.25 m·update_min_a 0.2 rad) 늦거나 옛 값일 수 있음
    → TF map→base_link(Nav2가 실제로 쓰는 위치)의 오차를 함께 적고, 요약은 TF 오차 기준
    → /amr1/odom 속도가 STILL_V·STILL_W 아래인 「멈춤」 표본을 따로 모아 요약
  - 지도 숫자 = world 숫자(D §5.1)일 때만 뜻이 있음. 아니면 일정한 치우침으로 보임
  - 시각 맞춤(#306-1): 정답은 gz 프로세스로 읽어(gz_s 걸림) TF와 같은 시각이 아님. 그래서 정답 바로 앞·뒤로
    TF를 읽어 그 사이 로봇이 움직인 양(win_mm·win_deg)을 적고, 오차는 정답 바로 뒤 TF로 계산.
    앞뒤 속도와 그 움직임이 모두 작은 표본만 「멈춤」 — 요약 기준은 멈춤 표본(전체는 시각 차이가 섞여 참고만)
  - node는 sim 시간(/clock)을 써 TF·amcl_pose 나이(tf_age_s·amcl_age_s)를 같은 시계로 잼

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
from b_gz_truth import gz_pose, pose_errors, stamp_age_s, stats, tf_lookup, wrap, yaw_of  # noqa: E402

STILL_V = 0.01       # m/s
STILL_W = 0.02       # rad/s
STILL_WIN_MM = 2.0   # 정답 읽는 동안(앞·뒤 TF 사이) 움직임 상한 — 이보다 크면 시각 차이가 오차에 섞임
STILL_WIN_DEG = 0.2
KEYS = ["t_s", "still", "truth_x", "truth_y", "truth_yaw", "tf_long_mm", "tf_lat_mm", "tf_dist_mm", "tf_yaw_deg",
        "amcl_long_mm", "amcl_lat_mm", "amcl_dist_mm", "amcl_yaw_deg", "gz_s", "win_mm", "win_deg", "tf_age_s",
        "amcl_age_s", "cov_xx", "cov_yy", "cov_yawyaw"]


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


def window_motion(pre, post):
    """정답 읽기 앞·뒤 TF (x, y, yaw) → (움직인 거리 mm, 돈 각 °). 하나라도 없으면 None."""
    if pre is None or post is None:
        return None
    return math.hypot(post[0] - pre[0], post[1] - pre[1]) * 1000, abs(math.degrees(wrap(post[2] - pre[2])))


def is_still(v_pre, v_post, motion):
    """앞·뒤 odom 속도 (|v|, |w|)가 모두 작고, 앞·뒤 TF 사이 움직임도 작으면 True. TF가 없으면 속도만 봄."""
    for v in (v_pre, v_post):
        if v is None or v[0] >= STILL_V or v[1] >= STILL_W:
            return False
    return motion is None or (motion[0] <= STILL_WIN_MM and motion[1] <= STILL_WIN_DEG)


def summarize(rows):
    lines = []
    for name, sel, note in (("멈춤", [r for r in rows if r["still"]], " (요약 기준)"),
                            ("전체", rows, " (움직인 표본은 정답·TF 시각 차이 포함 — 참고만)")):
        lines.append(f"{name} 표본 {len(sel)}{note}")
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

    from rclpy.parameter import Parameter

    rclpy.init()
    # sim 시간: TF·amcl_pose 시각과 같은 시계로 나이를 잼
    node = rclpy.create_node("b_amcl_accuracy", namespace=a.ns,
                             parameter_overrides=[Parameter("use_sim_time", value=True)])
    last = {}

    def on_amcl(m):
        p = m.pose.pose
        c = m.pose.covariance
        last["amcl"] = (p.position.x, p.position.y, yaw_of(p.orientation))
        last["cov"] = (c[0], c[7], c[35])
        last["stamp_ns"] = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec

    def on_odom(m):
        last["v"] = (abs(m.twist.twist.linear.x), abs(m.twist.twist.angular.z))

    node.create_subscription(PoseWithCovarianceStamped, "amcl_pose", on_amcl,
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                        durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(Odometry, "odom", on_odom, 10)
    loc = tf_lookup(node)

    def drain():
        """쌓인 콜백(TF·odom·amcl)을 기다리지 않고 처리 — 정답 읽는 동안 온 TF를 버퍼에 넣음.
        spin_once는 처리 여부를 알려 주지 않아 횟수로 자름(콜백 하나씩, 비어 있으면 바로 돌아옴)."""
        for _ in range(200):
            rclpy.spin_once(node, timeout_sec=0.0)

    def tf_now():
        drain()
        r = loc.stamped()
        return (r[0], r[2]) if r else (None, None)

    rows = []
    t0 = time.monotonic()
    try:
        while time.monotonic() - t0 < a.duration:
            end = time.monotonic() + a.period
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
            tf_pre, _ = tf_now()
            v_pre = last.get("v")
            tg = time.monotonic()
            truth = gz_pose(a.robot_model)
            gz_s = time.monotonic() - tg
            tf_post, tf_age = tf_now()                       # 정답 바로 뒤 TF(오차 계산에 씀)
            v_post = last.get("v")
            if truth is None or "amcl" not in last:
                print("정답 자세 또는 amcl_pose 없음 — 기다림", flush=True)
                continue
            motion = window_motion(tf_pre, tf_post)
            row = {"t_s": round(time.monotonic() - t0, 1)} | sample_row(
                truth, last["amcl"], is_still(v_pre, v_post, motion), tf_post)
            amcl_age = stamp_age_s(node.get_clock().now().nanoseconds, last["stamp_ns"])
            row |= {"gz_s": round(gz_s, 2),
                    "win_mm": None if motion is None else round(motion[0], 1),
                    "win_deg": None if motion is None else round(motion[1], 2),
                    "tf_age_s": None if tf_age is None else round(tf_age, 2),
                    "amcl_age_s": None if amcl_age is None else round(amcl_age, 1),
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
