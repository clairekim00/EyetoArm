"""주행 왕복 시험 — 목표 여러 곳을 navigate_to_pose로 돌고, 도착 오차와 AMCL 위치 오차를 잰다 (B파트 담당자, 인식·주행).

B 상세설계 §7 검증 1단계(목표 왕복: 도착·충돌 없음)와 2단계(AMCL 위치 오차)의 도착 시점 값.
Nav2(`scripts/amr_nav2.launch.py`)와 Gazebo가 떠 있어야 한다. 로봇은 움직이지만 다른 노드·파일은 바꾸지 않는다.

한 목표마다
  1. navigate_to_pose → 결과 상태·오류 코드·걸린 시간
  2. SETTLE_S 기다린 뒤 Gazebo 정답 자세(`gz model -p`), 마지막 /amr1/amcl_pose, TF map→base_link를 읽음
  3. 도착 오차 = 정답 − 목표(목표 방향 기준 앞뒤·옆·각도). Nav2 허용은 xy 0.25 m·yaw 0.25 rad(amr_nav2_params.yaml 97~98행)
     AMCL 오차 = AMCL − 정답(정답 방향 기준). 지도 숫자 = world 숫자(D §5.1)일 때만 뜻이 있음
     amcl_pose는 움직여야(0.25 m·0.2 rad) 새로 나와 도착 뒤 제자리 회전 후엔 옛 값 → amcl_age_s로 나이를 같이 적음.
     TF 오차 = TF map→base_link − 정답. Nav2가 실제로 쓰는 위치라 이 값을 주로 봄
  4. 충돌: Gazebo 접촉 센서가 없어 직접 재지 않음. 실패·멈춤은 결과 상태로 보고, 화면으로 확인

    source /opt/ros/jazzy/setup.bash
    python3 scripts/b_nav_trials.py --goal 1.6,0.6,0 --goal 0.5,0,3.1416 --laps 3 --csv nav.csv
    # 둘째 목표(도킹 준비 자세)만 정밀 BT로(B-16)
    python3 scripts/b_nav_trials.py --goal -0.5,-1.5,0 --goal 0.35,0,0 --bt config/nav2/bt/b_nav_to_pose_precise.xml --bt-goal 1 --laps 5
"""
import argparse
import csv
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from b_gz_truth import gz_pose, parse_xyyaw, pose_errors, stats, tf_lookup, yaw_of  # noqa: E402

SETTLE_S = 1.0
NAV2_XY_TOL_M = 0.25     # amr_nav2_params.yaml general_goal_checker xy_goal_tolerance
NAV2_YAW_TOL_DEG = math.degrees(0.25)
KEYS = ["lap", "goal", "status", "error_code", "nav_s", "goal_long_mm", "goal_lat_mm", "goal_yaw_deg",
        "goal_within", "tf_long_mm", "tf_lat_mm", "tf_yaw_deg", "amcl_long_mm", "amcl_lat_mm", "amcl_yaw_deg",
        "amcl_age_s"]


def goal_row(truth, goal, amcl, tf=None):
    """정답·목표·AMCL·TF (x, y, yaw) → 기록 칸. truth·amcl·tf는 None일 수 있음."""
    row = {}
    if truth is not None:
        lo, la, yw = pose_errors(truth, goal)
        row |= {"goal_long_mm": round(lo * 1000, 1), "goal_lat_mm": round(la * 1000, 1), "goal_yaw_deg": round(yw, 2),
                "goal_within": math.hypot(lo, la) <= NAV2_XY_TOL_M and abs(yw) <= NAV2_YAW_TOL_DEG}
    if truth is not None and amcl is not None:
        lo, la, yw = pose_errors(amcl, truth)
        row |= {"amcl_long_mm": round(lo * 1000, 1), "amcl_lat_mm": round(la * 1000, 1), "amcl_yaw_deg": round(yw, 2)}
    if truth is not None and tf is not None:
        lo, la, yw = pose_errors(tf, truth)
        row |= {"tf_long_mm": round(lo * 1000, 1), "tf_lat_mm": round(la * 1000, 1), "tf_yaw_deg": round(yw, 2)}
    return row


def summarize(rows):
    ok = [r for r in rows if r.get("status") == "SUCCEEDED"]
    lines = [f"도착 {len(ok)}/{len(rows)}"]
    for key, unit in (("goal_long_mm", "mm"), ("goal_lat_mm", "mm"), ("goal_yaw_deg", "°"),
                      ("tf_long_mm", "mm"), ("tf_lat_mm", "mm"), ("tf_yaw_deg", "°"),
                      ("amcl_long_mm", "mm"), ("amcl_lat_mm", "mm"), ("amcl_yaw_deg", "°")):
        s = stats([r.get(key) for r in ok])
        if s:
            lines.append(f"  {key}: {s[0]:+.1f} ~ {s[1]:+.1f} {unit}, 평균 {s[2]:+.1f}, |최대| {s[3]:.1f}")
    return "\n".join(lines)


def run_ros(a):
    import rclpy
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    names = {GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED", GoalStatus.STATUS_ABORTED: "ABORTED",
             GoalStatus.STATUS_CANCELED: "CANCELED"}
    rclpy.init()
    node = rclpy.create_node("b_nav_trials", namespace=a.ns)
    last = {}

    def on_amcl(m):
        p = m.pose.pose
        last["amcl"] = (p.position.x, p.position.y, yaw_of(p.orientation))
        last["t"] = time.monotonic()

    node.create_subscription(PoseWithCovarianceStamped, "amcl_pose", on_amcl,
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                        durability=DurabilityPolicy.TRANSIENT_LOCAL))
    loc = tf_lookup(node)
    nav = ActionClient(node, NavigateToPose, "navigate_to_pose")
    if not nav.wait_for_server(timeout_sec=10.0):
        print("navigate_to_pose 서버 없음", file=sys.stderr)
        return 2
    rows = []
    try:
        for lap in range(1, a.laps + 1):
            for gi, goal in enumerate(a.goal):
                g = NavigateToPose.Goal()
                g.pose = PoseStamped()
                g.pose.header.frame_id = "map"
                g.pose.pose.position.x, g.pose.pose.position.y = goal[0], goal[1]
                g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(goal[2] / 2), math.cos(goal[2] / 2)
                if a.bt and (not a.bt_goal or gi in a.bt_goal):
                    g.behavior_tree = str(Path(a.bt).resolve())
                row = {"lap": lap, "goal": f"{goal[0]:.2f},{goal[1]:.2f},{goal[2]:.2f}"}
                t0 = time.monotonic()
                f = nav.send_goal_async(g)
                rclpy.spin_until_future_complete(node, f, timeout_sec=10.0)
                h = f.result()
                if h is None or not h.accepted:
                    row["status"] = "REJECTED"
                else:
                    r = h.get_result_async()
                    rclpy.spin_until_future_complete(node, r, timeout_sec=a.timeout)
                    if r.done():
                        row["status"] = names.get(r.result().status, str(r.result().status))
                        row["error_code"] = getattr(r.result().result, "error_code", None)
                    else:
                        h.cancel_goal_async()
                        row["status"] = "TIMEOUT"
                row["nav_s"] = round(time.monotonic() - t0, 1)
                end = time.monotonic() + SETTLE_S
                while time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=0.05)
                amcl = last.get("amcl")
                row["amcl_age_s"] = round(time.monotonic() - last["t"], 1) if amcl else None
                row |= goal_row(gz_pose(a.robot_model), goal, amcl, loc())
                print(" ".join(f"{k}={row.get(k)}" for k in KEYS if k in row), flush=True)
                rows.append(row)
                if row["status"] != "SUCCEEDED" and a.stop_on_fail:
                    raise KeyboardInterrupt
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    print(summarize(rows))
    if a.csv:
        with open(a.csv, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=KEYS, extrasaction="ignore")
            w.writeheader()
            w.writerows(rows)
        print(f"CSV → {a.csv}")
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--goal", type=parse_xyyaw, action="append", required=True,
                    help="x,y,yaw (map). 여러 번 주면 그 순서로 돎")
    ap.add_argument("--laps", type=int, default=1, help="목표 목록을 몇 바퀴")
    ap.add_argument("--robot-model", default="amr1", help="Gazebo 로봇 모델 이름")
    ap.add_argument("--timeout", type=float, default=120.0, help="목표 하나 최대 시간(s)")
    ap.add_argument("--stop-on-fail", action="store_true", help="실패하면 멈춤")
    ap.add_argument("--ns", default="amr1", help="로봇 이름공간")
    ap.add_argument("--bt", default="", help="navigate_to_pose behavior_tree 경로(빈 값 = 기본 BT). "
                    "도킹 준비 자세 정밀 도착: config/nav2/bt/b_nav_to_pose_precise.xml (B-16)")
    ap.add_argument("--bt-goal", type=int, action="append", default=[],
                    help="--bt를 쓸 --goal 번호(0부터). 주지 않으면 모든 목표에 --bt")
    ap.add_argument("--csv", help="결과 CSV 경로")
    return run_ros(ap.parse_args(argv))


if __name__ == "__main__":
    sys.exit(main())
