"""도킹 반복 시험 — dock_robot을 N번 보내고 Gazebo 정답 자세로 도킹 오차를 잰다 (B파트 담당자, 인식·주행).

B 상세설계 §7 검증 3단계(파레트 밑 도킹 반복)·4단계(충전소 도킹), §7.1 실측 기록용.
Nav2(`scripts/amr_nav2.launch.py`)와 Gazebo가 떠 있어야 한다. 로봇은 움직이지만 다른 노드·파일은 바꾸지 않는다.

한 회차
  1. (2회차부터, 또는 --start-docked) undock_robot으로 빠져나옴
  2. (--away를 주면) navigate_to_pose로 그 자리까지 갔다가
  3. dock_robot(준비 자세까지 Nav2로 감) → 결과·오류 코드·재시도 수·걸린 시간
  4. SETTLE_S 기다린 뒤 `gz model -p`로 로봇(모델 원점 = base_link, amr_lowdeck/model.sdf)과 파레트 자세를 읽음

오차 기준
  - 위치: --pallet-model을 주면 그 회차의 **실제 파레트 가운데**(D §6.4: 허용 오차는 실제 파레트 기준),
          없으면 도킹 목록 자세(docks.yaml pose, map 숫자 = world, D §5.1)
  - 방향: 도킹 목록 yaw. 파레트를 주면 파레트 yaw를 90° 단위로 돌려 도킹 yaw에 가장 가까운 값(다리 4개 대칭)
  - 앞뒤 = 도킹 방향(+ 더 들어감), 옆 = 그 왼쪽(+)
  - 허용(D §6.4 표): pallet_dock 옆 ±0.02 m·앞뒤 ±0.03 m·±3°, charger_dock 옆·앞뒤 ±0.10 m·±10°
  - 파레트 밀림: 첫 회차 전 파레트 자세와 매 회차 뒤 자세의 거리

    source /opt/ros/jazzy/setup.bash
    # 강의실 월드 셀 자리(D layout.yaml v0, 준비 자세 PRE_CELL_1 = (0.19, −1.15)). 파레트 모델 이름은 월드에 맞게
    python3 scripts/b_dock_trials.py --dock CELL_1 --pallet-model <셀 1 파레트 모델> -n 10 --away 0.19,-2.0,1.5708
    python3 scripts/b_dock_trials.py --dock CHARGER_1 -n 5 --away -6.865,4.0,1.5708
    # 도킹 목록에 없는 자리(예: A amr_pallet_test.sdf): 자세를 직접 줌
    # launch에서 docks:=<파일>을 줬다면 같은 파일을 --docks로
    python3 scripts/b_dock_trials.py --dock pallet_1 --docks <docks 파일> --pallet-model pallet_1 -n 3
    python3 scripts/b_dock_trials.py --dock-pose 1.0,0,0 --dock-type pallet_dock --pallet-model pallet_bolt_a -n 5
"""
import argparse
import csv
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from b_gz_truth import gz_pose, parse_gz_pose, parse_xyyaw as _parse_xyyaw, pose_errors, wrap  # noqa: E402,F401

ROOT = Path(__file__).resolve().parents[1]
DOCKS_YAML = ROOT / "config" / "nav2" / "docks.yaml"
SETTLE_S = 1.0
TOLERANCE = {            # (옆 m, 앞뒤 m, 각도 °) — D 지도·좌표 상세설계 §6.4 표
    "pallet_dock": (0.02, 0.03, 3.0),
    "charger_dock": (0.10, 0.10, 10.0),
}
DOCK_ERRORS = {0: "NONE", 901: "DOCK_NOT_IN_DB", 902: "DOCK_NOT_VALID", 903: "FAILED_TO_STAGE",
               904: "FAILED_TO_DETECT_DOCK", 905: "FAILED_TO_CONTROL", 906: "FAILED_TO_CHARGE", 999: "UNKNOWN"}


def snap_yaw(pallet_yaw, dock_yaw):
    """파레트는 90°마다 같은 모양 → 파레트 yaw + k·90° 중 도킹 yaw에 가장 가까운 값."""
    q = math.pi / 2
    return wrap(pallet_yaw + q * round(wrap(dock_yaw - pallet_yaw) / q))


def dock_errors(robot, ref):
    """robot·ref = (x, y, yaw) world. → (앞뒤 m, 옆 m, 각도 °), ref 방향 기준."""
    return pose_errors(robot, ref)


def within(err, dock_type):
    tol = TOLERANCE.get(dock_type)
    if tol is None:
        return None
    longi, lat, yaw = err
    return abs(lat) <= tol[0] and abs(longi) <= tol[1] and abs(yaw) <= tol[2]


def load_dock(name, path=DOCKS_YAML):
    """docks.yaml에서 (type, (x, y, yaw)). 없으면 KeyError."""
    import yaml
    d = yaml.safe_load(Path(path).read_text())["docks"][name]
    x, y, yaw = d["pose"]
    return d["type"], (float(x), float(y), float(yaw))


def parse_xyyaw(s):
    try:
        return _parse_xyyaw(s)
    except ValueError as e:
        raise argparse.ArgumentTypeError(str(e))


def summarize(rows):
    ok = [r for r in rows if r["dock_ok"]]
    lines = [f"도킹 성공 {len(ok)}/{len(rows)}"]
    if ok and ok[0].get("long_mm") is not None:
        for k, unit in (("long_mm", "mm"), ("lat_mm", "mm"), ("yaw_deg", "°")):
            v = [r[k] for r in ok if r.get(k) is not None]
            lines.append(f"  {k}: {min(v):+.1f} ~ {max(v):+.1f} {unit}, 평균 {sum(v) / len(v):+.1f}")
        inside = [r for r in ok if r.get("within") is True]
        lines.append(f"  허용 안 {len(inside)}/{len(ok)}")
    return "\n".join(lines)


def run_ros(a, dock_type, dock_pose):
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from action_msgs.msg import GoalStatus
    from nav2_msgs.action import DockRobot, NavigateToPose, UndockRobot
    from rclpy.action import ActionClient

    rclpy.init()
    node = rclpy.create_node("b_dock_trials", namespace=a.ns)

    def call(client, goal, timeout):
        if not client.wait_for_server(timeout_sec=10.0):
            return None, f"{client._action_name} 서버 없음"
        f = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, f, timeout_sec=10.0)
        h = f.result()
        if h is None or not h.accepted:
            return None, "거부됨"
        r = h.get_result_async()
        rclpy.spin_until_future_complete(node, r, timeout_sec=timeout)
        if not r.done():
            h.cancel_goal_async()
            return None, f"{timeout:.0f} s 넘음"
        st = r.result().status
        return r.result().result, "" if st == GoalStatus.STATUS_SUCCEEDED else f"status {st}"

    def pose_msg(p):
        m = PoseStamped()
        m.header.frame_id = "map"
        m.pose.position.x, m.pose.position.y = p[0], p[1]
        m.pose.orientation.z, m.pose.orientation.w = math.sin(p[2] / 2), math.cos(p[2] / 2)
        return m

    undock = ActionClient(node, UndockRobot, "undock_robot")
    nav = ActionClient(node, NavigateToPose, "navigate_to_pose")
    dock = ActionClient(node, DockRobot, "dock_robot")

    pallet0 = gz_pose(a.pallet_model) if a.pallet_model else None
    if a.pallet_model and pallet0 is None:
        print(f"파레트 모델 {a.pallet_model} 자세를 못 읽음(gz model)", file=sys.stderr)
        return 2
    rows = []
    try:
        for k in range(1, a.n + 1):
            row = {"trial": k, "undock_ok": None, "away_ok": None}
            if k > 1 or a.start_docked:
                res, why = call(undock, UndockRobot.Goal(dock_type=dock_type), a.timeout)
                row["undock_ok"] = bool(res and res.success and not why)
                if not row["undock_ok"]:
                    print(f"[{k}] 빠져나오기 실패 {why or res.error_code} → 시험 멈춤(로봇 위치 확인 필요)")
                    rows.append(row | {"dock_ok": False, "error": "UNDOCK_FAILED"})
                    break
            if a.away:
                res, why = call(nav, NavigateToPose.Goal(pose=pose_msg(a.away)), a.timeout)
                row["away_ok"] = bool(res is not None and not why)
                if not row["away_ok"]:
                    print(f"[{k}] --away 이동 실패 {why} → 그 자리에서 도킹 계속")
            g = DockRobot.Goal(navigate_to_staging_pose=True, max_staging_time=float(a.timeout))
            if a.dock:
                g.use_dock_id, g.dock_id = True, a.dock
            else:
                g.use_dock_id, g.dock_pose, g.dock_type = False, pose_msg(dock_pose), dock_type
            t0 = time.monotonic()
            res, why = call(dock, g, a.timeout)
            row["dock_s"] = round(time.monotonic() - t0, 1)
            row["dock_ok"] = bool(res and res.success and not why)
            row["error"] = DOCK_ERRORS.get(res.error_code, str(res.error_code)) if res else why
            row["retries"] = res.num_retries if res else None
            time.sleep(SETTLE_S)
            robot = gz_pose(a.robot_model)
            ref = dock_pose
            if a.pallet_model:
                pal = gz_pose(a.pallet_model)
                if pal:
                    ref = (pal[0], pal[1], snap_yaw(pal[2], dock_pose[2]))
                    row["pallet_moved_mm"] = round(math.hypot(pal[0] - pallet0[0], pal[1] - pallet0[1]) * 1000, 1)
            if robot:
                longi, lat, yaw = dock_errors(robot, ref)
                row |= {"long_mm": round(longi * 1000, 1), "lat_mm": round(lat * 1000, 1),
                        "yaw_deg": round(yaw, 2), "within": within((longi, lat, yaw), dock_type)}
            print(f"[{k}] " + " ".join(f"{key}={v}" for key, v in row.items() if key != "trial"), flush=True)
            rows.append(row)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    print(summarize(rows))
    if a.csv:
        keys = ["trial", "undock_ok", "away_ok", "dock_ok", "error", "retries", "dock_s",
                "long_mm", "lat_mm", "yaw_deg", "within", "pallet_moved_mm"]
        with open(a.csv, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=keys, extrasaction="ignore")
            w.writeheader()
            w.writerows(rows)
        print(f"CSV → {a.csv}")
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    where = ap.add_mutually_exclusive_group(required=True)
    where.add_argument("--dock", help="docks.yaml 도킹 이름(dock_id)")
    where.add_argument("--dock-pose", type=parse_xyyaw, help="x,y,yaw (map) — 도킹 목록에 없는 자리")
    ap.add_argument("--docks", default=str(DOCKS_YAML),
                    help="도킹 목록 파일 — amr_nav2.launch.py의 docks:=와 같은 파일(기본 config/nav2/docks.yaml)")
    ap.add_argument("--dock-type", help="pallet_dock / charger_dock (--dock이면 docks.yaml 값이 기본)")
    ap.add_argument("--pallet-model", help="Gazebo 파레트 모델 이름 — 주면 실제 파레트 기준 오차")
    ap.add_argument("--robot-model", default="amr1", help="Gazebo 로봇 모델 이름")
    ap.add_argument("--away", type=parse_xyyaw, help="x,y,yaw (map) — 매 회차 도킹 전에 갈 자리")
    ap.add_argument("-n", type=int, default=5, help="회차 수")
    ap.add_argument("--start-docked", action="store_true", help="1회차도 빠져나오기부터")
    ap.add_argument("--timeout", type=float, default=150.0, help="액션 하나 최대 시간(s)")
    ap.add_argument("--ns", default="amr1", help="로봇 이름공간")
    ap.add_argument("--csv", help="결과 CSV 경로")
    a = ap.parse_args(argv)
    if a.dock:
        try:
            dock_type, dock_pose = load_dock(a.dock, a.docks)
        except KeyError:
            ap.error(f"{a.docks}에 도킹 {a.dock!r}이 없음 (--docks로 launch의 docks:= 파일을 주세요)")
        dock_type = a.dock_type or dock_type
    else:
        if not a.dock_type:
            ap.error("--dock-pose에는 --dock-type이 필요")
        dock_type, dock_pose = a.dock_type, a.dock_pose
    return run_ros(a, dock_type, dock_pose)


if __name__ == "__main__":
    sys.exit(main())
