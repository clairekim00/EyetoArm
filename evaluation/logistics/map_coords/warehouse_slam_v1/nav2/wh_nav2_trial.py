#!/usr/bin/env python3
"""창고 v1 후보 격리 Nav2 주행 시험 — 원자료 기록(trial)과 다시 계산(analyse) (D, builder2, 2026-12-08).

trial   [ROS·Gazebo 필요, run_nav2_v1.sh 가 부름] wh_nav2_v1.TOUR(후보 그래프) 다음 VERIFY_TOUR(검증 전용 경유점,
        안쪽 통로 2개 — 운영 목적지 아님) 순서로 navigate_to_pose(접근점 PRE_* 은 정밀 BT),
        도착마다 --settle 초 정지 구간을 두고, 그동안·주행 중 원자료를 그대로 적음(가공 없음):
          raw_truth.csv   Gazebo 정답: gz topic /world/<w>/dynamic_pose/info 의 amr1 자세, 메시지 header sim 시각
          raw_tf.csv      TF map→base_link 와 map→odom (변환 자체의 stamp), 20 Hz
          raw_amcl.csv    /<ns>/amcl_pose (header stamp, 공분산 xx·yy·yawyaw)
          raw_odom.csv    /<ns>/odom 속도 (stamp)
          plans.jsonl     /<ns>/plan (stamp, 점 전부)
          events.jsonl    목표마다 node·목표 자세·보낸/끝난 sim 시각·결과 상태·error_code·정지 구간 시작/끝 sim 시각
analyse [Gazebo 없음] 위 원자료 + candidate_layout/graph + 월드 격자(check 와 같은 방법) + (있으면) keepout 마스크로
          접근점마다: 결과 상태, 정지 구간의 정답 평균, TF−정답(같은 sim 시각으로 보간)·AMCL−정답(AMCL stamp 시각) 최대 오차
          목표마다 주행 구간의 정답 궤적이 지난 통로(back·front·outer_L·inner_L·inner_R·outer_R, 랙 안이면 RACK),
          직선(앞 목표→이 목표)이 지나는 통로와 다르면 바깥 우회(outer_detour)·지름길로 적음
          전체 주행: 정답 외곽(빈 0.40 × 0.30)이 월드 장애물·keepout 칸과 겹친 표본 수, 그래프 edge 에서 벗어난 거리(최대·95%)
        기준(과제): 접근점 정지 구간 TF·AMCL 오차 ≤ 0.03 m · 2°, 상태 SUCCEEDED, 외곽 겹침 0, keepout 0.

    python3 wh_nav2_trial.py trial   --out <run>/trial [--ns amr1] [--world-name sort_cell] [--settle 3] [--laps 1]
    python3 wh_nav2_trial.py analyse --run <run>/trial [--mask <keepout.yaml>]
"""
import argparse
import bisect
import csv
import json
import math
import re
import subprocess
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import wh_nav2_v1 as W  # noqa: E402

FOOT_EMPTY = (0.20, 0.15)       # amr_lowdeck 반 길이·반 폭 (B params footprint)
TF_ALIGN_S = 0.06               # TF 표본과 정답 시각 차이 허용(20 Hz 기록)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_q(z, w, x=0.0, y=0.0):
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


# ================================================================ trial
class GzTruth(threading.Thread):
    """gz topic -e 텍스트 흐름에서 model 이름의 자세를 header sim 시각과 함께 CSV 로."""
    _NUM = r"(-?[\d.]+(?:e[-+]?\d+)?)"

    def __init__(self, world, model, path, topic):
        super().__init__(daemon=True)
        self.model, self.path = model, path
        self.cmd = ["gz", "topic", "-e", "-t", f"/world/{world}/{topic}"]
        self.n, self.stop_flag, self.proc = 0, False, None

    def run(self):
        self.proc = subprocess.Popen(self.cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1)
        buf = []
        with open(self.path, "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(["sim_t", "x", "y", "z", "yaw"])
            for line in self.proc.stdout:
                if self.stop_flag:
                    break
                if line.startswith("header {") and buf:
                    self._emit("".join(buf), w)
                    buf = []
                buf.append(line)
        self.proc.terminate()

    def _emit(self, msg, w):
        m = re.search(r"header \{\s*stamp \{\s*(?:sec: (\d+))?\s*(?:nsec: (\d+))?", msg)
        if not m:
            return
        t = int(m.group(1) or 0) + int(m.group(2) or 0) * 1e-9
        for blk in msg.split("pose {")[1:]:
            if f'name: "{self.model}"' not in blk:
                continue
            g = lambda k, s: float((re.search(rf"\b{k}: {self._NUM}", s) or [0, 0])[1])  # noqa: E731
            pos, ori = blk.split("orientation")[0], (blk.split("orientation")[1] if "orientation" in blk else "")
            qx, qy, qz = g("x", ori), g("y", ori), g("z", ori)
            qw = g("w", ori) if "w:" in ori else 1.0
            w.writerow([f"{t:.4f}", f"{g('x', pos):.5f}", f"{g('y', pos):.5f}", f"{g('z', pos):.5f}",
                        f"{yaw_q(qz, qw, qx, qy):.6f}"])
            self.n += 1
            return


def cmd_trial(a):
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from rclpy.parameter import Parameter
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry, Path as NavPath
    from nav2_msgs.action import NavigateToPose
    from tf2_ros import Buffer
    from tf2_msgs.msg import TFMessage

    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node("wh_v1_trial", namespace=a.ns,
                             parameter_overrides=[Parameter("use_sim_time", value=True)])
    buf = Buffer()
    # TransformListener 는 절대 /tf 를 들음 → 이름공간 tf(/<ns>/tf·tf_static)를 직접 넣음(b_gz_truth.tf_lookup 과 같은 방식)
    node.create_subscription(TFMessage, "tf", lambda m: [buf.set_transform(t, "wh") for t in m.transforms], 100)
    node.create_subscription(TFMessage, "tf_static", lambda m: [buf.set_transform_static(t, "wh") for t in m.transforms],
                             QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                        durability=DurabilityPolicy.TRANSIENT_LOCAL))
    files = {k: open(out / f, "w", newline="") for k, f in
             (("tf", "raw_tf.csv"), ("amcl", "raw_amcl.csv"), ("odom", "raw_odom.csv"))}
    wr = {k: csv.writer(v) for k, v in files.items()}
    wr["tf"].writerow(["stamp", "map_base_x", "map_base_y", "map_base_yaw", "map_odom_x", "map_odom_y", "map_odom_yaw"])
    wr["amcl"].writerow(["stamp", "x", "y", "yaw", "cov_xx", "cov_yy", "cov_aa"])
    wr["odom"].writerow(["stamp", "vx", "wz"])
    amcl_recv = open(out / "raw_amcl_recv.csv", "w")   # amcl_pose stamp 와 받은 sim 시각(callback 순서 근거)
    amcl_recv.write("stamp,recv_sim_t\n")
    plans = open(out / "plans.jsonl", "w")
    events = open(out / "events.jsonl", "w")
    st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9  # noqa: E731

    last_amcl = {"t": -1.0, "n": 0}

    def on_amcl(m):
        p, c = m.pose.pose, m.pose.covariance
        last_amcl["t"] = st(m.header)
        last_amcl["n"] += 1
        amcl_recv.write(f"{st(m.header):.4f},{sim_now():.4f}\n")
        wr["amcl"].writerow([f"{st(m.header):.4f}", f"{p.position.x:.5f}", f"{p.position.y:.5f}",
                             f"{yaw_q(p.orientation.z, p.orientation.w, p.orientation.x, p.orientation.y):.6f}",
                             f"{c[0]:.3e}", f"{c[7]:.3e}", f"{c[35]:.3e}"])
    last_odom = {"t": 0.0}

    last_twist = {"vx": 0.0, "wz": 0.0}

    def on_odom(m):
        last_twist["vx"], last_twist["wz"] = m.twist.twist.linear.x, m.twist.twist.angular.z
        t = st(m.header)
        if t - last_odom["t"] >= 0.05:
            last_odom["t"] = t
            wr["odom"].writerow([f"{t:.4f}", f"{m.twist.twist.linear.x:.4f}", f"{m.twist.twist.angular.z:.4f}"])

    def on_plan(m):
        plans.write(json.dumps({"stamp": st(m.header), "frame": m.header.frame_id,
                                "xy": [[round(p.pose.position.x, 4), round(p.pose.position.y, 4)] for p in m.poses],
                                # 실제 /plan 자세 방향(main 041026): 경로 점마다 yaw(rad)
                                "yaw": [round(yaw_q(p.pose.orientation.z, p.pose.orientation.w, p.pose.orientation.x,
                                                    p.pose.orientation.y), 5) for p in m.poses]}) + "\n")
    tl = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(PoseWithCovarianceStamped, "amcl_pose", on_amcl, tl)
    node.create_subscription(Odometry, "odom", on_odom, 20)
    from std_srvs.srv import Empty
    nm_cli = node.create_client(Empty, "request_nomotion_update")
    node.create_subscription(NavPath, "plan", on_plan, 10)
    last_tf = {"t": None}

    def tf_tick():
        try:
            mb = buf.lookup_transform("map", "base_link", rclpy.time.Time())
            mo = buf.lookup_transform("map", "odom", rclpy.time.Time())
        except Exception:
            return
        t = st(mb.header)
        if t == last_tf["t"]:
            return
        last_tf["t"] = t
        r = lambda tr: (tr.transform.translation.x, tr.transform.translation.y,  # noqa: E731
                        yaw_q(tr.transform.rotation.z, tr.transform.rotation.w, tr.transform.rotation.x, tr.transform.rotation.y))
        wr["tf"].writerow([f"{t:.4f}", *(f"{v:.6f}" for v in r(mb)), *(f"{v:.6f}" for v in r(mo))])
    node.create_timer(0.05, tf_tick)
    truth = GzTruth(a.world_name, a.robot_model, out / "raw_truth.csv", a.truth_topic)
    truth.start()

    def sim_now():
        return node.get_clock().now().nanoseconds * 1e-9

    def spin_for(sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)

    cli = ActionClient(node, NavigateToPose, "navigate_to_pose")
    if not cli.wait_for_server(timeout_sec=a.wait):
        print(f"FAIL /{a.ns}/navigate_to_pose 없음")
        return 2
    spin_for(a.settle)    # 시작 정지 구간(초기 AMCL 확인용)
    goals = W.tour_goals(verify=a.verify, tour=a.tour)
    _, gr = W._graph()
    from nav2_msgs.action import BackUp
    bcli = ActionClient(node, BackUp, "backup")
    if a.reverse_backup and not bcli.wait_for_server(timeout_sec=10):
        raise SystemExit("backup action 없음")
    fails = 0
    for lap in range(a.laps):
        for i, (x, y, yaw, name, precise, kind) in enumerate(goals):
            prev = goals[i - 1][3] if i else None
            e_rev = gr.edges.get(f"{prev}__{name}") if prev else None
            if a.reverse_backup and e_rev is not None and e_rev.reverse:
                # 그래프 뒤로 edge(PRE → TP/AISLE): Nav2 표준 BackUp 으로 곧게 뒤로(PRE 에서 제자리 회전 없음)
                bg = BackUp.Goal()
                bg.target.x = float(e_rev.length_m)
                bg.speed = a.backup_speed
                bg.time_allowance.sec = int(e_rev.length_m / a.backup_speed * 3 + 10)
                ev = {"lap": lap, "i": i, "node": name, "kind": "reverse_backup", "target": [x, y, yaw], "precise_bt": False,
                      "edge": e_rev.edge_id, "sent_t": sim_now(), "sent_wall": time.time()}
                fut = bcli.send_goal_async(bg)
                while not fut.done():
                    rclpy.spin_once(node, timeout_sec=0.02)
                gh = fut.result()
                status = "REJECTED"
                if gh.accepted:
                    rf = gh.get_result_async()
                    while not rf.done():
                        rclpy.spin_once(node, timeout_sec=0.02)
                    status = {4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}.get(rf.result().status, str(rf.result().status))
                ev["status"] = status
                ev["end_t"] = ev["settle_start_t"] = sim_now()
                spin_for(0.5)
                ev["settle_end_t"] = sim_now()
                events.write(json.dumps(ev) + "\n")
                events.flush()
                fails += status != "SUCCEEDED"
                print(f"  lap {lap} {i:2} {name:14} {status:10} {ev['end_t'] - ev['sent_t']:6.1f} s(sim) 뒤로 {e_rev.length_m} m", flush=True)
                continue
            g = NavigateToPose.Goal()
            g.pose = PoseStamped()
            g.pose.header.frame_id = "map"
            g.pose.pose.position.x, g.pose.pose.position.y = x, y
            g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            if precise and a.precise:
                g.behavior_tree = str(W.PRECISE_BT)
            ev = {"lap": lap, "i": i, "node": name, "kind": kind, "target": [x, y, yaw], "precise_bt": bool(precise and a.precise),
                  "sent_t": sim_now(), "sent_wall": time.time()}
            fut = cli.send_goal_async(g)
            while not fut.done():
                rclpy.spin_once(node, timeout_sec=0.02)
            gh = fut.result()
            if not gh.accepted:
                ev["status"] = "REJECTED"
            else:
                rf = gh.get_result_async()
                t0 = time.monotonic()
                while not rf.done() and time.monotonic() - t0 < a.timeout:
                    rclpy.spin_once(node, timeout_sec=0.02)
                if rf.done():
                    names = {4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}
                    ev["status"] = names.get(rf.result().status, str(rf.result().status))
                    ev["error_code"] = getattr(rf.result().result, "error_code", None)
                else:
                    ev["status"] = "TIMEOUT"
                    gh.cancel_goal_async()
                    spin_for(1.0)
            ev["end_t"] = sim_now()
            if a.nomotion and precise and ev["status"] == "SUCCEEDED":
                # Nav2 표준 센서 갱신: 실제로 멈춘 뒤(odom vx·wz 0 이 0.5 s 이어짐) request_nomotion_update 를 부르고,
                # 그 뒤 미리 정한 고정 창(a.settle) 전체를 계측. 정답·자세 재설정 없음
                still_since, w0 = None, time.monotonic()
                while time.monotonic() - w0 < 5.0:
                    rclpy.spin_once(node, timeout_sec=0.02)
                    if abs(last_twist["vx"]) < 0.005 and abs(last_twist["wz"]) < 0.01:
                        still_since = still_since or sim_now()
                        if sim_now() - still_since >= 0.5:
                            break
                    else:
                        still_since = None
                ev["still_t"] = sim_now()
                ev["still_since_t"] = still_since
                n_before, t_before = last_amcl["n"], last_amcl["t"]
                fut = nm_cli.call_async(Empty.Request()) if nm_cli.wait_for_service(timeout_sec=2.0) else None
                while fut is not None and not fut.done():
                    rclpy.spin_once(node, timeout_sec=0.02)
                ev["nomotion_req_t"] = sim_now() if fut is not None else None
                # 요청 뒤 새 amcl_pose(stamp ≥ 요청 시각)가 실제로 나왔는지 확인하고 나서 고정 창 시작
                w1 = time.monotonic()
                ev["nomotion_resp_t"] = sim_now() if fut is not None and fut.done() else None
                n_resp = last_amcl["n"]
                # 근거 = 서비스 응답 뒤에 "받은" 새 amcl_pose(받은 수가 응답 시점보다 늘어남). stamp 만으로는 요청 전 scan 처리와 구분 못 함
                while fut is not None and last_amcl["n"] <= n_resp and time.monotonic() - w1 < 3.0:
                    rclpy.spin_once(node, timeout_sec=0.02)
                ev["nomotion_amcl_n"] = [n_before, n_resp, last_amcl["n"]]
                ev["nomotion_amcl_stamp_before"] = t_before
                # 증명: 응답 뒤 새 callback + stamp 가 요청 전 마지막보다 새것 + stamp ≥ odom 정지 시작(still_since)
                ev["nomotion_amcl_t"] = last_amcl["t"] if (fut is not None and last_amcl["n"] > n_resp and last_amcl["t"] > t_before
                                                          and still_since is not None and last_amcl["t"] >= still_since) else None
            ev["settle_start_t"] = sim_now()
            spin_for(a.settle)
            ev["settle_end_t"] = sim_now()
            events.write(json.dumps(ev) + "\n")
            events.flush()
            fails += ev["status"] != "SUCCEEDED"
            print(f"  lap {lap} {i:2} {name:14} {ev['status']:10} {ev['end_t'] - ev['sent_t']:6.1f} s(sim)", flush=True)
            if ev["status"] != "SUCCEEDED" and a.stop_on_fail:
                break
    # 마지막 정지 구간 뒤로 sim 0.5 s 이상 더 받아 창을 다 덮고 나서 멈춤(main 033353)
    t_end = sim_now()
    w0 = time.monotonic()
    while sim_now() < t_end + 0.6 and time.monotonic() - w0 < 10:
        rclpy.spin_once(node, timeout_sec=0.05)
    time.sleep(0.3)
    truth.stop_flag = True
    if truth.proc:
        truth.proc.terminate()
    truth.join(timeout=5)   # 정답 파일 닫힘(flush)까지 기다림
    for f in (*files.values(), plans, events, amcl_recv):
        f.close()
    node.destroy_node()
    rclpy.shutdown()
    print(f"정답 표본 {truth.n}개. 원자료 {out}")
    print("RESULT", "OK" if not fails else f"FAIL {fails}")
    return 0 if not fails else 1


# ================================================================ analyse
def _read(path, cols):
    rows = list(csv.DictReader(open(path)))
    return [tuple(float(r[c]) for c in cols) for r in rows]


def _interp(series, t):
    """series [(t, x, y, yaw), …] 시각 정렬. t 의 앞뒤 표본으로 보간, (값, 가장 가까운 표본과의 시각 차)."""
    ts = [s[0] for s in series]
    k = bisect.bisect_left(ts, t)
    if k == 0 or k >= len(ts):
        j = min(max(k, 0), len(ts) - 1)
        return series[j][1:], abs(ts[j] - t)
    a, b = series[k - 1], series[k]
    u = (t - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 0.0
    yaw = a[3] + u * wrap(b[3] - a[3])
    return (a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2]), wrap(yaw)), min(t - a[0], b[0] - t)


def _err(p, truth):
    dx, dy = p[0] - truth[0], p[1] - truth[1]
    c, s = math.cos(truth[2]), math.sin(truth[2])
    return {"long_m": dx * c + dy * s, "lat_m": -dx * s + dy * c, "xy_m": math.hypot(dx, dy),
            "yaw_deg": math.degrees(wrap(p[2] - truth[2]))}


def cmd_analyse(a):
    run = Path(a.run)
    truth = _read(run / "raw_truth.csv", ("sim_t", "x", "y", "yaw"))
    tf = _read(run / "raw_tf.csv", ("stamp", "map_base_x", "map_base_y", "map_base_yaw"))
    amcl = _read(run / "raw_amcl.csv", ("stamp", "x", "y", "yaw"))
    events = [json.loads(line) for line in open(run / "events.jsonl")]
    truth_raw_t = [s_[0] for s_ in truth]   # 정렬 전 순서(단조 확인용)
    truth.sort()
    tf.sort()
    amcl.sort()
    odom = sorted(_read(run / "raw_odom.csv", ("stamp", "vx", "wz"))) if (run / "raw_odom.csv").exists() else []
    # 첫 센서 posterior = 초기 자세 메시지(첫 행) 다음, 첫 목표를 보낸 뒤 처음 나온 amcl_pose
    first_post = next((am[0] for am in amcl[1:] if events and am[0] >= events[0]["sent_t"]), None)
    rep = {"run": str(run), "tol_m": W.TOL_POS_M, "tol_deg": W.TOL_YAW_DEG, "n": {"truth": len(truth), "tf": len(tf),
           "amcl": len(amcl), "events": len(events)}, "goals": [], "fail": []}
    prev_xy = None
    for ev in events:
        leg = [s for s in truth if ev["sent_t"] <= s[0] <= ev["end_t"]]
        tx_, ty_ = ev["target"][0], ev["target"][1]
        start_xy = (leg[0][1], leg[0][2]) if leg else prev_xy
        straight = [] if start_xy is None else \
            W.corridors([(start_xy[0] + u / 50 * (tx_ - start_xy[0]), start_xy[1] + u / 50 * (ty_ - start_xy[1])) for u in range(51)])
        driven = W.corridors([(s[1], s[2]) for s in leg])
        prev_xy = (tx_, ty_)
        row = {"lap": ev["lap"], "i": ev["i"], "node": ev["node"], "kind": ev.get("kind", "graph"), "status": ev["status"],
               "corridors": driven, "straight_corridors": straight,
               "outer_detour": bool(set(driven) & {"outer_L", "outer_R"}) and not set(straight) & {"outer_L", "outer_R"},
               "inner_used": sorted(set(driven) & {"inner_L", "inner_R"}),
               "nav_sim_s": round(ev["end_t"] - ev["sent_t"], 2), "settle": [ev["settle_start_t"], ev["settle_end_t"]]}
        ts = [s for s in truth if ev["settle_start_t"] <= s[0] <= ev["settle_end_t"]]
        if ts and odom:
            _mv = [o[0] for o in odom if ev["settle_start_t"] <= o[0] <= ev["settle_end_t"] and (abs(o[1]) >= 0.005 or abs(o[2]) >= 0.01)]
            ts = [s for s in ts if not _mv or s[0] >= max(_mv)] or ts   # 도착 자세 평균도 멈춘 뒤 정답으로
        if ts:
            mx = sum(s[1] for s in ts) / len(ts)
            my = sum(s[2] for s in ts) / len(ts)
            myaw = math.atan2(sum(math.sin(s[3]) for s in ts), sum(math.cos(s[3]) for s in ts))
            row["truth_mean"] = [round(mx, 4), round(my, 4), round(myaw, 5)]
            row["truth_spread_mm"] = round(1000 * max(math.hypot(s[1] - mx, s[2] - my) for s in ts), 1)
            tx, ty, tyaw = ev["target"]
            row["arrive_vs_target"] = {k: round(v, 4) for k, v in _err((mx, my, myaw), (tx, ty, tyaw)).items()}
            # D 기존 접근점 범위 5 cm·5° 안인지(도착 정확도 표시일 뿐, 위치 계측 기준과 별개)
            row["arrive_vs_target"]["within_D_5cm_5deg"] = row["arrive_vs_target"]["xy_m"] <= 0.05 and \
                abs(row["arrive_vs_target"]["yaw_deg"]) <= 5.0
            row["after_first_posterior"] = first_post is not None and first_post <= ev["end_t"]
            if "nomotion_req_t" in ev:   # 재갱신은 trial 이 증명한 경우만 confirmed(응답 뒤 새 callback·새 stamp·정지 뒤 stamp)
                row["nomotion"] = {k: ev.get(k) for k in ("still_since_t", "still_t", "nomotion_req_t", "nomotion_resp_t",
                                                          "nomotion_amcl_stamp_before", "nomotion_amcl_n", "nomotion_amcl_t")}
                # 035159 까지는 callback 수·받은 시각을 기록하지 않아 stamp ≥ still_t 만 봄 → 증명 아님(None = 판정 불가)
                row["nomotion"]["confirmed"] = (ev.get("nomotion_amcl_t") is not None) if "nomotion_amcl_n" in ev else None
            # odom 이 완전히 멈춘 뒤만 계측(SUCCEEDED 뒤에도 속도 평활기 감속으로 ~0.4 s 더 돎 → 그 구간은 위치 계측 근거 아님)
            ow = [o for o in odom if ev["settle_start_t"] <= o[0] <= ev["settle_end_t"]]
            moving = [o[0] for o in ow if abs(o[1]) >= 0.005 or abs(o[2]) >= 0.01]
            still_t0 = max(moving) if moving else ev["settle_start_t"]
            still_s = ev["settle_end_t"] - still_t0
            row["odom_still"] = {"n": len(ow), "max_vx": round(max((abs(o[1]) for o in ow), default=0), 4),
                                 "max_wz": round(max((abs(o[2]) for o in ow), default=0), 4),
                                 "still_from_t": still_t0, "still_s": round(still_s, 2), "still": bool(ow) and still_s >= 1.0}
            t_end = [s_ for s_ in truth if s_[0] >= ev["end_t"]]
            t_st = [s_ for s_ in truth if s_[0] >= still_t0]
            if t_end and t_st:   # SUCCEEDED 뒤 멈출 때까지 더 움직인 양(도착 행동, 위치 추정과 별개)
                row["post_success_coast"] = {"xy_m": round(math.hypot(t_st[0][1] - t_end[0][1], t_st[0][2] - t_end[0][2]), 4),
                                             "yaw_deg": round(math.degrees(wrap(t_st[0][3] - t_end[0][3])), 2),
                                             "s": round(still_t0 - ev["end_t"], 2)}
            e_tf = []
            for s in [s_ for s_ in ts if s_[0] >= still_t0]:
                p, dt = _interp(tf, s[0]) if tf else (None, 1e9)
                if p is not None and dt <= TF_ALIGN_S:
                    e_tf.append(_err(p, s[1:]))
            e_am = []
            for am in amcl:
                if ev["settle_start_t"] <= am[0] <= ev["settle_end_t"]:
                    p, dt = _interp(truth, am[0])
                    if dt <= TF_ALIGN_S:
                        e_am.append(_err(am[1:], p))
            last_am = [am for am in amcl if am[0] <= ev["settle_end_t"]]
            if last_am:
                p, dt = _interp(truth, last_am[-1][0])
                row["amcl_last"] = {"stamp": last_am[-1][0], "age_at_settle_end_s": round(ev["settle_end_t"] - last_am[-1][0], 2),
                                    # stale = 도착(end_t) 뒤 새 amcl_pose 가 없음(update_min_d 0.25·min_a 0.2 라 정지 중엔 안 나옴).
                                    # 기준은 그대로 적용(마지막 AMCL 을 그 stamp 시각의 정답과 비교), stale 은 표시만
                                    "stale": last_am[-1][0] < ev["end_t"],
                                    **{k: round(v, 4) for k, v in _err(last_am[-1][1:], p).items()}}

            def mx_(es, k):
                return round(max(abs(e[k]) for e in es), 4) if es else None
            row["tf_n"], row["tf_max_xy_m"], row["tf_max_yaw_deg"] = len(e_tf), mx_(e_tf, "xy_m"), mx_(e_tf, "yaw_deg")
            row["amcl_n"], row["amcl_max_xy_m"], row["amcl_max_yaw_deg"] = len(e_am), mx_(e_am, "xy_m"), mx_(e_am, "yaw_deg")
        is_pre = ev["node"].startswith("PRE_")
        ok = ev["status"] == "SUCCEEDED" and "RACK" not in row["corridors"]
        if is_pre:
            ok &= row.get("tf_max_xy_m") is not None and row["tf_max_xy_m"] <= W.TOL_POS_M \
                and row["tf_max_yaw_deg"] <= W.TOL_YAW_DEG
            am = row.get("amcl_last")
            ok &= am is not None and am["xy_m"] <= W.TOL_POS_M and abs(am["yaw_deg"]) <= W.TOL_YAW_DEG
            # 근거 조건(기준 완화 아님, 더 엄격): 정지 구간에 odom 이 멈춰 있고, 첫 센서 posterior 뒤의 도착이어야 함
            ok &= row.get("odom_still", {}).get("still", False) and row.get("after_first_posterior", False)
        row["ok"] = bool(ok)
        if not ok:
            rep["fail"].append(f"{ev['node']} (lap {ev['lap']} #{ev['i']}): {ev['status']} tf {row.get('tf_max_xy_m')} m "
                               f"{row.get('tf_max_yaw_deg')}° amcl {row.get('amcl_last', {}).get('xy_m')} m {row.get('amcl_last', {}).get('yaw_deg')}° "
                               f"still {row.get('odom_still', {}).get('still')} posterior {row.get('after_first_posterior')}")
        rep["goals"].append(row)

    # 외곽·통로·keepout (정답 기준). 격자 대신 월드 충돌 다각형(wh_geom)과 마스크 칸 가운데로 직접, 선분 보간
    import wh_geom
    _, gr = W._graph()
    segs = [((gr.nodes[e.start].x, gr.nodes[e.start].y), (gr.nodes[e.end].x, gr.nodes[e.end].y), eid)
            for eid, e in gr.edges.items()]
    gwarn = []
    obstacles = wh_geom.world_obstacles(W.WORLD, W.MODEL_DIRS, warn=gwarn)
    if gwarn:
        rep["fail"].append(f"월드 형상 못 읽음 {gwarn}")
    mask = W._load_mask(a.mask) if a.mask else None
    devs, used = [], {}
    sent = [ev["sent_t"] for ev in events]   # 표본은 그 시각 직전에 보낸 목표의 구간(다음 목표를 보낼 때까지)으로 셈

    def leg_kind(t):
        k = bisect.bisect_right(sent, t) - 1
        return events[k].get("kind", "graph") if k >= 0 else "graph"
    for s_ in truth:
        if leg_kind(s_[0]) != "verify_only":   # 검증 전용 구간은 그래프 밖이 정상 → 이탈 계산에서 뺌
            d, best = min((W._dist_seg(s_[1:3], p, q), eid) for p, q, eid in segs)
            devs.append(d)
            used[best] = used.get(best, 0) + 1
    foot = wh_geom.check_path([(s_[1], s_[2], s_[3]) for s_ in truth[::max(1, a.stride)]], obstacles, FOOT_EMPTY, mask)
    # keepout 표본을 하나씩: sim 시각·자세·외곽 안 마스크 칸 가운데·마스크 영역 이름(builder3 사각형/원). 월드 형상 겹침과 따로 셈
    MASK_AREAS = [("rack_left", -5.475, -1.475, 1.65, 2.35), ("rack_center", -5.475, -1.475, -0.35, 0.35),
                  ("rack_right", -5.475, -1.475, -2.35, -1.65), ("belt_rails", 0.41, 0.69, -3.02, 3.02),
                  ("pallet_p1", -0.08, 0.40, -0.74, -0.26), ("pallet_p2", -0.08, 0.40, 0.26, 0.74)]

    def area_of(cx, cy):
        if math.hypot(cx, cy) <= 0.0755 + 0.02:
            return "arm_base"
        for nm, x0, x1, y0, y1 in MASK_AREAS:
            if x0 - 0.02 <= cx <= x1 + 0.02 and y0 - 0.02 <= cy <= y1 + 0.02:
                return nm
        return "other"
    ko_list = []
    if mask is not None:
        for s_ in truth[::max(1, a.stride)]:
            cells = []
            wh_geom.keepout_centers(mask, wh_geom.footprint(s_[1], s_[2], s_[3], FOOT_EMPTY), cells)
            if cells:
                k = bisect.bisect_right(sent, s_[0]) - 1
                ko_list.append({"sim_t": s_[0], "pose": [round(s_[1], 4), round(s_[2], 4), round(math.degrees(s_[3]), 2)],
                                "leg": f"#{events[k]['i']} {events[k]['node']} ({events[k].get('kind')})" if k >= 0 else None,
                                "cells": cells, "areas": sorted({area_of(*c) for c in cells}),
                                "geom_min_gap_m": wh_geom.check_path([(s_[1], s_[2], s_[3])], obstacles, FOOT_EMPTY)["min_gap_m"]})
    foot["keepout_detail"] = ko_list
    devs.sort()
    rep["trajectory"] = {"samples": len(truth), "graph_leg_samples": len(devs),
                         "graph_dev_max_m": round(devs[-1], 3) if devs else None,
                         "graph_dev_p95_m": round(devs[int(0.95 * (len(devs) - 1))], 3) if devs else None,
                         "footprint": foot, "footprint_note": "정답 외곽 0.40 × 0.30(빈 로봇), 표본 사이 0.01 m·1° 보간, "
                         "월드 충돌 다각형 z 0~0.30 + 팔 받침 추정 원판, keepout = 마스크 칸 가운데가 외곽 안",
                         "nearest_edge_samples": dict(sorted(used.items(), key=lambda kv: -kv[1]))}
    if foot["overlap_samples"]:
        rep["fail"].append(f"정답 외곽이 월드 충돌 형상과 겹친 표본 {foot['overlap_samples']} (최소 {foot['nearest']} @ {foot['at']})")
    if foot["keepout_samples"]:
        rep["fail"].append(f"정답 외곽 안에 keepout 칸 가운데가 든 표본 {foot['keepout_samples']}")
    # 기록된 /plan 도 같은 방식으로
    plans = [json.loads(line) for line in open(run / "plans.jsonl")] if (run / "plans.jsonl").exists() else []
    pbad = []
    for pl in plans:
        if len(pl["xy"]) < 2:
            continue
        r = wh_geom.check_path([(x, y, None) for x, y in pl["xy"]], obstacles, FOOT_EMPTY, mask)
        if r["overlap_samples"] or r["keepout_samples"]:
            pbad.append({"stamp": pl["stamp"], **r})
    rep["plans"] = {"n": len(plans), "bad": pbad}
    if pbad:
        rep["fail"].append(f"/plan 외곽이 월드 형상·keepout 과 겹침 {len(pbad)}개")
    # AMCL 수렴: 시작 뒤 처음으로 σx·σy ≤ 0.03 m, σyaw ≤ 2° 가 된 sim 시각과 그 뒤로 계속 유지됐는지
    cov = _read(run / "raw_amcl.csv", ("stamp", "cov_xx", "cov_yy", "cov_aa")) if amcl else []
    cov = [c for c in cov if first_post is not None and c[0] >= first_post]   # 초기 자세 메시지(공분산 ≈ 0)는 뺌
    conv = [c for c in cov if math.sqrt(max(c[1], 0)) <= W.TOL_POS_M and math.sqrt(max(c[2], 0)) <= W.TOL_POS_M
            and math.degrees(math.sqrt(max(c[3], 0))) <= W.TOL_YAW_DEG]
    t_first = conv[0][0] if conv else None
    rep["amcl_convergence"] = {"basis": "첫 센서 posterior(초기 자세 다음, 첫 목표 뒤 첫 amcl_pose) 부터. σ = 공분산의 제곱근, 정확도(정답 비교)와 별개",
                               "first_posterior_t": first_post, "first_converged_t": t_first,
                               "since_first_posterior_s": round(t_first - first_post, 2) if conv else None,
                               "since_trial_start_s": round(t_first - events[0]["sent_t"], 2) if conv and events else None,
                               "stays_converged": bool(conv) and all(c in conv for c in cov if c[0] >= t_first),
                               "unconverged_after_first": sum(1 for c in cov if t_first is not None and c[0] >= t_first and c not in conv),
                               "stale_pre_goals": [g["node"] for g in rep["goals"]
                                                   if g["node"].startswith("PRE_") and g.get("amcl_last", {}).get("stale")]}
    # 검증 전용 안쪽 통로 2개: 둘 다 실제로 달렸어야 통과(N4 양쪽 통로)
    vx = [g for g in rep["goals"] if g["kind"] == "verify_only"]
    rep["verify_only"] = {"note": "검증 전용 경유점(운영 후보 그래프 목적지 아님)",
                          "inner_L_driven": any("inner_L" in g["corridors"] for g in vx),
                          "inner_R_driven": any("inner_R" in g["corridors"] for g in vx),
                          "legs": [{k: g[k] for k in ("node", "status", "corridors", "straight_corridors", "outer_detour")} for g in vx]}
    rep["verify_only"]["applicable"] = bool(vx)   # 검증 전용 목표가 없는 분리 run(셀 run)은 해당 없음 — N4 는 n4 run 에서 판정
    for side in ("L", "R") if vx else ():
        if not rep["verify_only"][f"inner_{side}_driven"]:
            rep["fail"].append(f"안쪽 통로 {side} 를 실제로 달리지 않음(검증 전용 경유점)")
    rep["outer_detours"] = [{k: g[k] for k in ("node", "kind", "corridors", "straight_corridors")}
                            for g in rep["goals"] if g["outer_detour"]]
    # 정답 기록 범위·빈틈(리뷰 032238): 첫 목표 보냄 ~ 마지막 정지 구간 끝을 단조·연속으로 덮었는지. 빈틈은 보간으로 메우지 않고 드러냄
    t0 = events[0]["sent_t"] if events else None
    t1 = max((ev.get("settle_end_t") or ev["end_t"]) for ev in events) if events else None
    nonmono = sum(1 for p, q in zip(truth_raw_t, truth_raw_t[1:]) if q <= p)
    win = [t for t in sorted(set(truth_raw_t)) if t0 is not None and t0 <= t <= t1]
    gaps = sorted(((q - p, p, q) for p, q in zip(win, win[1:])), reverse=True)
    gl = [g[0] for g in gaps]
    big = [g for g in gaps if g[0] > a.gap]
    span_margin = []
    for g, p, q in big[:10]:
        A = next(s_ for s_ in truth if s_[0] == p)
        B = next(s_ for s_ in truth if s_[0] == q)
        r = wh_geom.check_path([A[1:4], B[1:4]], obstacles, FOOT_EMPTY, mask)
        span_margin.append({"from_t": p, "to_t": q, "gap_s": round(g, 3), "moved_m": round(math.hypot(B[1] - A[1], B[2] - A[2]), 3),
                            "min_gap_m_if_straight": r["min_gap_m"], "nearest": r["nearest"],
                            "note": "빈틈 안은 관측 없음. 직선 가정 값은 참고일 뿐 0 침범 근거로 쓰지 않음"})
    rep["truth_coverage"] = {
        "window_sim_t": [t0, t1], "first_truth_t": truth_raw_t[0] if truth_raw_t else None,
        "last_truth_t": truth_raw_t[-1] if truth_raw_t else None,
        "covers_window": bool(win) and truth[0][0] <= t0 and truth[-1][0] >= t1,
        "non_monotonic_rows": nonmono, "samples_in_window": len(win),
        "rate_hz": round((len(win) - 1) / (win[-1] - win[0]), 2) if len(win) > 1 and win[-1] > win[0] else None,
        "gap_max_s": round(gl[0], 3) if gl else None,
        "gap_p95_s": round(sorted(gl)[int(0.95 * (len(gl) - 1))], 3) if gl else None,
        "gap_threshold_s": a.gap, "gaps_over_threshold": len(big), "worst_spans": span_margin}
    if big:
        rep["notes"] = rep.get("notes", []) + [f"정답 빈틈 {len(big)}개 > {a.gap} s: 그 구간의 외곽 0 침범은 관측으로 주장하지 않음(truth_coverage.worst_spans)"]
    # 시작 자세: 생성 기대값 · 첫 정답 · 첫 AMCL(같은 시각 정답과)
    sx, sy, syaw = a.start
    first_am = amcl[0] if amcl else None
    rep["initial"] = {"spawn_expected": [sx, sy, syaw],
                      "truth_first": list(truth[0][1:4]) if truth else None,
                      "spawn_vs_truth": _err((sx, sy, syaw), truth[0][1:4]) if truth else None,
                      "amcl_first": list(first_am) if first_am else None,
                      "amcl_first_vs_truth": _err(first_am[1:4], _interp(truth, first_am[0])[0]) if first_am and truth else None}
    rep["pre_table"] = [{"node": g["node"], "i": g["i"], "ok": g["ok"], "tf_xy_m": g.get("tf_max_xy_m"), "tf_yaw_deg": g.get("tf_max_yaw_deg"),
                         "amcl_xy_m": g.get("amcl_last", {}).get("xy_m"), "amcl_yaw_deg": g.get("amcl_last", {}).get("yaw_deg"),
                         "amcl_stale": g.get("amcl_last", {}).get("stale"), "odom_still": g.get("odom_still", {}).get("still"),
                         "after_first_posterior": g.get("after_first_posterior"),
                         "still_s": g.get("odom_still", {}).get("still_s"),
                         "nomotion_confirmed": g.get("nomotion", {}).get("confirmed"), "coast": g.get("post_success_coast"),
                         "arrive_xy_m": g.get("arrive_vs_target", {}).get("xy_m"), "arrive_yaw_deg": g.get("arrive_vs_target", {}).get("yaw_deg"),
                         "arrive_within_D": g.get("arrive_vs_target", {}).get("within_D_5cm_5deg")}
                        for g in rep["goals"] if g["node"].startswith("PRE_")]
    rep["result"] = "OK" if not rep["fail"] else "FAIL"
    (run / "analyse.json").write_text(json.dumps(rep, ensure_ascii=False, indent=1))   # 모든 지표 계산 뒤에 씀
    for g in rep["goals"]:
        print(f"  {g['lap']} {g['i']:2} {g['node']:14} {g['kind'][:6]:6} {'>'.join(g['corridors']):30} {g['status']:10} TF {g.get('tf_max_xy_m')} m {g.get('tf_max_yaw_deg')}°  "
              f"AMCL {g.get('amcl_last', {}).get('xy_m')} m {g.get('amcl_last', {}).get('yaw_deg')}°  "
              f"도착−목표 {g.get('arrive_vs_target', {}).get('xy_m')} m  {'OK' if g['ok'] else 'FAIL'}")
    print(f"검증 전용: 안쪽 통로 L {rep['verify_only']['inner_L_driven']} R {rep['verify_only']['inner_R_driven']}; "
          f"바깥 우회 {len(rep['outer_detours'])}건")
    print(f"궤적: 그래프 이탈 최대 {rep['trajectory']['graph_dev_max_m']} m(95% {rep['trajectory']['graph_dev_p95_m']}), "
          f"외곽 최소 {foot['min_gap_m']} m ({foot['nearest']}), 겹침 {foot['overlap_samples']}, keepout {foot['keepout_samples']}; "
          f"/plan {len(plans)}개 중 문제 {len(pbad)}; AMCL 수렴 {rep['amcl_convergence']['since_trial_start_s']} s "
          f"유지 {rep['amcl_convergence']['stays_converged']}, stale PRE {rep['amcl_convergence']['stale_pre_goals']}")
    tc = rep["truth_coverage"]
    print(f"정답 기록: {tc['rate_hz']} Hz, 빈틈 최대 {tc['gap_max_s']} s (95% {tc['gap_p95_s']}), >{a.gap} s {tc['gaps_over_threshold']}개, "
          f"비단조 {tc['non_monotonic_rows']}, 창 덮음 {tc['covers_window']}; 시작 생성−정답 {rep['initial']['spawn_vs_truth']}, "
          f"첫 AMCL−정답 {rep['initial']['amcl_first_vs_truth']}")
    for f in rep["fail"]:
        print("FAIL", f)
    print("RESULT", "OK" if not rep["fail"] else f"FAIL {len(rep['fail'])}")
    return 0 if not rep["fail"] else 1


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("trial")
    p.add_argument("--out", required=True)
    p.add_argument("--ns", default="amr1")
    p.add_argument("--robot-model", default="amr1")
    p.add_argument("--world-name", default="sort_cell")
    p.add_argument("--truth-topic", default="dynamic_pose/info")
    p.add_argument("--tour", default="full", choices=sorted(W.TOURS), help="분리 시험 경로")
    p.add_argument("--reverse-backup", action="store_true", help="그래프 reverse edge 는 BackUp action 으로")
    p.add_argument("--backup-speed", type=float, default=0.1)
    p.add_argument("--nomotion", action="store_true", help="PRE 도착 뒤 멈추면 /<ns>/request_nomotion_update 를 부르고 고정 창 계측")
    p.add_argument("--settle", type=float, default=3.0, help="도착 뒤 정지 구간(벽시계 s)")
    p.add_argument("--laps", type=int, default=1)
    p.add_argument("--timeout", type=float, default=180.0)
    p.add_argument("--wait", type=float, default=60.0)
    p.add_argument("--no-precise", dest="precise", action="store_false", help="접근점도 기본 BT")
    p.add_argument("--stop-on-fail", action="store_true")
    p.add_argument("--no-verify", dest="verify", action="store_false", help="검증 전용 안쪽 통로 경유점 빼기")
    p = sub.add_parser("analyse")
    p.add_argument("--run", required=True)
    p.add_argument("--mask", default="")
    p.add_argument("--gap", type=float, default=0.10, help="정답 빈틈 진단 기준 s(0.25 m/s 에서 한 칸)")
    p.add_argument("--start", type=float, nargs=3, default=(-6.225, 2.80, 1.5708), help="생성(=AMCL 초기) 자세")
    p.add_argument("--stride", type=int, default=1, help="정답 표본 건너뛰기(외곽 계산)")
    a = ap.parse_args(argv)
    return {"trial": cmd_trial, "analyse": cmd_analyse}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
