#!/usr/bin/env python3
"""창고 월드 첫 매핑 (지도·좌표 기능 담당자 D, 2026-12-02). 설계: docs/design/D담당_지도_좌표_상세설계.md §5.2~§5.4.

한 번에 하는 일 (`run`):
  1. scripts/amr_spawn.launch.py 로 월드(헤드리스)와 이동 로봇 amr1 을 매핑 시작 자세에 띄움
  2. slam_toolbox 비동기 매핑을 amr1 이름공간에서 띄우고 lifecycle configure·activate (config/logistics/slam_toolbox_mapping.yaml)
  3. 통로 node 를 따라 한 바퀴 돌고(셀 진입로 PRE_CELL_1·PRE_CELL_2 쪽 포함) 시작점으로 돌아옴 (odom 기준 주행)
  4. map_saver_cli 로 점유 지도 저장, .yaml origin 에 시작 자세 (x0, y0) 를 더해 map 숫자 = world 숫자 (§5.3)
  5. 띄운 프로세스를 모두 끝냄

    source /opt/ros/jazzy/setup.bash
    python3 scripts/d_map_warehouse.py run --out config/logistics/map/sort_warehouse_v0 --log-dir <작업 폴더>
    # 월드 파일을 바꿔 쓸 때 (예: 이름을 고친 작업 사본)
    python3 scripts/d_map_warehouse.py run --world <사본.sdf> --out ... --log-dir ...
    # 주행만 (월드·로봇·slam 이 이미 떠 있을 때)
    python3 scripts/d_map_warehouse.py drive

자세 그래프(.posegraph·.data)는 저장하지 않습니다(§5.2, 넘기는 것은 점유 지도뿐).
"""
import argparse
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
START = (-1.30, 0.00, 0.0)  # config/logistics/layout.yaml mapping_start_pose

# 주행 경로 (world 좌표). ("go", x, y) 직진(먼저 제자리에서 그 방향으로 돎), ("spin",) 제자리 한 바퀴,
# ("face", yaw) 그 방향으로 돎, ("back", x, y) 뒤로 직진.
ROUTE = [
    ("spin",),
    ("go", -1.30, -1.30), ("spin",),                      # AISLE_SW
    ("go", 0.19, -1.30), ("face", math.pi / 2),           # AISLE_S0, CELL_1 쪽을 봄
    ("go", 0.19, -1.15), ("back", 0.19, -1.30), ("spin",),  # PRE_CELL_1 까지 들어갔다 나옴
    ("go", -1.30, -1.30),
    ("go", -1.30, 1.30), ("spin",),                       # 서쪽 통로 → AISLE_NW
    ("go", 0.19, 1.30), ("face", -math.pi / 2),           # AISLE_N0, CELL_2 쪽을 봄
    ("go", 0.19, 1.15), ("back", 0.19, 1.30), ("spin",),  # PRE_CELL_2
    ("go", -1.30, 1.30),
    ("go", -1.30, 0.00), ("spin",), ("face", 0.0),        # 시작점으로 돌아와 고리를 닫음
]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def drive(ns="amr1", v_max=0.25, w_max=0.6):
    """odom 을 보며 ROUTE 를 따라 cmd_vel(TwistStamped)을 냄. odom 원점 = 생성 자세(START)로 봄."""
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.parameter import Parameter

    rclpy.init()
    node = Node("d_map_driver", parameter_overrides=[Parameter("use_sim_time", value=True)])
    pub = node.create_publisher(TwistStamped, f"/{ns}/cmd_vel", 10)
    st = {"pose": None}

    def on_odom(m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        # odom → world: 생성 yaw 가 0 이므로 평행 이동만
        st["pose"] = (m.pose.pose.position.x + START[0], m.pose.pose.position.y + START[1], yaw + START[2])

    node.create_subscription(Odometry, f"/{ns}/odom", on_odom, 10)

    def send(v, w):
        t = TwistStamped()
        t.header.stamp = node.get_clock().now().to_msg()
        t.header.frame_id = "base_link"
        t.twist.linear.x, t.twist.angular.z = v, w
        pub.publish(t)

    def spin_until(cond, timeout_s=120.0):
        t0 = time.monotonic()
        while rclpy.ok() and time.monotonic() - t0 < timeout_s:
            rclpy.spin_once(node, timeout_sec=0.05)
            if st["pose"] is not None and cond():
                return True
        return False

    def turn_to(yaw_goal):
        def step():
            e = wrap(yaw_goal - st["pose"][2])
            if abs(e) < 0.02:
                send(0.0, 0.0)
                return True
            send(0.0, max(-w_max, min(w_max, 1.5 * e)) if abs(e) > 0.15 else math.copysign(0.15, e))
            return False
        return spin_until(step)

    def line_to(x, y, reverse=False):
        def step():
            px, py, pyaw = st["pose"]
            dx, dy = x - px, y - py
            d = math.hypot(dx, dy)
            if d < 0.02:
                send(0.0, 0.0)
                return True
            head = math.atan2(dy, dx) + (math.pi if reverse else 0.0)
            e = wrap(head - pyaw)
            v = min(v_max, 0.6 * d + 0.03) * (-1.0 if reverse else 1.0)
            send(v if abs(e) < 0.3 else 0.0, max(-w_max, min(w_max, 2.0 * e)))
            return False
        px, py, _ = st["pose"]
        head = math.atan2(y - py, x - px) + (math.pi if reverse else 0.0)
        return turn_to(head) and spin_until(step)

    def full_spin():
        start_yaw = st["pose"][2]
        acc, last = 0.0, start_yaw

        def step():
            nonlocal acc, last
            y = st["pose"][2]
            acc += wrap(y - last)
            last = y
            if acc >= 2 * math.pi:
                send(0.0, 0.0)
                return True
            send(0.0, 0.5)
            return False
        return spin_until(step, timeout_s=180.0)

    spin_until(lambda: True, timeout_s=30.0)
    if st["pose"] is None:
        print("odom 을 받지 못함", flush=True)
        return 2
    t_sim0 = node.get_clock().now().nanoseconds
    t_wall0 = time.monotonic()
    ok = True
    for step in ROUTE:
        if step[0] == "spin":
            r = full_spin()
        elif step[0] == "face":
            r = turn_to(step[1])
        else:
            r = line_to(step[1], step[2], reverse=(step[0] == "back"))
        p = st["pose"]
        print(f"step {step} -> {'ok' if r else 'TIMEOUT'} pose=({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f})", flush=True)
        ok &= r
    send(0.0, 0.0)
    sim_s = (node.get_clock().now().nanoseconds - t_sim0) / 1e9
    wall_s = time.monotonic() - t_wall0
    print(f"drive done ok={ok} sim_s={sim_s:.1f} wall_s={wall_s:.1f} rtf={sim_s / wall_s:.3f}", flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


def shift_origin(yaml_path: Path, dx: float, dy: float):
    """map_saver .yaml 의 origin 에 (dx, dy) 를 더함 (§5.3 2번). 바꾸기 전·후 origin 을 돌려줌."""
    lines = yaml_path.read_text().splitlines()
    before = after = None
    for i, line in enumerate(lines):
        if line.startswith("origin:"):
            vals = [float(v) for v in line.split("[", 1)[1].split("]", 1)[0].split(",")]
            before = list(vals)
            vals[0] = round(vals[0] + dx, 6)
            vals[1] = round(vals[1] + dy, 6)
            after = vals
            lines[i] = f"origin: [{vals[0]}, {vals[1]}, {vals[2]}]"
    yaml_path.write_text("\n".join(lines) + "\n")
    return before, after


def run(args):
    log_dir = Path(args.log_dir).resolve()
    log_dir.mkdir(parents=True, exist_ok=True)
    out = Path(args.out).resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ)
    env["RCUTILS_LOGGING_BUFFERED_STREAM"] = "0"  # 로그를 바로 파일로 (고리 닫힘 근거)
    env["PYTHONUNBUFFERED"] = "1"
    procs = []

    def start(name, cmd):
        f = open(log_dir / f"{name}.log", "w")
        p = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, env=env, start_new_session=True, cwd=ROOT)
        procs.append((name, p, f))
        print(f"started {name}: {' '.join(cmd)}", flush=True)
        return p

    def call(name, cmd, timeout_s, log_name=None):
        """명령 하나를 끝날 때까지 돌림. 시간을 넘기면 프로세스 묶음을 끝내고 실패(None)를 돌려줌."""
        f = open(log_dir / log_name, "w") if log_name else None
        try:
            p = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT if f else None, env=env, cwd=ROOT,
                                 start_new_session=True)
            try:
                return p.wait(timeout=timeout_s)
            except subprocess.TimeoutExpired:
                print(f"{name}: {timeout_s:.0f} s 안에 끝나지 않아 멈춤", flush=True)
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                p.wait()
                return None
        finally:
            if f:
                f.close()

    try:
        start("spawn", ["ros2", "launch", str(ROOT / "scripts" / "amr_spawn.launch.py"),
                        f"world:={Path(args.world).resolve()}", f"world_name:={args.world_name}",
                        f"x:={START[0]}", f"y:={START[1]}", f"yaw:={START[2]}"])
        time.sleep(args.wait_s)
        start("slam", ["stdbuf", "-oL", "-eL", "ros2", "run", "slam_toolbox", "async_slam_toolbox_node", "--ros-args",
                       "-r", "__ns:=/amr1", "-r", "/tf:=/amr1/tf", "-r", "/tf_static:=/amr1/tf_static",
                       "--params-file", str(ROOT / "config" / "logistics" / "slam_toolbox_mapping.yaml"),
                       "-p", "use_sim_time:=true"])
        time.sleep(5.0)
        for tr in ("configure", "activate"):  # slam_toolbox 2.8 은 lifecycle 노드
            rc_tr = call(f"slam lifecycle {tr}", ["ros2", "lifecycle", "set", "/amr1/slam_toolbox", tr], 30.0)
            print(f"slam lifecycle {tr} rc={rc_tr}", flush=True)
            if rc_tr != 0:
                print(f"slam_toolbox {tr} 실패(rc={rc_tr}): 주행 전에 멈춤. {log_dir / 'slam.log'} 확인", flush=True)
                return 3
        time.sleep(5.0)
        rc = call("drive", [sys.executable, __file__, "drive"], args.drive_timeout_s, "drive.log")
        print(f"drive rc={rc}", flush=True)
        time.sleep(args.settle_s)  # 마지막 지도 갱신을 기다림
        rc_save = call("map_saver", ["ros2", "run", "nav2_map_server", "map_saver_cli", "-t", "/amr1/map",
                                     "-f", str(out), "--fmt", "pgm", "--ros-args", "-p", "use_sim_time:=true",
                                     "-p", "map_subscribe_transient_local:=true", "-p", "save_map_timeout:=10.0"],
                       60.0, "map_saver.log")
        print(f"map_saver rc={rc_save}", flush=True)
        y = out.with_suffix(".yaml")
        if rc_save != 0 or not y.exists():
            print(f"경고: 지도를 저장하지 못해(rc={rc_save}) origin 을 옮기지 않았음. {y} 는 map = world 로 맞춰지지 않음",
                  flush=True)
            return 4
        before, after = shift_origin(y, START[0], START[1])
        print(f"origin before={before} after={after}", flush=True)
        return 0 if rc == 0 else 1
    finally:
        for name, p, f in reversed(procs):
            try:
                os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        time.sleep(5.0)
        for name, p, f in reversed(procs):
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            f.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("--world", default=str(ROOT / "simulation" / "worlds" / "sort_warehouse.sdf"))
    r.add_argument("--world-name", default="sort_warehouse")
    r.add_argument("--out", default=str(ROOT / "config" / "logistics" / "map" / "sort_warehouse_v0"))
    r.add_argument("--log-dir", required=True)
    r.add_argument("--wait-s", type=float, default=15.0, help="월드·로봇이 뜰 때까지 기다림")
    r.add_argument("--settle-s", type=float, default=6.0)
    r.add_argument("--drive-timeout-s", type=float, default=1800.0, help="주행 전체 시간 상한(벽시계)")
    sub.add_parser("drive")
    a = ap.parse_args()
    sys.exit(run(a) if a.cmd == "run" else drive())


if __name__ == "__main__":
    main()
