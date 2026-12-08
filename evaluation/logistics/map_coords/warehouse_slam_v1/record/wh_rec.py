#!/usr/bin/env python3
"""warehouse_slam_v1 1단계: 창고 매핑용 센서 기록(스캔 + odom + Gazebo 정답) — SLAM 없음, 지도 없음 (D, 2026-12-08).

한 회차 = 깨끗한 새 gz 서버 하나:
  sim_sort_cell.launch.py gui:=false (UR5e·제어기, 매핑 월드 world/sort_warehouse_racks_v1rec.sdf)
  → amr_spawn start_world:=false 감싼 launch 로 amr1 을 라이다 0.06 m 사본(robot/amr_lowdeck_lidar06)으로 (-2.975, 1.0, 0)에
  → RTF·스캔 world_pose z 기록 → scripts/d_map_odom_grid._recorder 로 rec.npz → d_map_warehouse.drive(경로 route.py)
  → 끝나면 자기가 띄운 프로세스 묶음만 끔(같은 GZ_PARTITION + 같은 도메인이 둘 다 맞는 남은 것만 추가 정리).
저장소 A 모델·launch·스크립트는 고치지 않음(감싼 launch 는 출력 폴더에 씀).

    bash evaluation/logistics/map_coords/warehouse_slam_v1/record/run.sh preflight      # 짧은 경로, 벨트 면 보이는지
    bash evaluation/logistics/map_coords/warehouse_slam_v1/record/run.sh record --label rec1
    bash evaluation/logistics/map_coords/warehouse_slam_v1/record/run.sh record --label rec2
큰 출력(rec.npz·launch 로그·ROS 로그)은 outputs/warehouse_slam_v1/record/<label>/ (Git 제외).
"""
import argparse
import importlib.util
import json
import math
import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[4]
OUT = ROOT / "outputs" / "warehouse_slam_v1" / "record"
WORLD = HERE / "world" / "sort_warehouse_racks_v1rec.sdf"
ROBOT_SDF = HERE / "robot" / "amr_lowdeck_lidar06" / "model.sdf"
LIDAR_Z = 0.06
PARTITION = "wh_slam_v1_rec"
DEFAULT_DOMAIN = 89
sys.path.insert(0, str(HERE))
import route as R  # noqa: E402

# preflight: 벨트 긴 면(x 0.42)과 상류 끝(y≈−3.0)을 서로 다른 자리에서 +x 쪽으로 봄
PRE_ROUTE = [("go", R.XF, 1.0, "F_L"), ("face", 0.0), ("spin",), ("go", R.XF, -1.0, "F_R"), ("face", 0.0),
             ("go", R.XF, -3.30, "F_WR"), ("go", R.XF, -3.75, "E_R"), ("face", 0.0), ("spin",),
             ("go", R.XF, -1.0, "F_R"), ("go", R.XF, 1.0, "F_L"), ("go", *R.START[:2], "START"), ("face", 0.0)]


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def grid_mod():
    G = load("d_map_odom_grid", ROOT / "scripts" / "d_map_odom_grid.py")
    G.dm.START = R.START          # 기록기 rec.npz start, drive 의 odom→world 기준
    return G


def procs_with(partition=None, domain=None):
    found = []
    for d in Path("/proc").iterdir():
        if not d.name.isdigit() or int(d.name) == os.getpid():
            continue
        try:
            env = (d / "environ").read_bytes().split(b"\0")
        except OSError:
            continue
        ok = True
        if partition is not None:
            ok &= f"GZ_PARTITION={partition}".encode() in env
        if domain is not None:
            ok &= f"ROS_DOMAIN_ID={domain}".encode() in env
        if ok:
            found.append(int(d.name))
    return found


OBSERVER = re.compile(r"ros2cli\.daemon|rviz2|^(sleep|bash|sh|timeout)\b")


def is_observer(pid):
    try:
        cmd = Path(f"/proc/{pid}/cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace")
    except OSError:
        return True
    return bool(OBSERVER.search(cmd))


def run(args):
    domain = str(args.domain_id)
    busy = procs_with(partition=PARTITION) + [p for p in procs_with(domain=domain) if not is_observer(p)]
    if busy:
        print(f"멈춤: {PARTITION}/도메인 {domain} 을 쓰는 프로세스 {busy[:10]} 가 있음", flush=True)
        return 7
    if subprocess.run([sys.executable, str(HERE / "make_world.py"), "--verify"]).returncode != 0:
        return 8
    label = args.label or args.mode
    att = OUT / label
    if att.exists() and any(att.iterdir()):
        if not args.force:
            print(f"멈춤: {att} 가 이미 있음(--force 면 지우지 않고 옆으로 옮김)", flush=True)
            return 5
        moved = att.with_name(f"{label}.replaced_{time.strftime('%Y%m%d_%H%M%S')}")
        att.rename(moved)          # 옛 rec.npz 가 새 회차 결과로 읽히지 않게, 삭제 대신 이동
        print(f"--force: 앞 출력 {att} → {moved}", flush=True)
    logs = att / "logs"
    for d in (logs, att / "tmp", att / "ros_log", att / "rec"):
        d.mkdir(parents=True, exist_ok=True)
    G = grid_mod()
    wrapper = att / "spawn_wrapper.launch.py"
    wrapper.write_text(G.spawn_wrapper_text(ROBOT_SDF, LIDAR_Z), encoding="utf-8")
    env = dict(os.environ)
    env.update({"ROS_DOMAIN_ID": domain, "GZ_PARTITION": PARTITION, "TMPDIR": str(att / "tmp"),
                "ROS_LOG_DIR": str(att / "ros_log"), "RCUTILS_LOGGING_BUFFERED_STREAM": "0", "PYTHONUNBUFFERED": "1",
                "GZ_SIM_RESOURCE_PATH": os.pathsep.join([str(R.PREVIEW_MODELS), str(ROBOT_SDF.parent.parent)]),
                "WH_V1_MODE": args.mode})
    meta = {"label": label, "mode": args.mode, "domain": domain, "partition": PARTITION, "world": str(WORLD),
            "robot_sdf": str(ROBOT_SDF), "lidar_z": LIDAR_Z, "start": R.START, "t_start": time.strftime("%F %T")}
    print(f"{label}: ROS_DOMAIN_ID={domain} GZ_PARTITION={PARTITION} 출력 {att}", flush=True)
    procs = []

    def save_meta():
        (att / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=1))

    def start(name, cmd):
        f = open(logs / f"{name}.log", "w")
        p = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, env=env, start_new_session=True, cwd=ROOT)
        procs.append((name, p, f))
        print(f"started {name} pid {p.pid}", flush=True)
        return p

    def call(cmd, timeout_s, log_name=None, mode="a"):
        f = open(logs / log_name, mode) if log_name else subprocess.DEVNULL
        p = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, env=env, cwd=ROOT, start_new_session=True)
        try:
            return p.wait(timeout=timeout_s)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
            p.wait()
            return None
        finally:
            if log_name:
                f.close()

    def rtf(tag):
        call(["gz", "topic", "-e", "-t", "/world/sort_cell/stats", "-n", "5"], 30, f"rtf_{tag}.txt", "w")
        v = [float(x) for x in re.findall(r"real_time_factor: ([\d.]+)", (logs / f"rtf_{tag}.txt").read_text(errors="replace"))]
        print(f"RTF {tag}: {v}", flush=True)
        return v

    try:
        start("sim", ["ros2", "launch", str(ROOT / "scripts" / "sim_sort_cell.launch.py"), "gui:=false", f"world:={WORLD}"])
        t0, arm_ok = time.monotonic(), False
        while time.monotonic() - t0 < 120:
            time.sleep(5.0)
            call(["ros2", "control", "list_controllers", "-c", "/controller_manager"], 20, "controllers.txt", "w")
            txt = (logs / "controllers.txt").read_text(errors="replace")
            if re.search(r"joint_trajectory_controller.*active", txt) and re.search(r"gripper_controller.*active", txt):
                arm_ok = True
                break
        meta["arm_active_s"] = round(time.monotonic() - t0)
        print(f"UR5e 제어기 active={arm_ok} ({meta['arm_active_s']} s)", flush=True)
        if not arm_ok:
            return 3
        start("spawn", ["ros2", "launch", str(wrapper), "start_world:=false", "world_name:=sort_cell",
                        f"x:={R.START[0]}", f"y:={R.START[1]}", f"yaw:={R.START[2]}"])
        time.sleep(args.wait_s)
        meta["rtf_before"] = rtf("before")
        swz, txt = G.scan_world_z(env)
        (logs / "scan_pose.txt").write_text(f"lidar_z(사본) {LIDAR_Z}\nscan world_pose z {swz}\n{txt}\n")
        meta["scan_world_z"] = swz
        print(f"라이다: 사본 z {LIDAR_Z} / Gazebo 스캔 world_pose z {swz}", flush=True)
        save_meta()
        if swz is None or abs(swz - LIDAR_Z) > 0.005:
            print("멈춤: 실제 스캔 높이가 0.06 m 가 아님", flush=True)
            return 6
        rec = att / "rec" / "rec.npz"
        recp = start("recorder", [sys.executable, str(Path(__file__).resolve()), "_rec", str(rec), repr(swz)])
        time.sleep(3.0)
        t_drive = time.monotonic()
        rc = call([sys.executable, str(Path(__file__).resolve()), "_drive", args.mode], args.drive_timeout_s,
                  "drive.log", "w")
        meta["drive_rc"], meta["drive_wall_s"] = rc, round(time.monotonic() - t_drive, 1)
        print(f"drive rc={rc} wall {meta['drive_wall_s']} s", flush=True)
        os.killpg(recp.pid, signal.SIGINT)
        try:
            recp.wait(timeout=90)
        except subprocess.TimeoutExpired:
            print("recorder 가 90 s 안에 끝나지 않음", flush=True)
        meta["rtf_after"] = rtf("after")
        m = re.search(r"sim_s=([\d.]+) wall_s=([\d.]+) rtf=([\d.]+)", (logs / "drive.log").read_text(errors="replace"))
        if m:
            meta["drive_sim_s"], meta["drive_wall_s_inner"], meta["drive_rtf"] = map(float, m.groups())
        t0_wall = time.mktime(time.strptime(meta["t_start"], "%Y-%m-%d %H:%M:%S"))
        fresh = rec.exists() and rec.stat().st_mtime >= t0_wall
        meta["rec"] = str(rec) if fresh else None      # 이 회차에 새로 쓴 기록만
        meta["t_end"] = time.strftime("%F %T")
        save_meta()
        return 0 if rc == 0 and fresh else 1
    finally:
        for name, p, f in reversed(procs):
            try:
                os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        time.sleep(8.0)
        for name, p, f in reversed(procs):
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            f.close()
        left = procs_with(partition=PARTITION, domain=domain)
        for pid in left:
            try:
                os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        time.sleep(2.0)
        meta["cleanup_left"] = left
        meta["after_cleanup"] = procs_with(partition=PARTITION)
        save_meta()
        print(f"정리: 남은 것 {left or '없음'}, 뒤 확인 {meta['after_cleanup'] or '없음'}", flush=True)


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "_rec":
        G = grid_mod()
        return G._recorder(sys.argv[2], world_name="sort_cell", lidar_z=LIDAR_Z, scan_world_z=float(sys.argv[3]))
    if len(sys.argv) > 1 and sys.argv[1] == "_drive":
        G = grid_mod()
        G.dm.ROUTE = PRE_ROUTE if sys.argv[2] == "preflight" else R.ROUTE
        return G.dm.drive(v_max=0.25)
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["preflight", "record"])
    ap.add_argument("--label")
    ap.add_argument("--domain-id", type=int, default=DEFAULT_DOMAIN)
    ap.add_argument("--wait-s", type=float, default=20.0)
    ap.add_argument("--drive-timeout-s", type=float, default=1800.0)
    ap.add_argument("--force", action="store_true")
    a = ap.parse_args()
    return run(a)


if __name__ == "__main__":
    sys.exit(main())
