#!/usr/bin/env python3
"""지도 .yaml 을 격리된 nav2 map_server 로 N 번 다시 읽어 매번 같은 지도가 나오는지 확인 (D QA, 2026-12-08).

자기만 띄운 map_server 하나(전용 ROS_DOMAIN_ID, LOCALHOST 탐색, 고유 노드 이름)에 load_map 을 N 번 부르고, 매번 /<노드>/map 을
한 번 받아 크기·해상도·원점·칸 값 해시를 비교. 끝나면 자기가 띄운 프로세스 묶음만 끔. 다른 시뮬레이터·노드는 건드리지 않음.
지도 파일은 읽기만 함.

    source /opt/ros/jazzy/setup.bash
    python3 evaluation/logistics/map_coords/warehouse_slam_v1/qa/reload_test.py --map <지도>.yaml [--n 3] [--domain-id 97] [--json r.json]
"""
import argparse
import hashlib
import json
import os
import signal
import subprocess
import sys
import time


def busy(domain):
    """같은 ROS_DOMAIN_ID 를 쓰는 다른 프로세스가 있으면 그 pid 목록."""
    pids = []
    for p in os.listdir("/proc"):
        if not p.isdigit() or int(p) == os.getpid():
            continue
        try:
            env = open(f"/proc/{p}/environ", "rb").read().split(b"\0")
        except OSError:
            continue
        if f"ROS_DOMAIN_ID={domain}".encode() in env:
            pids.append(int(p))
    return pids


def expected_from_files(yml):
    """YAML·PGM 에서 map_server 가 내야 할 값(크기·해상도·원점·trinary 칸 값 해시)을 직접 계산."""
    import numpy as np
    import yaml
    y = yaml.safe_load(open(yml))
    pgm = os.path.join(os.path.dirname(yml), y["image"])
    d = open(pgm, "rb").read()
    toks, i = [], 0
    while len(toks) < 4:
        while d[i:i + 1].isspace():
            i += 1
        if d[i:i + 1] == b"#":
            i = d.index(b"\n", i) + 1
            continue
        j = i
        while not d[j:j + 1].isspace():
            j += 1
        toks.append(d[i:j])
        i = j
    if toks[0] != b"P5" or int(toks[3]) != 255:
        raise SystemExit(f"멈춤: {pgm} 는 8비트 P5 가 아님")
    w, h = int(toks[1]), int(toks[2])
    img = np.frombuffer(d[i + 1:i + 1 + w * h], np.uint8).reshape(h, w)
    if y.get("mode", "trinary") != "trinary" or int(y.get("negate", 0)) != 0:
        raise SystemExit("멈춤: trinary·negate 0 지도만 지원")
    occ = (255 - img.astype(float)) / 255.0
    val = np.full(img.shape, -1, np.int8)
    val[occ > float(y["occupied_thresh"])] = 100
    val[occ < float(y["free_thresh"])] = 0
    data = val[::-1].reshape(-1)            # OccupancyGrid 0행 = 아래
    return {"width": w, "height": h, "resolution": round(float(y["resolution"]), 6),
            "origin": [round(float(y["origin"][0]), 6), round(float(y["origin"][1]), 6)],
            "sha256": hashlib.sha256(bytes((int(v) & 0xFF) for v in data)).hexdigest()[:16],
            "occ": int((data == 100).sum()), "free": int((data == 0).sum()), "unknown": int((data == -1).sum())}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--map", required=True)
    ap.add_argument("--n", type=int, default=3)
    ap.add_argument("--domain-id", type=int, default=97)
    ap.add_argument("--json")
    a = ap.parse_args()
    yml = os.path.abspath(a.map)
    others = busy(a.domain_id)
    if others:
        print(f"멈춤: ROS_DOMAIN_ID {a.domain_id} 를 이미 쓰는 프로세스 {others}")
        return 3
    env = dict(os.environ, ROS_DOMAIN_ID=str(a.domain_id), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
    node = f"qa_reload_map_{os.getpid()}"

    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from nav_msgs.msg import OccupancyGrid
    from nav2_msgs.srv import LoadMap
    from lifecycle_msgs.srv import ChangeState
    from lifecycle_msgs.msg import Transition

    srv = subprocess.Popen(["ros2", "run", "nav2_map_server", "map_server", "--ros-args", "-r", f"__node:={node}",
                            "-p", f"yaml_filename:={yml}", "-p", "frame_id:=map", "-p", "topic_name:=map"],
                           env=env, start_new_session=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    os.environ.update(ROS_DOMAIN_ID=str(a.domain_id), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
    res = {"map": a.map, "node": node, "domain_id": a.domain_id, "loads": [], "expected_from_files": expected_from_files(yml)}
    try:
        rclpy.init()
        n = rclpy.create_node(f"{node}_client")
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        got = []
        n.create_subscription(OccupancyGrid, "/map",lambda m: got.append(m), qos)

        def call(cli, req, t=20.0):
            if not cli.wait_for_service(timeout_sec=t):
                raise RuntimeError(f"서비스 {cli.srv_name} 없음")
            f = cli.call_async(req)
            rclpy.spin_until_future_complete(n, f, timeout_sec=t)
            if not f.done():
                raise RuntimeError(f"{cli.srv_name} 응답 없음")
            return f.result()

        cs = n.create_client(ChangeState, f"/{node}/change_state")
        for tid in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            if not call(cs, ChangeState.Request(transition=Transition(id=tid))).success:
                raise RuntimeError(f"lifecycle {tid} 실패")
        lm = n.create_client(LoadMap, f"/{node}/load_map")

        def wait_map(t=10.0):
            t0 = time.time()
            while not got and time.time() - t0 < t:
                rclpy.spin_once(n, timeout_sec=0.2)
            return got[-1] if got else None

        first = wait_map()
        for i in range(a.n):
            got.clear()
            r = call(lm, LoadMap.Request(map_url=yml))
            m = wait_map()
            row = {"i": i + 1, "result": int(r.result)}
            if m is not None:
                data = bytes((v & 0xFF) for v in m.data)
                row.update(width=m.info.width, height=m.info.height, resolution=round(m.info.resolution, 6),
                           origin=[round(m.info.origin.position.x, 6), round(m.info.origin.position.y, 6)],
                           frame=m.header.frame_id, sha256=hashlib.sha256(data).hexdigest()[:16],
                           occ=sum(1 for v in m.data if v == 100), free=sum(1 for v in m.data if v == 0),
                           unknown=sum(1 for v in m.data if v == -1))
            res["loads"].append(row)
            print(row, flush=True)
        keys = ("width", "height", "resolution", "origin", "sha256", "occ", "free", "unknown")
        L = res["loads"]
        exp = res["expected_from_files"]
        res["initial_sha256"] = (hashlib.sha256(bytes((v & 0xFF) for v in first.data)).hexdigest()[:16] if first else None)
        for x in L:
            x["equals_files"] = all(x.get(k) == exp[k] for k in keys)
        res["loads_ok"] = sum(1 for x in L if x["result"] == 0 and x["equals_files"])
        res["ok"] = bool(len(L) == a.n and res["loads_ok"] == a.n and res["initial_sha256"] == exp["sha256"])
        n.destroy_node()
        rclpy.shutdown()
    except Exception as e:  # noqa: BLE001
        res["ok"] = False
        res["error"] = str(e)
        print("오류:", e)
    finally:
        try:
            os.killpg(srv.pid, signal.SIGINT)
            srv.wait(timeout=10)
        except Exception:  # noqa: BLE001
            try:
                os.killpg(srv.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
    time.sleep(1.0)
    res["left_over_same_domain"] = busy(a.domain_id)
    res["left_over_node_procs"] = [int(l.split()[0]) for l in subprocess.run(["ps", "-eo", "pid,args"], capture_output=True, text=True).stdout.splitlines()
                                   if node in l and "ps -eo" not in l]
    res["ok"] = bool(res.get("ok") and not res["left_over_same_domain"] and not res["left_over_node_procs"])
    if a.json:
        open(a.json, "w").write(json.dumps(res, ensure_ascii=False, indent=1))
    print("파일 기대값", res["expected_from_files"])
    print(f"RELOAD {'OK' if res['ok'] else 'NG'} ({res.get('loads_ok', 0)}/{a.n} 파일과 같음, 남은 프로세스 도메인 {res['left_over_same_domain']} 노드 {res['left_over_node_procs']})")
    return 0 if res["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
