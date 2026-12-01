"""Gazebo part supply for managed moving-belt sort runs."""
from gz.msgs10.double_pb2 import Double
import math
import random
import logging
from pathlib import Path
import subprocess
import time
from uuid import uuid4

from threading import Lock

from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V



X, Y = 0.55, -0.55
# Model, spawn height in metres.
FEED_SEQUENCE = (
    ("bolt_m3x20", 0.108),
    ("bolt_m6x40", 0.108),
    ("nut_m6", 0.1005),
)

# World-space bin centers and interior half-extents. Bolt bins are rotated 90°
# in sort_cell.sdf, so their X/Y half-extents are swapped from the model frame.
BIN_REGIONS = (
    ((0.55, 0.70), (0.075, 0.055), 1.0),   # orange bin_nut
    ((0.72, -0.05), (0.055, 0.075), 2.0), # blue bin_bolt_a
    ((0.72, 0.17), (0.055, 0.075), 2.0),  # green bin_bolt_b
)
NUT_MODEL = "nut_m6"
NUT_BIN_REGION = BIN_REGIONS[0]    # 주황 상자: 여기서 확인한 너트를 셈(#515, 설계 §9.3 후보 ①)
BIN_FLOOR_Z = 0.003
BIN_TOP_Z = 0.075
SPAWN_ATTEMPTS = 3       # #503 P6 (A decision): failed creates of one part before it is skipped
SPAWN_RETRY_S = 1.0      # wall wait before the next attempt of a failed create
LOG = logging.getLogger(__name__)


def gz(*args):
    result = subprocess.run(["gz", *args], capture_output=True, text=True,
                            timeout=10, check=True)
    return result.stdout


class InletMonitor:
    def __init__(self):
        self.parts = {}
        self.lock = Lock()
        self.received = None
        self.stamp_ns = None   # 마지막 자세 메시지(Pose_V 헤더)의 SIM_TIME. BinCount 시각에 씀(#515)
        self.node = Node()
        if not self.node.subscribe(Pose_V, "/world/sort_cell/pose/info", self.on_poses):
            raise RuntimeError("Cannot subscribe to Gazebo pose/info")

    def on_poses(self, message):
        positions = {p.name: (p.position.x, p.position.y, p.position.z)
                     for p in message.pose if p.name.startswith(("part_", "feed_test_"))}
        if positions:
            stamp = message.header.stamp
            with self.lock:
                self.parts.update(positions)
                self.received = time.monotonic()
                self.stamp_ns = stamp.sec * 1_000_000_000 + stamp.nsec

    def clear(self, previous):
        with self.lock:
            if self.received is None or time.monotonic() - self.received > 2:
                return False
            if previous and previous not in self.parts:
                return False
            return all(abs(x - X) > 0.06 or abs(y - Y) > 0.06 or z > 0.17
                       for x, y, z in self.parts.values())

    def snapshot(self):
        with self.lock:
            return dict(self.parts)

    def snapshot_stamped(self):
        """위치들과 그 위치가 온 자세 메시지의 SIM_TIME(ns, 첫 메시지 전에는 None)."""
        with self.lock:
            return dict(self.parts), self.stamp_ns


class GazeboPartFeeder:
    def __init__(self, root, speed=0.012, interval=20.0):
        self.models = Path(root) / "simulation" / "models"
        for model, _ in FEED_SEQUENCE:
            if not (self.models / model / "model.sdf").is_file():
                raise FileNotFoundError(model)
        self.inlet = InletMonitor()
        self.belt = self.inlet.node.advertise("/model/conveyor/link/link/track_cmd_vel", Double)
        self.speed = speed
        self.interval = interval
        self.run = uuid4().hex
        self.index = 0
        self.previous = None
        self.next_spawn = 0.0
        self.bin_entered = {}
        self.spawn_failures = 0  # failed creates of the current index (#503 P6)
        self.spawned = {}        # 만든 부품마다 이름 -> 모델(#515: 여기서는 너트만 셈)
        self.nut_counted = set() # 이미 알린 너트. 지우기가 실패해도 두 번 세지 않게(#515)
        self.nut_arrivals = []   # C 실행 관리자가 아직 가져가지 않은 (이름, SIM_TIME ns)(#515)

    def set_running(self, running):
        if not self.belt.publish(Double(data=self.speed if running else 0.0)):
            raise RuntimeError("Gazebo belt command publish failed")

    def _remove(self, name):
        request = f'name: "{name}" type: MODEL'
        try:
            reply = gz("service", "-s", "/world/sort_cell/remove", "--reqtype",
                       "gz.msgs.Entity", "--reptype", "gz.msgs.Boolean",
                       "--timeout", "5000", "--req", request)
        except (subprocess.SubprocessError, OSError) as exc:
            LOG.warning("Gazebo could not remove expired part %s: %s", name, exc)
            return False
        if "data: true" not in reply:
            LOG.warning("Gazebo refused to remove expired part %s: %s", name, reply.strip())
            return False
        with self.inlet.lock:
            self.inlet.parts.pop(name, None)
        return True

    def tick(self, spawn_enabled=True):
        """Remove sorted parts and spawn the next one when due. Returns None, or after a failed create a
        record {index, model, name, attempt, attempts, skipped, error} (#503 P6): the create is retried
        after SPAWN_RETRY_S and, after SPAWN_ATTEMPTS failures, that part is skipped and the supply goes on."""
        now = time.monotonic()
        snapshot, stamp_ns = self.inlet.snapshot_stamped()
        # Only feeder-created parts are eligible. Start the clock when a part
        # enters a sorting bin, and reset it if the part leaves.
        for name, (x, y, z) in snapshot.items():
            if not name.startswith(f"part_supply_{self.run}_"):
                continue
            delay = next((delay for (cx, cy), (hx, hy), delay in BIN_REGIONS
                          if abs(x - cx) <= hx and abs(y - cy) <= hy
                          and BIN_FLOOR_Z <= z <= BIN_TOP_Z), None)
            if delay is None:
                self.bin_entered.pop(name, None)
                continue
            entry = self.bin_entered.get(name)
            if entry is None or entry[1] != delay:
                entry = (now, delay)
                self.bin_entered[name] = entry
            entered = entry[0]
            if now - entered < delay:
                continue
            self._note_nut(name, x, y, stamp_ns)
            if self._remove(name):
                self.bin_entered.pop(name, None)
                self.spawned.pop(name, None)
                self.nut_counted.discard(name)

        if not spawn_enabled or now < self.next_spawn or not self.inlet.clear(self.previous):
            return
        model, height = FEED_SEQUENCE[self.index % len(FEED_SEQUENCE)]
        qx, qy, qz, qw = 0.0, 0.0, 0.0, 1.0
        if model.startswith("bolt_"):
            # Lay the shaft flat, then turn it about the world's vertical axis.
            half_yaw = random.random() * math.pi
            s = math.sin(half_yaw) / math.sqrt(2)
            c = math.cos(half_yaw) / math.sqrt(2)
            qx, qy, qz, qw = -s, c, s, c
        name = f"part_supply_{self.run}_{self.index}"
        sdf = self.models / model / "model.sdf"
        request = (f'sdf_filename: "{sdf}" name: "{name}" '
                   f'pose {{position {{x: {X} y: {Y} z: {height}}} '
                   f'orientation {{x: {qx} y: {qy} z: {qz} w: {qw}}}}}')
        try:
            reply = gz("service", "-s", "/world/sort_cell/create", "--reqtype",
                       "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean",
                       "--timeout", "5000", "--req", request)
            if "data: true" not in reply:
                raise RuntimeError(f"Gazebo create failed: {reply.strip()}")
        except (subprocess.SubprocessError, OSError, RuntimeError) as exc:
            return self._spawn_failed(model, name, exc)
        self.spawn_failures = 0
        self.spawned[name] = model
        self.index += 1
        self.previous = name
        self.next_spawn = time.monotonic() + self.interval
        return None

    def _note_nut(self, name, x, y, stamp_ns):
        """#515(설계 §9.3, A 결정 2026-12-01 후보 ①, 시뮬에서만): 주황 상자 안에 정해진 지연 시간만큼 머문 너트
        (지우기 바로 전 확인)를 그 상자 도착으로 본다. 부품마다 한 번만 알린다."""
        (cx, cy), (hx, hy), _delay = NUT_BIN_REGION
        if (self.spawned.get(name) != NUT_MODEL or name in self.nut_counted
                or abs(x - cx) > hx or abs(y - cy) > hy):
            return
        self.nut_counted.add(name)
        self.nut_arrivals.append((name, stamp_ns))

    def take_nut_arrivals(self):
        """지난 호출 뒤 도착한 너트, 오래된 것부터: [(부품 이름, SIM_TIME ns 또는 None)]. C 실행 관리자 타이머가
        부른다(tick과 같은 프로세스·스레드)."""
        arrivals, self.nut_arrivals = self.nut_arrivals, []
        return arrivals

    def _spawn_failed(self, model, name, exc):
        """#503 P6: count a failed create; retry it soon, or skip this part after SPAWN_ATTEMPTS failures
        (the next part is then due after the normal interval). Returns the failure record."""
        self.spawn_failures += 1
        record = {"index": self.index, "model": model, "name": name, "attempt": self.spawn_failures,
                  "attempts": SPAWN_ATTEMPTS, "skipped": self.spawn_failures >= SPAWN_ATTEMPTS,
                  "error": f"{type(exc).__name__}: {exc}"}
        if record["skipped"]:
            LOG.warning("Gazebo create of %s failed %d times; skipped: %s", name, self.spawn_failures, exc)
            self.spawn_failures = 0
            self.index += 1
            # The skipped part may never appear; the inlet check must not wait for it.
            self.previous = None
            self.next_spawn = time.monotonic() + self.interval
        else:
            LOG.warning("Gazebo create of %s failed (attempt %d of %d): %s", name, self.spawn_failures,
                        SPAWN_ATTEMPTS, exc)
            self.next_spawn = time.monotonic() + SPAWN_RETRY_S
        return record
