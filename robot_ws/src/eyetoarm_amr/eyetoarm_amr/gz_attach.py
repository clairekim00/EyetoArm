"""처음 붙이기: 실행 중 `/world/<월드>/entity/system/add`로 로봇에 파레트 하나의 DetachableJoint를 더한다.

#506(builder3) `scripts/amr_sdf.py`의 `pallet_topic`·`pallet_plugin_inner`·`attach_system_request`·`model_entity_id`와
같은 형식이다(그 파일은 패키지가 아니라 불러올 수 없어 여기에 옮김. 바뀌면 함께 맞출 것).
- 로봇은 **엔티티 번호로** 준다(이름으로 주면 플러그인 초기화 실패, #506).
- 번호는 `gz model -m <로봇>` 출력의 `Model: [번호]`.
명령은 목록으로 넘겨 셸을 거치지 않는다.
"""
from __future__ import annotations

import re
import subprocess
from typing import Callable

PARENT_LINK = 'lift_link'
CHILD_LINK = 'link'           # #506 scripts/pallet_sdf.py가 만드는 파레트 링크 이름


def pallet_topic(namespace: str, pallet: str, kind: str) -> str:
    """Gazebo 쪽 토픽(예 amr1/pallet/pallet_bolt_a/attach). #506 브리지와 같은 이름."""
    if kind not in ('attach', 'detach', 'state'):
        raise ValueError(f'kind {kind!r}')
    ns = namespace.strip('/')
    return (ns + '/' if ns else '') + f'pallet/{pallet}/{kind}'


def plugin_inner(namespace: str, pallet: str) -> str:
    """DetachableJoint 안쪽 XML."""
    return (f'<parent_link>{PARENT_LINK}</parent_link>'
            f'<child_model>{pallet}</child_model>'
            f'<child_link>{CHILD_LINK}</child_link>'
            f'<attach_topic>{pallet_topic(namespace, pallet, "attach")}</attach_topic>'
            f'<detach_topic>{pallet_topic(namespace, pallet, "detach")}</detach_topic>'
            f'<output_topic>{pallet_topic(namespace, pallet, "state")}</output_topic>')


def system_add_request(robot_entity_id: int, namespace: str, pallet: str) -> str:
    """gz.msgs.EntityPlugin_V 글(엔티티 번호로 로봇 지정)."""
    if not isinstance(robot_entity_id, int) or isinstance(robot_entity_id, bool) or robot_entity_id <= 0:
        raise ValueError(f'로봇 엔티티 번호는 양의 정수: {robot_entity_id!r}')
    inner = plugin_inner(namespace, pallet).replace('"', '\\"')
    return (f'entity {{ id: {robot_entity_id} }} '
            f'plugins {{ name: "gz::sim::systems::DetachableJoint" filename: "gz-sim-detachable-joint-system" '
            f'innerxml: "{inner}" }}')


def model_entity_id(gz_model_output: str) -> int:
    """`gz model -m` 출력에서 모델 번호. 없으면 ValueError."""
    m = re.search(r'Model: \[(\d+)\]', gz_model_output)
    if not m:
        raise ValueError("gz model 출력에 'Model: [번호]'가 없음")
    return int(m.group(1))


Runner = Callable[[list[str], float], tuple[int, str]]


def run_command(cmd: list[str], timeout_s: float) -> tuple[int, str]:
    """명령 실행(셸 없음) → (종료 코드, 표준출력+표준오류). 시간 초과는 코드 −1."""
    try:
        done = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout_s, check=False)
    except subprocess.TimeoutExpired:
        return -1, f'시간 초과 {timeout_s} s'
    except OSError as exc:
        return -2, f'{type(exc).__name__}: {exc}'
    return done.returncode, done.stdout + done.stderr


def first_attach(world: str, robot_model: str, namespace: str, pallet: str, timeout_s: float = 5.0,
                 run: Runner = run_command) -> tuple[bool, str]:
    """로봇 번호를 읽고 system/add를 부른다. (서비스가 true를 돌려줬는지, 설명)."""
    # 1) 로봇 엔티티 번호
    code, out = run(['gz', 'model', '-m', robot_model], timeout_s)
    if code != 0:
        return False, f'gz model 실패({code}): {out.strip()[:200]}'
    try:
        entity = model_entity_id(out)
    except ValueError as exc:
        return False, str(exc)

    # 2) 플러그인 더하기(더하는 순간 붙음)
    req = system_add_request(entity, namespace, pallet)
    code, out = run(['gz', 'service', '-s', f'/world/{world}/entity/system/add',
                     '--reqtype', 'gz.msgs.EntityPlugin_V', '--reptype', 'gz.msgs.Boolean',
                     '--timeout', str(int(timeout_s * 1000)), '--req', req], timeout_s + 2.0)
    if code != 0 or 'data: true' not in out:
        return False, f'system/add 실패({code}): {out.strip()[:200]}'
    return True, f'로봇 번호 {entity}에 {pallet} 플러그인 더함'


# ── 도킹 확인(가안): 로봇-파레트 수평 거리 ─────────────────────────────
# 도킹 완료 신호 형식이 미정(12/2 계약)인 동안의 기본 확인. attach는 거리와 상관없이 붙으므로(#506)
# 붙이기 전에 Gazebo 실제 자세로 로봇 원점과 파레트 원점의 수평 거리를 본다. #506 도킹 자리에서는 0.049 m.
DOCK_TOLERANCE_M = 0.10      # 가안


def horizontal_distance(a_xy: tuple[float, float], b_xy: tuple[float, float]) -> float:
    """두 점의 수평 거리(m)."""
    return ((a_xy[0] - b_xy[0]) ** 2 + (a_xy[1] - b_xy[1]) ** 2) ** 0.5


def dock_by_distance(robot_xy, pallet_xy, tolerance_m: float, age_s: float | None = None,
                     max_age_s: float = 2.0) -> tuple[bool, str]:
    """수평 거리 허용치 확인. 자세를 모르거나 오래됐으면 확인 안 됨."""
    if robot_xy is None or pallet_xy is None:
        return False, '로봇 또는 파레트 자세를 모름'
    if age_s is not None and age_s > max_age_s:
        return False, f'자세가 오래됨({age_s:.1f} s)'
    d = horizontal_distance(robot_xy, pallet_xy)
    if d > tolerance_m:
        return False, f'수평 거리 {d:.3f} m > 허용 {tolerance_m:.3f} m'
    return True, f'수평 거리 {d:.3f} m ≤ {tolerance_m:.3f} m(가안 확인)'


class GzPoseWatcher:
    """Gazebo `/world/<월드>/pose/info`를 받아 모델 이름 → (x, y, 받은 시각)을 기억한다(gz-transport 파이썬)."""

    def __init__(self, world: str, clock=None):
        """gz 파이썬 모듈이 없으면 ImportError를 그대로 낸다(조용히 끄지 않음)."""
        import threading
        import time

        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node as GzNode

        self._now = clock or time.monotonic
        self._lock = threading.Lock()
        self._poses: dict[str, tuple[float, float, float]] = {}
        self._node = GzNode()
        if not self._node.subscribe(Pose_V, f'/world/{world}/pose/info', self._on_pose):
            raise RuntimeError(f'/world/{world}/pose/info 구독 실패')

    def _on_pose(self, msg) -> None:
        """자세 묶음 하나."""
        t = self._now()
        with self._lock:
            for p in msg.pose:
                self._poses[p.name] = (p.position.x, p.position.y, t)

    def xy_age(self, name: str):
        """(x, y), 지난 시간(s). 모르면 (None, None)."""
        with self._lock:
            pose = self._poses.get(name)
        if pose is None:
            return None, None
        return (pose[0], pose[1]), self._now() - pose[2]
