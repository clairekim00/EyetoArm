"""가짜 분류 팔·개수 발행 (작업계획 12/5): 담당자 A(C 실행 관리자) 없이 E를 단독으로 시험한다.

진짜 C 실행 관리자(`c_sort_goal_receiver`)와 같은 이름으로 뜬다. **둘을 함께 띄우지 않는다.**
- `BinCount`: 놓을 상자 표(E가 냄)의 활성 상자에 종류별로 interval마다 1개씩 올린다.
  표에서 그 종류의 세대가 바뀌면(파레트 교체) 그 종류 개수를 0부터 다시 센다(EA-03 A 회신).
  `seq`는 종류와 상관없이 하나로 이어서 센다. `HOLD`인 종류·표에 없는 종류는 세지 않는다.
- `~/get_run`: 잠기지 않은 정상 실행으로 답한다(없으면 E는 분류 팔 사본이 오래됐다고 보고 멈춤).
- `~/set_sort_plan`: 받아들이고 종류별 PLACE/HOLD를 기억한다.
- 잠금 흉내(복구 시나리오): `lock_at_count`개째에 한 번 잠긴다(`lock_cause`, C 판정
  `auto_allowed`). 잠긴 동안 세지 않는다. `~/recover_run`은 lock_id가 다르면 LOCK_CHANGED,
  AGENT인데 허용 아님이면 AUTO_RECOVERY_NOT_ALLOWED, 그 밖에는 `recover_ok`면 풀고 아니면
  RECOVERY_FAILED(같은 잠금 유지, 시도 +1). A 회신(EA-01·EA-02) 동작을 흉내 낸다.
교대 구역 잠금은 잡지 않는다(분류 팔이 구역을 쓰지 않는 것으로 봄).

실행:  ros2 run central_agent fake_bin_counts --ros-args -p classes:="[BOLT_A]" -p interval_s:=2.0
"""

from __future__ import annotations

from dataclasses import dataclass, field

PART_CLASSES = ('BOLT_A', 'BOLT_B', 'NUT')


@dataclass
class FakeSorter:
    """ROS 없는 가짜 분류 팔. tick(now_s)이 그때 낼 BinCount 사전 목록을 돌려준다."""
    classes: tuple[str, ...] = PART_CLASSES
    interval_s: float = 2.0
    sort_job_id: str = 'FAKE-SORT'
    run_epoch: int = 1
    table: dict[str, dict] = field(default_factory=dict)       # part_class -> PlaceTableEntry
    plan: dict[str, str] = field(default_factory=dict)         # part_class -> PLACE | HOLD
    counts: dict[str, int] = field(default_factory=dict)       # part_class -> 지금 상자의 개수
    gens: dict[str, int] = field(default_factory=dict)         # 개수를 세는 상자의 세대
    seq: int = 0
    lock_at_count: int = 0                 # 0 = 잠기지 않음
    lock_cause: str = 'PURGE_FAILED'
    auto_allowed: bool = True
    recover_ok: bool = True
    locked: bool = False
    lock_id: int = 0
    recovery_attempts: int = 0
    _lock_done: bool = False
    _next_s: dict[str, float] = field(default_factory=dict)

    def on_place_table(self, entries: list[dict]) -> None:
        for e in entries:
            pc = e['part_class']
            self.table[pc] = e
            if e['active'] and self.gens.get(pc) != e['generation']:
                self.gens[pc], self.counts[pc] = e['generation'], 0     # 새 상자: 0부터

    def on_set_sort_plan(self, entries: list[dict]) -> tuple[bool, str]:
        for e in entries:
            if e['part_class'] not in PART_CLASSES or e['action'] not in ('PLACE', 'HOLD'):
                return False, f'BAD_ENTRY {e}'
        for e in entries:
            self.plan[e['part_class']] = e['action']
        return True, ''

    def get_run(self) -> dict:
        lk = self.locked
        return {'active': True, 'sort_job_id': self.sort_job_id, 'run_epoch': self.run_epoch,
                'purge_required': lk and self.lock_cause == 'PURGE_FAILED',
                'e_stop_latched': lk and self.lock_cause in ('USER_E_STOP', 'HOLDING_AT_HOME'),
                'recovery_required': lk and self.lock_cause not in (
                    'PURGE_FAILED', 'USER_E_STOP', 'HOLDING_AT_HOME'),
                'locked': lk, 'lock_id': self.lock_id if lk else 0,
                'lock_cause': self.lock_cause if lk else '',
                'auto_recovery_allowed': lk and self.auto_allowed and self.recovery_attempts == 0,
                'recovery_attempts': self.recovery_attempts if lk else 0,
                'in_handover_zone': False, 'holding_part': False}

    def recover_run(self, lock_id: int, initiator: str) -> tuple[bool, str]:
        if not self.locked or lock_id != self.lock_id:
            return False, 'LOCK_CHANGED'
        if initiator == 'AGENT' and not (self.auto_allowed and self.recovery_attempts == 0):
            return False, 'AUTO_RECOVERY_NOT_ALLOWED'
        self.recovery_attempts += 1
        if not self.recover_ok:
            return False, 'RECOVERY_FAILED'
        self.locked, self.recovery_attempts = False, 0
        return True, 'RECOVERED'

    def tick(self, now_s: float) -> list[dict]:
        out = []
        if self.locked:
            return out                             # 잠긴 동안은 분류하지 않음
        for pc in self.classes:
            e = self.table.get(pc)
            if e is None or not e['active'] or self.plan.get(pc, 'PLACE') != 'PLACE':
                continue
            if now_s < self._next_s.setdefault(pc, now_s + self.interval_s):
                continue
            self._next_s[pc] = now_s + self.interval_s
            self.counts[pc] = self.counts.get(pc, 0) + 1
            self.seq += 1
            out.append({'bin_id': e['bin_id'], 'part_class': pc, 'count': self.counts[pc],
                        'seq': self.seq, 'place_table_generation': e['generation'],
                        'stamp_ns': int(now_s * 1e9), 'sort_job_id': self.sort_job_id,
                        'run_epoch': self.run_epoch})
            if (self.lock_at_count and not self._lock_done
                    and self.counts[pc] >= self.lock_at_count):
                self.locked, self._lock_done = True, True
                self.lock_id += 1
                break
        return out


def main(args: list[str] | None = None) -> None:
    import rclpy
    from eyetoarm_interfaces.msg import BinCount, PlaceTable
    from eyetoarm_interfaces.srv import GetSortRun, RecoverRun, SetSortPlan
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    def latched(depth: int) -> QoSProfile:
        return QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)

    class FakeSorterNode(Node):
        def __init__(self) -> None:
            super().__init__('c_sort_goal_receiver')        # 진짜 C와 같은 이름(~/get_run 등)
            classes = self.declare_parameter('classes', list(PART_CLASSES)).value
            interval = float(self.declare_parameter('interval_s', 2.0).value)
            table_topic = self.declare_parameter('place_table_topic',
                                                 '/central_agent/place_table').value
            self.sorter = FakeSorter(
                tuple(classes), interval,
                lock_at_count=int(self.declare_parameter('lock_at_count', 0).value),
                lock_cause=str(self.declare_parameter('lock_cause', 'PURGE_FAILED').value),
                auto_allowed=bool(self.declare_parameter('auto_allowed', True).value),
                recover_ok=bool(self.declare_parameter('recover_ok', True).value))
            self.pub = self.create_publisher(BinCount, '~/bin_count', latched(len(PART_CLASSES)))
            self.create_subscription(PlaceTable, table_topic, self._on_table, latched(1))
            self.create_service(GetSortRun, '~/get_run', self._on_get_run)
            self.create_service(SetSortPlan, '~/set_sort_plan', self._on_set_plan)
            self.create_service(RecoverRun, '~/recover_run', self._on_recover)
            self.create_timer(0.2, self._on_timer)
            self.get_logger().info(f'가짜 분류 팔: {classes}, {interval} s마다 1개')

        def _on_table(self, msg) -> None:
            self.sorter.on_place_table([
                {'part_class': e.part_class, 'active': e.active, 'generation': e.generation,
                 'bin_id': e.bin_id} for e in msg.entries])

        def _on_get_run(self, _req, resp):
            for k, v in self.sorter.get_run().items():
                setattr(resp, k, v)
            return resp

        def _on_set_plan(self, req, resp):
            entries = [{'part_class': e.part_class, 'action': e.action} for e in req.entries]
            resp.accepted, resp.reason = self.sorter.on_set_sort_plan(entries)
            self.get_logger().info(f'set_sort_plan {entries} → {resp.accepted}')
            return resp

        def _on_recover(self, req, resp):
            resp.accepted, resp.reason = self.sorter.recover_run(req.lock_id, req.initiator)
            self.get_logger().info(f'recover_run lock {req.lock_id} {req.initiator} → '
                                   f'{resp.accepted} {resp.reason}')
            return resp

        def _on_timer(self) -> None:
            now_s = self.get_clock().now().nanoseconds / 1e9
            was = self.sorter.locked
            for c in self.sorter.tick(now_s):
                self.pub.publish(BinCount(**c))
                self.get_logger().info(f'{c["part_class"]} {c["bin_id"]} 개수 {c["count"]} '
                                       f'(seq {c["seq"]}, 세대 {c["place_table_generation"]})')
            if self.sorter.locked and not was:
                self.get_logger().info(f'잠김 lock {self.sorter.lock_id} '
                                       f'{self.sorter.lock_cause}')

    rclpy.init(args=args)
    node = None
    try:
        node = FakeSorterNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
