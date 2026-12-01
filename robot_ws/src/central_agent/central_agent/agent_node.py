"""중앙 에이전트 ROS 2 노드 (골격).

설정에서 세계 상태를 만들고, tick마다 planner.decide → apply를 돈다(결정은 로그로만).
입력 어댑터(get_run·BinCount·VDA state)와 출력 어댑터(놓을 상자 표·잠금·VDA order·상태)는
작업계획 12/5~12/6에 붙인다(E 상세설계 §3). 운전 상태가 OFF라 지금은 결정이 없다.

실행:  ros2 run central_agent agent_node
       ros2 run central_agent agent_node --ros-args -p run_once:=true   # 첫 tick 뒤 끝냄(확인용)
"""

from __future__ import annotations

from pathlib import Path

import rclpy
from rclpy.node import Node

from central_agent import planner
from central_agent.config import AgentConfig, ConfigError, load_config
from central_agent.registry import build_world


def _default_config_dir() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return str(Path(get_package_share_directory('central_agent')) / 'config')
    except Exception:  # 설치 전 소스 트리에서 실행할 때
        return str(Path(__file__).resolve().parent.parent / 'config')


class CentralAgentNode(Node):
    def __init__(self) -> None:
        super().__init__('central_agent')
        config_dir = self.declare_parameter('config_dir', _default_config_dir()).value
        self._run_once = bool(self.declare_parameter('run_once', False).value)
        self.config: AgentConfig = load_config(config_dir)
        self.world = build_world(self.config)
        self.params = planner.Params.from_config(self.config)
        self._ticks = 0
        self.get_logger().info(f'central_agent 시작 (설정 {config_dir}): {self.config.summary()}')
        self._timer = self.create_timer(float(self.config.agent['tick_period_s']), self._on_tick)

    def _on_tick(self) -> None:
        self._ticks += 1
        now_ns = self.get_clock().now().nanoseconds
        decisions = planner.decide(self.world, now_ns, self.params)
        planner.apply(self.world, decisions, now_ns, self.params)
        for d in decisions:
            self.get_logger().info(f'결정 {d.kind} {d.task_id or d.pallet_id or d.zone_id} '
                                   f'{d.serial} {d.value}'.rstrip())
        if self._ticks == 1:
            self.get_logger().info(f'첫 tick: 운전 상태 {self.world.agent.mode}, '
                                   f'결정 {len(decisions)}건 (입출력 어댑터는 12/5)')
        if self._run_once:
            self._timer.cancel()
            raise SystemExit(0)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = CentralAgentNode()
        rclpy.spin(node)
    except ConfigError as e:
        print(f'central_agent: 설정 오류: {e}')
        raise SystemExit(2) from e
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
