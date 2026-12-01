"""중앙 에이전트 ROS 2 노드 (골격).

지금은 설정을 읽어 요약을 로그로 남기고, tick 타이머만 돈다.
입력 어댑터(get_run·BinCount·VDA state)와 출력 어댑터(놓을 상자 표·잠금·VDA order·상태)는
작업계획 12/3~12/6에 붙인다(E 상세설계 §3).

실행:  ros2 run central_agent agent_node
       ros2 run central_agent agent_node --ros-args -p run_once:=true   # 첫 tick 뒤 끝냄(확인용)
"""

from __future__ import annotations

from pathlib import Path

import rclpy
from rclpy.node import Node

from central_agent.config import AgentConfig, ConfigError, load_config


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
        self._ticks = 0
        self.get_logger().info(f'central_agent 시작 (설정 {config_dir}): {self.config.summary()}')
        self._timer = self.create_timer(float(self.config.agent['tick_period_s']), self._on_tick)

    def _on_tick(self) -> None:
        # 12/4에 decide(world, now)를 여기서 부른다 (E 상세설계 §3·§6).
        self._ticks += 1
        if self._ticks == 1:
            self.get_logger().info('첫 tick (판단 규칙은 아직 없음)')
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
