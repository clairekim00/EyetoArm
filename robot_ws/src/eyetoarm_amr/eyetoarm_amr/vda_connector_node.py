"""VDA 5050 연결부 노드(A1). 로봇 이름공간(예 `amr1`) 안에서 돈다.

MQTT  구독 <앞부분>/order (QoS 0), 발행 <앞부분>/state (QoS 0), <앞부분>/connection (QoS 1, retained,
      마지막 메시지 CONNECTION_BROKEN). 앞부분은 설정(미정, 담당자 C EC-02).
ROS   Nav2 액션 navigate_to_pose(nav2_msgs/NavigateToPose), 동작 서비스(std_srvs/Trigger, settings.action_map),
      구독 battery_state·lift/load_state·amcl_pose(위치, 받으면 localized=true).

교대 구역 잠금: E의 ZoneLock 서비스가 아직 없어 끼울 자리(order_runner.ZoneLock)만 있고 기본은 꺼짐.
`zone_lock_enabled`를 켜면 시작하지 않고 오류로 끝난다(조용히 끈 채 돌지 않게).
"""
from __future__ import annotations

import json
import math
import threading

import paho.mqtt.client as mqtt
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from eyetoarm_amr import vda_messages as vm
from eyetoarm_amr.connector_core import ConnectorCore, Sources, TopicConfig
from eyetoarm_amr.order_runner import NavTarget, OrderRunner, Outcome, Ports
from eyetoarm_amr.settings import load_settings

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def wait_future(future, timeout_s: float) -> bool:
    """rclpy Future가 끝날 때까지 실행 스레드에서 기다린다(실행기는 다른 스레드에서 돈다)."""
    done = threading.Event()
    future.add_done_callback(lambda _f: done.set())
    return done.wait(timeout_s)


class VdaConnectorNode(Node):
    """MQTT ↔ OrderRunner ↔ Nav2·동작 서비스."""

    def __init__(self):
        super().__init__('vda_connector')

        # 1) 설정(미정 값은 기본값 옆에 표시)
        p = {
            'config_file': '',
            'mqtt_host': '127.0.0.1', 'mqtt_port': 1883, 'mqtt_keepalive_s': 10,
            'interface_name': 'vda5050',      # 미정(EC-02)
            'major_version': 'v3',
            'manufacturer': 'EyetoArm',       # 미정(EC-02)
            'serial_number': 'amr1',          # 미정(EC-02)
            'vda_version': '3.0.0',
            'state_period_s': 1.0,            # 미정(E 제안 1 s, EA-04). VDA: 30 s 이하
            'map_id': 'map',                  # 가안
            'nav_action': 'navigate_to_pose',
            'nav_frame': 'map',
            'nav_server_wait_s': 5.0,         # 가안
            'nav_timeout_s': 300.0,           # 가안
            'action_timeout_s': 30.0,         # 가안
            'pose_topic': 'amcl_pose',
            'drive_to_first_node': True,      # 가안: 첫 node(출발 자리)로도 주행
            'zone_lock_enabled': False,       # E ZoneLock 서비스 없음
        }
        for name, value in p.items():
            self.declare_parameter(name, value)
        g = lambda name: self.get_parameter(name).value  # noqa: E731

        if g('zone_lock_enabled'):
            raise RuntimeError('zone_lock_enabled: E의 ZoneLock 서비스가 아직 없어 켤 수 없음(§6.3)')
        period = float(g('state_period_s'))
        if not 0.0 < period <= 30.0:
            raise ValueError('state_period_s는 0 초과 30 이하(VDA: 적어도 30 s마다)')

        settings = load_settings(g('config_file'), g('map_id'))
        self._map_id = g('map_id')
        self._nav_frame = g('nav_frame')
        self._nav_wait = float(g('nav_server_wait_s'))
        self._nav_timeout = float(g('nav_timeout_s'))
        self._action_timeout = float(g('action_timeout_s'))

        # 2) 다른 노드에서 오는 값
        self._lock = threading.Lock()
        self._power = vm.power_supply(0.0, False)
        self._loads: list[dict] = []
        self._position: dict | None = None
        group = ReentrantCallbackGroup()
        self.create_subscription(BatteryState, 'battery_state', self._on_battery, LATCHED, callback_group=group)
        self.create_subscription(String, 'lift/load_state', self._on_load, LATCHED, callback_group=group)
        self.create_subscription(PoseWithCovarianceStamped, g('pose_topic'), self._on_pose, LATCHED,
                                 callback_group=group)

        # 3) Nav2·동작 서비스 클라이언트
        self._nav = ActionClient(self, NavigateToPose, g('nav_action'), callback_group=group)
        self._client_group = group
        self._clients_lock = threading.Lock()
        self._action_services: dict[str, object] = {}     # 서비스 이름 → 클라이언트({loadId}를 채운 이름별로 처음 쓸 때 만듦)

        # 4) 연결부 중심(MQTT 발행은 아래 클라이언트)
        topics = TopicConfig(g('interface_name'), g('major_version'), g('manufacturer'), g('serial_number'))
        base = vm.BaseInfo(g('vda_version'), g('manufacturer'), g('serial_number'))
        ports = Ports(navigate=self._navigate, run_action=self._run_action)
        self._core = ConnectorCore(
            topics, base,
            lambda on_change: OrderRunner(ports, settings.action_map, settings.node_table, on_change,
                                          drive_to_first_node=bool(g('drive_to_first_node'))),
            self._mqtt_publish,
            Sources(loads=self._get_loads, power=self._get_power, position=self._get_position))

        # 5) MQTT: 마지막 메시지 CONNECTION_BROKEN, 연결되면 order 구독·ONLINE
        self._mqtt = mqtt.Client(client_id=f'{topics.manufacturer}_{topics.serial_number}', clean_session=True)
        self._mqtt.will_set(topics.topic('connection'), self._core.connection_payload('CONNECTION_BROKEN'),
                            qos=1, retain=True)
        self._mqtt.on_connect = self._on_mqtt_connect
        self._mqtt.on_message = lambda _c, _u, m: self._core.on_order_payload(m.payload)
        self._mqtt.on_disconnect = lambda _c, _u, rc: self.get_logger().warn(f'MQTT 끊김 rc={rc}')
        self._mqtt.connect_async(g('mqtt_host'), int(g('mqtt_port')), int(g('mqtt_keepalive_s')))
        self._mqtt.loop_start()

        # 6) 주기 state(VDA: 사건마다 + 적어도 30 s마다)
        self.create_timer(period, self._core.publish_state, callback_group=group)
        self.get_logger().info(f'VDA 연결부 시작: {topics.topic("order")} ← order, state 주기 {period} s')

    # ── MQTT ──────────────────────────────────────────────────────────
    def _on_mqtt_connect(self, client, _userdata, _flags, rc):
        """연결되면 order를 구독하고 ONLINE을 알린다."""
        if rc != 0:
            self.get_logger().error(f'MQTT 연결 실패 rc={rc}')
            return
        client.subscribe(self._core.topics.topic('order'), qos=0)
        self._core.publish_connection('ONLINE')
        self._core.publish_state()

    def _mqtt_publish(self, topic: str, payload: str, qos: int, retain: bool) -> None:
        """MQTT 발행(연결 전이면 paho가 버린다: 기록만)."""
        info = self._mqtt.publish(topic, payload, qos=qos, retain=retain)
        if info.rc != mqtt.MQTT_ERR_SUCCESS:
            self.get_logger().debug(f'MQTT 발행 못 함 rc={info.rc} {topic}')

    def shutdown_connection(self) -> None:
        """정상 종료: OFFLINE을 보내고 끊는다(마지막 메시지는 안 나감)."""
        try:
            info = self._mqtt.publish(self._core.topics.topic('connection'),
                                      self._core.connection_payload('OFFLINE'), qos=1, retain=True)
            info.wait_for_publish(timeout=2.0)
        except (RuntimeError, ValueError) as exc:
            self.get_logger().warn(f'OFFLINE 보내기 실패: {exc}')
        self._mqtt.disconnect()
        self._mqtt.loop_stop()

    # ── 다른 노드 값 ───────────────────────────────────────────────────
    def _on_battery(self, msg: BatteryState) -> None:
        """잔량·충전 기억, 충전 여부가 바뀌면 state(VDA 사건)."""
        new = vm.power_supply(msg.percentage, msg.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_CHARGING)
        with self._lock:
            changed = new['charging'] != self._power['charging']
            self._power = new
        if changed:
            self._core.publish_state()

    def _on_load(self, msg: String) -> None:
        """붙은 파레트만 loads에(D6). 바뀌면 state(VDA 사건)."""
        try:
            data = json.loads(msg.data)
            loads = [{'loadId': str(data['pallet_id'])}] if data.get('attached') else []
        except (ValueError, KeyError, TypeError) as exc:
            self.get_logger().error(f'lift/load_state 해석 실패: {exc}: {msg.data!r}')
            return
        with self._lock:
            changed = loads != self._loads
            self._loads = loads
        if changed:
            self._core.publish_state()

    def _on_pose(self, msg: PoseWithCovarianceStamped) -> None:
        """지도 위치(amcl) → mobileRobotPosition."""
        pos, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self._lock:
            self._position = vm.mobile_robot_position(pos.x, pos.y, yaw, self._map_id, True)

    def _get_loads(self):
        """loads 사본."""
        with self._lock:
            return list(self._loads)

    def _get_power(self):
        """powerSupply 사본."""
        with self._lock:
            return dict(self._power)

    def _get_position(self):
        """mobileRobotPosition 사본(모르면 None)."""
        with self._lock:
            return dict(self._position) if self._position else None

    # ── 주행·동작(실행 스레드에서 불림) ──────────────────────────────────
    def _navigate(self, node_id: str, target: NavTarget) -> Outcome:
        """Nav2 NavigateToPose 하나를 끝까지 기다린다."""
        if not self._nav.wait_for_server(timeout_sec=self._nav_wait):
            return Outcome(False, f'Nav2 서버 없음({self._nav_wait} s)')

        # 1) 목표
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self._nav_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = target.x, target.y
        goal.pose.pose.orientation.z = math.sin(target.theta / 2.0)
        goal.pose.pose.orientation.w = math.cos(target.theta / 2.0)

        # 2) 보내고 받아들여졌는지
        send = self._nav.send_goal_async(goal)
        if not wait_future(send, self._nav_wait) or send.result() is None:
            return Outcome(False, 'Nav2 목표 전송 응답 없음')
        handle = send.result()
        if not handle.accepted:
            return Outcome(False, 'Nav2가 목표를 거부')

        # 3) 결과(한도 넘으면 취소)
        result = handle.get_result_async()
        if not wait_future(result, self._nav_timeout):
            handle.cancel_goal_async()
            return Outcome(False, f'Nav2 시간 초과({self._nav_timeout} s), 취소 요청')
        status = result.result().status
        if status != GoalStatus.STATUS_SUCCEEDED:
            return Outcome(False, f'Nav2 상태 {status}')
        return Outcome(True, f'{node_id} 도착')

    def _run_action(self, service: str, action_type: str, params: dict) -> Outcome:
        """동작 서비스(Trigger) 하나를 부른다. loadId는 서비스 이름으로 이미 반영됐고 나머지 매개변수는 기록만."""
        with self._clients_lock:
            client = self._action_services.get(service)
            if client is None:
                client = self.create_client(Trigger, service, callback_group=self._client_group)
                self._action_services[service] = client
        if not client.wait_for_service(timeout_sec=self._nav_wait):
            return Outcome(False, f'서비스 {service} 없음')

        future = client.call_async(Trigger.Request())
        if not wait_future(future, self._action_timeout) or future.result() is None:
            return Outcome(False, f'{service} 응답 없음({self._action_timeout} s)')
        res = future.result()
        unused = {k: v for k, v in params.items() if k != 'loadId'}     # loadId는 서비스 이름에 이미 씀
        if unused:
            self.get_logger().info(f'{action_type} 매개변수(쓰지 않음): {unused}')
        return Outcome(bool(res.success), res.message)


def main():
    """연결부 노드 실행."""
    rclpy.init()
    node = VdaConnectorNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:                      # noqa: BLE001  종료 신호 뒤 실행기가 내는 RCLError만 종료로 본다(#509)
        if rclpy.ok():
            raise
    finally:
        node.shutdown_connection()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
