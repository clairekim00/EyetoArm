"""중앙 에이전트 상태 토픽을 구독하고 Qt 신호로 전달한다."""

from PySide6.QtCore import QObject, Signal
from paho.mqtt.client import CallbackAPIVersion, Client, MQTT_ERR_SUCCESS

STATUS_TOPIC = "eyetoarm/agent/status"


class AgentStatusSubscriber(QObject):
    transport_changed = Signal(bool, str)
    status_received = Signal(bytes, bool)

    def __init__(self, host: str, port: int) -> None:
        super().__init__()
        self._host = host
        self._port = port
        self._client = Client(CallbackAPIVersion.VERSION2)
        self._client.on_connect = self._on_connect
        self._client.on_connect_fail = self._on_connect_fail
        self._client.on_disconnect = self._on_disconnect
        self._client.on_subscribe = self._on_subscribe
        self._client.on_message = self._on_message

    def start(self) -> None:
        self._client.connect_async(self._host, self._port)
        self._client.loop_start()

    def stop(self) -> None:
        self._client.disconnect()
        self._client.loop_stop()

    def _on_connect(self, client, _userdata, _flags, reason_code, _properties) -> None:
        if reason_code.is_failure:
            self.transport_changed.emit(False, f"브로커 접속 거절 · {reason_code}")
            return
        result, _ = client.subscribe(STATUS_TOPIC, qos=1)
        if result != MQTT_ERR_SUCCESS:
            self.transport_changed.emit(False, f"상태 구독 요청 실패 · 코드 {result}")

    def _on_connect_fail(self, _client, _userdata) -> None:
        self.transport_changed.emit(False, "브로커 접속 실패 · 재시도 중")

    def _on_disconnect(self, _client, _userdata, _flags, _reason_code, _properties) -> None:
        self.transport_changed.emit(False, "브로커 연결 끊김")

    def _on_subscribe(self, _client, _userdata, _mid, reasons, _properties) -> None:
        if not reasons or any(reason.is_failure for reason in reasons):
            self.transport_changed.emit(False, "브로커 연결됨 · 상태 구독 거절")
            return
        self.transport_changed.emit(True, "브로커 연결됨 · 상태 수신 대기")

    def _on_message(self, _client, _userdata, message) -> None:
        if message.topic == STATUS_TOPIC:
            self.status_received.emit(message.payload, message.retain)
