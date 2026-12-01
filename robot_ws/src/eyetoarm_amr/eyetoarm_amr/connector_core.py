"""VDA 연결부의 MQTT·ROS 밖 부분: order 받기, state·connection 만들기와 보내기 시점. 단위시험 대상.

MQTT 발행은 `publish(topic, payload_text, qos, retain)` 함수로만 한다(시험에서 가짜).
QoS: order·state는 0, connection은 1·retained(VDA5050_EN.md 4.1, 6.x connection 절).
"""
from __future__ import annotations

import json
import threading
import time
from dataclasses import dataclass
from typing import Callable

from eyetoarm_amr import vda_messages as vm
from eyetoarm_amr.order_runner import OrderRunner


@dataclass(frozen=True)
class TopicConfig:
    """MQTT 토픽 앞부분(미정: 담당자 C EC-02). 기본값은 VDA 3.0 예시 형식(`vda5050/v3/…`)."""

    interface_name: str = 'vda5050'        # 미정
    major_version: str = 'v3'
    manufacturer: str = 'EyetoArm'         # 미정
    serial_number: str = 'amr1'            # 미정

    def topic(self, name: str) -> str:
        """`interfaceName/majorVersion/manufacturer/serialNumber/name`."""
        return vm.topic_prefix(self.interface_name, self.major_version, self.manufacturer, self.serial_number) + '/' + name


@dataclass
class Sources:
    """state에 들어갈, 다른 노드에서 오는 값을 읽는 함수들."""

    loads: Callable[[], list[dict]] = lambda: []
    power: Callable[[], dict] = lambda: vm.power_supply(0.0, False)
    position: Callable[[], dict | None] = lambda: None


class ConnectorCore:
    """order를 받아 실행 스레드에 넘기고, 사건마다·주기마다 state를 보낸다."""

    def __init__(self, topics: TopicConfig, base: vm.BaseInfo, runner_factory: Callable[[Callable[[], None]], OrderRunner],
                 publish: Callable[[str, str, int, bool], None], sources: Sources,
                 wall_clock: Callable[[], float] = time.time, start_thread: Callable[[Callable[[], None]], None] | None = None):
        """runner_factory(on_change)로 OrderRunner를 만든다(on_change = state 보내기).

        start_thread: order 실행을 띄우는 함수(기본은 데몬 스레드, 시험에서는 바로 실행).
        """
        self.topics = topics
        self.base = base
        self._publish = publish
        self._sources = sources
        self._wall = wall_clock
        self._headers = vm.HeaderCounter()
        self._send_lock = threading.Lock()
        self.runner = runner_factory(self.publish_state)
        self._start = start_thread or (lambda fn: threading.Thread(target=fn, name='vda_order', daemon=True).start())

    # ── 받기 ─────────────────────────────────────────────────────────
    def on_order_payload(self, payload: bytes | str) -> bool:
        """MQTT `order` 한 개. 받아 들이면 실행을 띄우고 True."""
        try:
            msg = json.loads(payload)
        except (ValueError, UnicodeDecodeError) as exc:
            # JSON이 아니면 order로 볼 수 없다: VALIDATION_FAILURE로 거부
            msg = {'_bad_json': str(exc)}

        accepted = self.runner.receive(msg)
        if accepted:
            self._start(self.runner.run)
        return accepted

    # ── 보내기 ─────────────────────────────────────────────────────────
    def build_state(self) -> dict:
        """지금 state 한 개."""
        return vm.build_state(self._headers.next('state'), vm.iso_timestamp(self._wall()), self.base,
                              self.runner.snapshot(), loads=self._sources.loads(), power=self._sources.power(),
                              position=self._sources.position())

    def publish_state(self) -> None:
        """state를 보낸다(사건마다·주기마다 부름). 보내는 순서와 headerId 순서가 같게 잠금."""
        with self._send_lock:
            self._publish(self.topics.topic('state'), json.dumps(self.build_state()), 0, False)

    def connection_payload(self, connection_state: str) -> str:
        """connection 메시지 JSON(마지막 메시지 등록에도 씀)."""
        msg = vm.build_connection(self._headers.next('connection'), vm.iso_timestamp(self._wall()), self.base,
                                  connection_state)
        return json.dumps(msg)

    def publish_connection(self, connection_state: str) -> None:
        """connection을 QoS 1·retained로 보낸다."""
        with self._send_lock:
            self._publish(self.topics.topic('connection'), self.connection_payload(connection_state), 1, True)
