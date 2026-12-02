"""MQTT 보내기 결과 확인 (이슈 #265). paho 클라이언트를 받아 쓰므로 가짜로 시험할 수 있다.

paho는 연결이 없을 때 QoS 0 메시지를 조용히 버린다. 그래서 연결 상태와 publish 반환값을 보고
「실제로 브로커 쪽으로 나갔는지」를 돌려준다. 클라이언트가 없으면(paho 없음) 보내지 않은 것.
"""

from __future__ import annotations

import json

MQTT_ERR_SUCCESS = 0


def publish(client, topic: str, payload: dict, qos: int = 0, retain: bool = False) -> bool:
    if client is None or not client.is_connected():
        return False
    info = client.publish(topic, json.dumps(payload, ensure_ascii=False), qos=qos, retain=retain)
    return getattr(info, 'rc', MQTT_ERR_SUCCESS) == MQTT_ERR_SUCCESS
