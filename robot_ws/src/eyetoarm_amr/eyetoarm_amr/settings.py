"""연결부 설정 파일(YAML) 읽기: node 좌표 표(가안)와 actionType → 동작 대응(EX-02). ROS에 의존하지 않는다."""
from __future__ import annotations

import math
from dataclasses import dataclass

import yaml

from eyetoarm_amr.order_runner import NavTarget

# EX-02 회신: pick = 붙이기 + 올림, drop = 내림 + 떼기, startCharging/stopCharging.
# 값은 그 동작을 맡은 서비스 이름(로봇 이름공간 기준 상대 이름). {loadId}는 VDA pick·drop 매개변수 loadId
# (3.0.0 미리 정한 동작 표의 선택 매개변수)로 채워 파레트별 들기 서비스(lift/<파레트>/pick)를 고른다(#506).
DEFAULT_ACTION_MAP = {
    'pick': 'lift/{loadId}/pick',
    'drop': 'lift/{loadId}/drop',
    'startCharging': 'battery/start_charging',
    'stopCharging': 'battery/stop_charging',
}


@dataclass(frozen=True)
class ConnectorSettings:
    """파일에서 읽은 값."""

    node_table: dict[str, NavTarget]
    action_map: dict[str, str]


def parse_settings(data: dict | None, default_map_id: str) -> ConnectorSettings:
    """YAML 내용 → 설정. 형이 틀리면 ValueError(조용히 넘어가지 않음)."""
    data = data or {}

    # 1) node 좌표 표
    table = {}
    nodes = data.get('nodes', {}) or {}
    if not isinstance(nodes, dict):
        raise ValueError('nodes는 nodeId → {x, y, theta, mapId} 사전')
    for node_id, pos in nodes.items():
        if not isinstance(pos, dict) or 'x' not in pos or 'y' not in pos:
            raise ValueError(f'node {node_id}: x·y 필요')
        values = [float(pos['x']), float(pos['y']), float(pos.get('theta', 0.0))]
        if not all(math.isfinite(v) for v in values):
            raise ValueError(f'node {node_id}: 유한한 수가 아님')
        table[str(node_id)] = NavTarget(*values, str(pos.get('mapId', default_map_id)))

    # 2) actionType → 서비스
    action_map = dict(DEFAULT_ACTION_MAP)
    extra = data.get('action_map', {}) or {}
    if not isinstance(extra, dict) or not all(isinstance(k, str) and isinstance(v, str) for k, v in extra.items()):
        raise ValueError('action_map은 actionType → 서비스 이름(문자열) 사전')
    action_map.update(extra)

    return ConnectorSettings(table, action_map)


def load_settings(path: str, default_map_id: str) -> ConnectorSettings:
    """파일 경로에서 읽는다. 빈 경로면 기본값(node 표 없음)."""
    if not path:
        return parse_settings({}, default_map_id)
    with open(path, encoding='utf-8') as f:
        return parse_settings(yaml.safe_load(f), default_map_id)
