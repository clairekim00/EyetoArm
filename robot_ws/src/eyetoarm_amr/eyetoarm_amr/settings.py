"""연결부 설정 파일(YAML) 읽기: node 좌표 표(가안)와 actionType → 동작 대응(EX-02). ROS에 의존하지 않는다."""
from __future__ import annotations

import math
from dataclasses import dataclass, field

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
    dock_ids: dict[str, str] = field(default_factory=dict)   # nodeId → Nav2 dock_id 덮어쓰기(BA-04, 없으면 nodeId 그대로)
    zone_of_node: dict[str, str] = field(default_factory=dict)   # nodeId → 교대 구역 zone_id(§6.3, 가안)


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

    # 3) nodeId → dock_id 덮어쓰기(dock_mode nav2에서 씀, 값 확인은 docking.DockConfig)
    dock_ids = data.get('dock_ids', {}) or {}
    if not isinstance(dock_ids, dict) or not all(isinstance(k, str) and isinstance(v, str) for k, v in dock_ids.items()):
        raise ValueError('dock_ids는 nodeId → dock_id(문자열) 사전')

    # 4) 교대 구역 표: zone_id → [nodeId, ...]
    zone_of_node = parse_zone_table(data.get('zone_lock', {}) or {})

    return ConnectorSettings(table, action_map, dock_ids=dict(dock_ids), zone_of_node=zone_of_node)


def parse_zone_table(section: dict) -> dict[str, str]:
    """`zone_lock: {zones: {zone_id: [nodeId, ...]}}` → nodeId → zone_id.

    교대 구역 하나에 node 여럿(구역 node 목록)과 자리마다 구역 하나(12/2 안건 23)를 같은 형식으로 담는다.
    node 하나가 두 구역에 들거나 이름이 비면 ValueError.
    """
    if not isinstance(section, dict):
        raise ValueError('zone_lock은 사전')
    zones = section.get('zones', {}) or {}
    if not isinstance(zones, dict):
        raise ValueError('zone_lock.zones는 zone_id → nodeId 목록 사전')

    zone_of_node: dict[str, str] = {}
    for zone_id, nodes in zones.items():
        if not isinstance(zone_id, str) or not zone_id:
            raise ValueError(f'zone_id가 비었거나 문자열이 아님: {zone_id!r}')
        if not isinstance(nodes, list) or not nodes:
            raise ValueError(f'구역 {zone_id}: nodeId 목록이 필요')
        for node_id in nodes:
            if not isinstance(node_id, str) or not node_id:
                raise ValueError(f'구역 {zone_id}: nodeId가 비었거나 문자열이 아님: {node_id!r}')
            if node_id in zone_of_node:
                raise ValueError(f'node {node_id}가 두 구역({zone_of_node[node_id]}, {zone_id})에 있음')
            zone_of_node[node_id] = zone_id
    return zone_of_node


def load_settings(path: str, default_map_id: str) -> ConnectorSettings:
    """파일 경로에서 읽는다. 빈 경로면 기본값(node 표 없음)."""
    if not path:
        return parse_settings({}, default_map_id)
    with open(path, encoding='utf-8') as f:
        return parse_settings(yaml.safe_load(f), default_map_id)
