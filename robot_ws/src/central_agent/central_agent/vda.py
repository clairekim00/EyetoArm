"""E 작업(Task) → VDA 5050 3.0.0 `order` JSON. ROS·MQTT 없이 순수 함수(단위 시험 대상).

작업계획 12/5 `vda.py` 중 order 만들기만 먼저(2026-12-02). state 읽기·성공 판정은 12/5.
- `MOVE_PALLET`: 출발 node(`pick`) → edge → 도착 node(`drop`), blockingType HARD(EA-04 A 회신).
  `pick`·`drop`의 actionParameters에 `loadId` = 파레트의 Gazebo 모델 이름(EA-04 A 보탬).
  로봇 쪽은 loadId가 없거나 영문·숫자·_ 밖의 글자가 있으면 order를 INVALID_ORDER_ACTION으로 거부한다.
- `CHARGE`: 충전 자리 node 하나에 `startCharging`. `GO_TO`: 도착 node 하나, action 없음.
- nodeId는 자리의 `vda_node_id`(D 답: slot_id 그대로로 바꿀 예정). 좌표(nodePosition)는 넣지 않고
  로봇 쪽 node 표를 쓴다(E 자리 좌표는 아직 임시).
"""
from __future__ import annotations

import datetime as dt
from dataclasses import dataclass, field

from central_agent.config import is_valid_load_id
from central_agent.model import Task, TaskKind, World

VDA_VERSION = '3.0.0'

# EX-02 결론: VDA 3.0.0 사전 정의 이름. 다르게 정해지면 설정으로 바꿈.
DEFAULT_ACTION_TYPES = {'pick': 'pick', 'drop': 'drop', 'charge': 'startCharging'}


class OrderBuildError(ValueError):
    """order를 만들 수 없음(설정·작업 내용이 틀림). 보내지 않고 기록한다."""


@dataclass(frozen=True)
class OrderHeader:
    """모든 order 머리에 들어가는 값. serial_number는 작업을 맡은 로봇."""
    manufacturer: str
    serial_number: str
    action_types: dict[str, str] = field(default_factory=lambda: dict(DEFAULT_ACTION_TYPES))


def iso_timestamp(wall_s: float) -> str:
    """벽시계 초 → VDA `timestamp`(ISO8601 UTC, 밀리초, 끝 Z). 로봇 쪽과 같은 형식."""
    t = dt.datetime.fromtimestamp(wall_s, tz=dt.timezone.utc)
    return t.strftime('%Y-%m-%dT%H:%M:%S.') + f'{t.microsecond // 1000:03d}Z'


def _action(order_id: str, name: str, action_type: str, params: dict[str, str] | None = None) -> dict:
    act = {'actionId': f'{order_id}/{name}', 'actionType': action_type, 'blockingType': 'HARD'}
    if params:
        act['actionParameters'] = [{'key': k, 'value': v} for k, v in params.items()]
    return act


def _node(world: World, slot_id: str, seq: int, actions: list[dict]) -> dict:
    slot = world.slots.get(slot_id)
    if slot is None:
        raise OrderBuildError(f'없는 자리 {slot_id!r}')
    return {'nodeId': slot.vda_node_id, 'sequenceId': seq, 'released': True, 'actions': actions}


def load_id_of(world: World, pallet_id: str) -> str:
    """파레트의 VDA loadId. 설정에 없으면 pallet_id. 로봇 쪽 규칙에 맞지 않으면 OrderBuildError."""
    pallet = world.pallets.get(pallet_id)
    if pallet is None:
        raise OrderBuildError(f'없는 파레트 {pallet_id!r}')
    load_id = pallet.load_id or pallet.pallet_id
    if not is_valid_load_id(load_id):
        raise OrderBuildError(f'{pallet_id}: loadId {load_id!r}는 영문·숫자·_만')
    return load_id


def build_order(world: World, task: Task, header: OrderHeader, header_id: int, timestamp: str) -> dict:
    """작업 하나의 `order`. task.order_id·robot은 tasks.dispatch가 채운 뒤에 부른다."""
    if not task.order_id:
        raise OrderBuildError(f'{task.task_id}: order_id 없음(dispatch 전)')
    at = header.action_types
    oid = task.order_id

    if task.kind == TaskKind.MOVE_PALLET:
        load = {'loadId': load_id_of(world, task.pallet_id)}
        start = _node(world, task.from_slot, 0, [_action(oid, 'pick', at['pick'], load)])
        end = _node(world, task.to_slot, 2, [_action(oid, 'drop', at['drop'], load)])
        nodes = [start, end]
        edges = [{'edgeId': f'{start["nodeId"]}-{end["nodeId"]}', 'sequenceId': 1,
                  'released': True, 'startNodeId': start['nodeId'], 'endNodeId': end['nodeId'],
                  'actions': []}]
    elif task.kind == TaskKind.CHARGE:
        nodes = [_node(world, task.to_slot, 0, [_action(oid, 'charge', at['charge'])])]
        edges = []
    elif task.kind == TaskKind.GO_TO:
        nodes = [_node(world, task.to_slot, 0, [])]
        edges = []
    else:
        raise OrderBuildError(f'{task.task_id}: 모르는 작업 종류 {task.kind!r}')

    return {
        'headerId': header_id,
        'timestamp': timestamp,
        'version': VDA_VERSION,
        'manufacturer': header.manufacturer,
        'serialNumber': header.serial_number,
        'orderId': oid,
        'orderUpdateId': 0,          # 갱신 안 씀(EA-04). 재시도는 새 orderId
        'nodes': nodes,
        'edges': edges,
    }
