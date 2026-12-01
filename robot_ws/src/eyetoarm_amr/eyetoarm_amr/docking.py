"""VDA `pick`·`drop` 앞뒤에 Nav2 도킹(`dock_robot`)·도킹 풀기(`undock_robot`)를 끼운다. ROS에 의존하지 않는다.

B 협업 요청 BA-01 회신(B 요청서 §9.2, 로봇 실행 상세설계 §4.3·§6.2, #522):
- `pick` 차례: `dock_robot`(그 파레트의 dock_id) → 성공하면 도킹 신호(`dock/state`)에 파레트 이름 → 들기 노드 `pick`.
  들기 노드는 `dock_check: topic`으로 그 신호를 보고서야 붙인다.
- `drop` 차례: 들기 노드 `drop` → 도킹 신호 풂(빈 문자열) → `undock_robot` → 다음 node.
- `dock_robot` 실패(성공 아님·오류 코드·시간 초과)는 붙이기 전 실패다. 그 `pick` 동작을 실패로 끝낸다(오류 이름은
  order_runner의 `ACTION_FAILED`, 설명에 Nav2 `error_code`). 자동 재시도 1회 대상이다(§5.2 D8).
- `undock_robot` 실패는 파레트를 내려놓은 뒤라 사용자 확인 대상이다(D8, 붙인 뒤 주행 실패와 같은 쪽).
  `drop` 동작을 실패로 끝내고 이유를 남긴다.
- `dock_mode: none`(기본)이면 아무것도 끼우지 않는다(지금 동작 그대로, B의 Nav2 도킹 서버 연결 전).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable

from eyetoarm_amr.order_runner import Outcome, valid_load_id

DOCK_MODES = ('none', 'nav2')
PICK_TYPE = 'pick'
DROP_TYPE = 'drop'


@dataclass(frozen=True)
class DockConfig:
    """도킹 방식과 loadId → dock_id 표."""

    mode: str = 'none'                                   # 'none' | 'nav2'
    dock_ids: dict[str, str] = field(default_factory=dict)   # 가안: 표에 없으면 loadId(파레트 이름) 그대로

    def __post_init__(self):
        """모르는 방식이나 비어 있는 이름은 설정 오류."""
        if self.mode not in DOCK_MODES:
            raise ValueError(f'dock_mode는 {DOCK_MODES} 가운데 하나: {self.mode!r}')
        for load_id, dock_id in self.dock_ids.items():
            if not valid_load_id(load_id) or not isinstance(dock_id, str) or not dock_id.strip():
                raise ValueError(f'dock_ids 항목이 잘못됨: {load_id!r} → {dock_id!r}')

    def dock_id_for(self, load_id: str) -> str:
        """그 파레트의 dock_id."""
        return self.dock_ids.get(load_id, load_id)


def check_lift_dock_mode(dock_mode: str, dock_check: str) -> None:
    """들기 노드 설정 확인: nav2 도킹이면 도킹 확인은 반드시 토픽 방식(조용히 거리 가안으로 돌지 않게)."""
    if dock_mode not in DOCK_MODES:
        raise ValueError(f'dock_mode는 {DOCK_MODES} 가운데 하나: {dock_mode!r}')
    if dock_mode == 'nav2' and dock_check != 'topic':
        raise ValueError(f"dock_mode nav2에서는 dock_check가 'topic'이어야 함(지금 {dock_check!r})")


@dataclass
class DockPorts:
    """밖과 닿는 함수(ROS 액션·토픽, 시험에서 가짜)."""

    dock: Callable[[str], Outcome]        # dock_id → dock_robot 결과
    undock: Callable[[], Outcome]         # undock_robot 결과
    announce: Callable[[str], None]       # 도킹 신호: 도킹된 파레트 이름, 빈 문자열이면 도킹 아님


RunAction = Callable[[str, str, dict], Outcome]


def with_docking(run_action: RunAction, cfg: DockConfig, ports: DockPorts | None) -> RunAction:
    """run_action(서비스, actionType, 매개변수)에 도킹을 끼운 함수. none 방식이면 run_action 그대로."""
    if cfg.mode == 'none':
        return run_action
    if ports is None:
        raise ValueError('dock_mode nav2에는 도킹 함수(DockPorts)가 필요함')

    def run(service: str, action_type: str, params: dict) -> Outcome:
        """pick 앞에 도킹, drop 뒤에 도킹 풀기."""
        if action_type == PICK_TYPE:
            return _pick(service, action_type, params)
        if action_type == DROP_TYPE:
            return _drop(service, action_type, params)
        return run_action(service, action_type, params)

    def _pick(service: str, action_type: str, params: dict) -> Outcome:
        """도킹 → 도킹 신호 → 들기 pick."""
        load_id = params.get('loadId')
        if not valid_load_id(load_id):
            return Outcome(False, f'도킹할 파레트(loadId)가 없거나 잘못됨: {load_id!r}, 도킹·붙이기 안 함')

        # 1) dock_robot(실패면 붙이기 전 실패)
        dock_id = cfg.dock_id_for(load_id)
        docked = ports.dock(dock_id)
        if not docked.ok:
            return Outcome(False, f'dock_robot {dock_id} 실패(붙이기 전): {docked.detail}')

        # 2) 들기 노드가 볼 도킹 신호
        ports.announce(load_id)

        # 3) 붙이기·올림
        return run_action(service, action_type, params)

    def _drop(service: str, action_type: str, params: dict) -> Outcome:
        """들기 drop → 도킹 신호 풂 → undock_robot."""
        # 1) 내림·떼기(실패면 도킹 풀지 않고 그대로 보고)
        dropped = run_action(service, action_type, params)
        if not dropped.ok:
            return dropped

        # 2) 도킹 신호 풂(떨어진 파레트에 다시 붙지 않게)
        ports.announce('')

        # 3) undock_robot(실패면 사용자 확인 대상)
        undocked = ports.undock()
        if not undocked.ok:
            return Outcome(False, f'내림·뗌은 끝, undock_robot 실패(사용자 확인, D8): {undocked.detail}')
        return Outcome(True, f'{dropped.detail}; 도킹 풂'.lstrip('; '))

    return run
