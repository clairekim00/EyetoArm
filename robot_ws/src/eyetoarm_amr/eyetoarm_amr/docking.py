"""VDA `pick`·`drop` 앞뒤에 Nav2 도킹(`dock_robot`)·도킹 풀기(`undock_robot`)를 끼운다. ROS에 의존하지 않는다.

B 협업 요청 BA-01 회신(B 요청서 §9.2, 로봇 실행 상세설계 §4.3·§6.2, #522):
- `pick` 차례: `dock_robot`(그 `pick`이 붙은 node의 dock_id) → 성공하면 도킹 신호(`dock/state`)에 파레트 이름 →
  들기 노드 `pick`. 들기 노드는 `dock_check: topic`으로 그 신호를 보고서야 붙인다.
- `drop` 차례: 들기 노드 `drop` → 도킹 신호 풂(빈 문자열) → `undock_robot` → 다음 node.
- `dock_robot` 실패(성공 아님·오류 코드·시간 초과)는 붙이기 전 실패다. 그 `pick` 동작을 실패로 끝낸다(오류 이름은
  order_runner의 `ACTION_FAILED`, 설명에 Nav2 `error_code`). 자동 재시도 1회 대상이다(§5.2 D8).
- `dock_mode: none`(기본)이면 아무것도 끼우지 않는다(지금 동작 그대로, B의 Nav2 도킹 서버 연결 전).

B 요청 BA-04(A 결정 2026-12-02, #540): `dock_id` = 그 `pick`이 붙은 VDA node의 `nodeId`(D `layout.yaml`
`vda_node_id`, B `config/nav2/docks.yaml`과 같은 이름). 파레트는 자리를 옮겨 다니므로 도킹 위치는 자리마다 고정이다.
설정 `dock_ids`(nodeId → dock_id)는 이름이 다를 때만 쓰는 덮어쓰기다. `loadId`는 붙일 파레트를 고르는 데만 쓴다.

B 요청 BA-05(A 결정 2026-12-02, #540): `undock_robot`이 실패하면 한 번만 다시 부른다(로봇은 직선 후진만 함).
그래도 실패하면 `drop`을 실패로 끝내고(내림·뗌은 끝, 사용자 확인, D8) 로봇을 「파레트 밑에 있음」으로 표시한다
(UnderPallet). 그 동안 새 `order`는 거부한다(파레트 밑에서 돌면 다리에 닿음, B 상세설계 §4.3).

도킹 뒤 들기·내리기 실패(A 결정 2026-12-02 「나」, #551). 붙음 여부는 실패 설명 문자열이 아니라 들기 노드
상태(`lift/load_state`의 `attached`)를 DockPorts.attached로 읽어 정한다.
- `pick` 실패, 파레트가 붙지 않음: 도킹 신호 풂 → `undock_robot`(한 번 재시도, 두 번 실패면 파레트 밑) → pick 실패.
  설명에 「붙이기 전」을 넣는다(E는 붙이기 전 실패만 자동 재시도).
- `pick` 실패, 붙었거나 붙음 여부를 모름: 움직이지 않고 파레트 밑 표시, 도킹 신호는 그대로.
- `drop` 실패: 움직이지 않고 파레트 밑 표시.

충전소 도킹(B 요청 BA-07 수락, A 결정 2026-12-03 「ㄱ」, #558). 충전소도 같은 도킹 서버로 앞으로 들어간다.
- `startCharging` 차례: `dock_robot`(그 action이 붙은 node의 dock_id, BA-04 규칙) → 성공하면 충전 서비스.
  도킹하면 「충전소에 도킹해 있음」(ChargerDock)으로 기억한다. 이미 그 충전소에 도킹해 있으면 다시 도킹하지 않는다.
  node가 없거나 `dock_robot`이 실패하면 충전하지 않고 `startCharging` 실패. 파레트 밑 표시는 하지 않는다
  (충전소는 로봇이 밑으로 들어가는 구조가 아님).
- 충전 서비스 실패: `undock_robot`(2회까지) 하고 실패. 빠져나오기도 실패면 「도킹해 있음」을 그대로 둔다.
- 빠져나오기: 도킹해 있는 동안 새 order가 로봇을 움직이기 전(주행 앞, OrderRunner Ports.before_drive)과
  pick의 `dock_robot` 앞에 `undock_robot`(2회까지). 두 번 실패면 그 order를 실패로 끝낸다(CHARGER_UNDOCK_FAILED).
  새 order는 막지 않으므로 다음 order에서 다시 시도한다. instant action `stopCharging`은 충전만 멈추고 빠져나오지 않는다.
"""
from __future__ import annotations

import copy
import threading
from dataclasses import dataclass, field
from typing import Callable

from eyetoarm_amr import vda_messages as vm
from eyetoarm_amr.order_runner import Outcome, valid_load_id

DOCK_MODES = ('none', 'nav2')
PICK_TYPE = 'pick'
DROP_TYPE = 'drop'
START_CHARGING_TYPE = 'startCharging'
UNDOCK_TRIES = 2                 # 처음 한 번 + 자동 재시도 한 번(BA-05, A 결정 2026-12-02)
# 이 프로젝트가 정한 오류 이름(VDA5050_EN.md 6.6.5.4 표에 로봇이 파레트 밑에 갇힌 경우에 맞는 미리 정한 이름이 없음)
UNDER_PALLET = 'UNDER_PALLET'
CLEAR_HINT = '로봇이 파레트 밑에서 빠져나왔는지 사람이 확인한 뒤 연결부 서비스 clear_under_pallet(std_srvs/Trigger)를 부름'
# 충전소에서 빠져나오지 못해 새 order를 시작하지 못함(#558). UNDER_PALLET처럼 VDA5050_EN.md 6.6.5.4 표에 맞는 미리 정한
# 이름이 없어 이 프로젝트가 정한 이름. 수준 CRITICAL: VDA 6.6.5.1·errorLevel 정의 「지금 order는 이어 갈 수 없지만 새 order는
# 받을 수 있음」. 다음 order에서 다시 빠져나오기를 시도하므로 새 order를 막는 FATAL(UNDER_PALLET)과 다르다.
CHARGER_UNDOCK_FAILED = 'CHARGER_UNDOCK_FAILED'


@dataclass(frozen=True)
class DockConfig:
    """도킹 방식과 nodeId → dock_id 덮어쓰기 표(BA-04)."""

    mode: str = 'none'                                   # 'none' | 'nav2'
    dock_ids: dict[str, str] = field(default_factory=dict)   # 표에 없으면 nodeId 그대로(BA-04)

    def __post_init__(self):
        """모르는 방식이나 비어 있는 이름은 설정 오류."""
        if self.mode not in DOCK_MODES:
            raise ValueError(f'dock_mode는 {DOCK_MODES} 가운데 하나: {self.mode!r}')
        for node_id, dock_id in self.dock_ids.items():
            if not _name(node_id) or not _name(dock_id):
                raise ValueError(f'dock_ids 항목이 잘못됨: {node_id!r} → {dock_id!r}')

    def dock_id_for(self, node_id: str) -> str:
        """그 자리(node)의 dock_id."""
        return self.dock_ids.get(node_id, node_id)


def _name(value) -> bool:
    """비어 있지 않은 문자열(앞뒤 공백 없음)인지."""
    return isinstance(value, str) and bool(value) and value == value.strip()


class UnderPallet:
    """「파레트 밑에 있음」 표시(BA-05). 빠져나오기가 두 번 실패하면 켜지고, 사용자가 확인 서비스로 끈다.

    켜져 있는 동안: 새 order는 거부(order_block), state `errors`에 FATAL 오류 하나(errors).
    FATAL을 고른 근거: VDA5050_EN.md 6.6.5.1 「FATAL = 사용자 개입이 필요하고 새 order를 받을 수 없음」
    (CRITICAL은 새 order를 받을 수 있음). E planner도 FATAL 로봇을 고장으로 보고 일을 주지 않는다.
    값은 메모리에만 둔다(연결부를 다시 켜면 풀림, #540 보고).
    """

    def __init__(self):
        """처음은 꺼짐."""
        self._lock = threading.Lock()
        self._error: dict | None = None

    @property
    def active(self) -> bool:
        """켜져 있는지."""
        with self._lock:
            return self._error is not None

    def mark(self, description: str, references: list[tuple[str, str]]) -> None:
        """켠다(이미 켜져 있으면 설명을 새것으로)."""
        err = vm.make_error(UNDER_PALLET, 'FATAL', description, references)
        err['errorHint'] = CLEAR_HINT
        with self._lock:
            self._error = err

    def clear(self) -> bool:
        """끈다. 켜져 있었으면 True."""
        with self._lock:
            was, self._error = self._error is not None, None
        return was

    def errors(self) -> list[dict]:
        """state `errors`에 더할 오류(꺼져 있으면 빈 목록)."""
        with self._lock:
            return [copy.deepcopy(self._error)] if self._error is not None else []

    def order_block(self) -> str:
        """새 order를 막는 이유(꺼져 있으면 '')."""
        with self._lock:
            if self._error is None:
                return ''
            return f'로봇이 파레트 밑에 있음(빠져나오기 실패), 사용자 확인 전 새 order 받지 않음: {self._error["errorDescription"]}'


class ChargerDock:
    """「충전소에 도킹해 있음」 기억(#558). 도킹 성공 때 켜고, 빠져나오기 성공 때 끈다. 메모리에만 둔다."""

    def __init__(self):
        """처음은 도킹 아님."""
        self._lock = threading.Lock()
        self._node_id = ''
        self._dock_id = ''

    @property
    def dock_id(self) -> str:
        """도킹해 있는 충전소의 dock_id(아니면 '')."""
        with self._lock:
            return self._dock_id

    @property
    def node_id(self) -> str:
        """도킹해 있는 충전소 자리의 nodeId(아니면 '')."""
        with self._lock:
            return self._node_id

    def remember(self, node_id: str, dock_id: str) -> None:
        """도킹함."""
        with self._lock:
            self._node_id, self._dock_id = node_id, dock_id

    def forget(self) -> None:
        """빠져나옴."""
        with self._lock:
            self._node_id, self._dock_id = '', ''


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
    node_id: Callable[[], str]            # 지금 실행하는 action이 붙은 nodeId(edge action이면 '', OrderRunner.action_node_id)
    under_pallet: UnderPallet             # 빠져나오기 두 번 실패, 붙은 채 들기 실패, 내리기 실패면 켬(BA-05, #551)
    # 들기 노드가 알린 붙음 상태: True 붙음(어느 파레트든), False 붙지 않음, None 모름(상태를 못 받음·해석 실패).
    # 넣지 않으면 늘 모름 → 들기 실패 때 움직이지 않는 쪽(#551)
    attached: Callable[[], bool | None] = lambda: None
    charger: ChargerDock = field(default_factory=ChargerDock)   # 충전소에 도킹해 있는지(#558)


RunAction = Callable[[str, str, dict], Outcome]


def _undock_tries(ports: DockPorts) -> tuple[bool, list[str]]:
    """undock_robot: 실패하면 한 번만 다시(직선 후진만, BA-05). (성공 여부, 실패 설명들)."""
    failures = []
    for _ in range(UNDOCK_TRIES):
        try:
            undocked = ports.undock()
        except Exception as exc:                  # 예외도 실패: 로봇은 파레트 밑일 수 있으니 표시를 건너뛰지 않음
            undocked = Outcome(False, f'undock_robot 예외 {type(exc).__name__}: {exc}')
        if undocked.ok:
            return True, failures
        failures.append(undocked.detail)
    return False, failures


def _leave_charger(ports: DockPorts) -> tuple[bool, str]:
    """충전소에 도킹해 있으면 빠져나온다(2회까지). (빠져나왔거나 도킹 아님, 실패 설명). 성공하면 기억을 지운다."""
    dock_id = ports.charger.dock_id
    if not dock_id:
        return True, ''
    undocked, failures = _undock_tries(ports)
    if not undocked:
        return False, f'충전소 {dock_id}에서 undock_robot {UNDOCK_TRIES}회 실패: {" / ".join(failures)}'
    ports.charger.forget()
    return True, ''


def charger_before_drive(cfg: DockConfig, ports: DockPorts | None) -> Callable[[str], dict | None]:
    """OrderRunner Ports.before_drive에 넣을 함수: 주행 앞에 충전소에서 빠져나온다(#558).

    돌려주는 함수는 실패면 VDA 오류(CHARGER_UNDOCK_FAILED, CRITICAL, 참조 충전소 nodeId), 아니면 None.
    none 방식이면 늘 None(지금 동작 그대로).
    """
    if cfg.mode == 'none' or ports is None:
        return lambda _node_id: None

    def before_drive(node_id: str) -> dict | None:
        """node_id로 주행하기 전."""
        charger_node = ports.charger.node_id
        left, why = _leave_charger(ports)
        if left:
            return None
        refs = [('nodeId', charger_node)] if charger_node else []
        return vm.make_error(CHARGER_UNDOCK_FAILED, 'CRITICAL',
                             f'{why}, {node_id}(으)로 출발하지 않음(다음 order에서 다시 시도)', refs)

    return before_drive


def with_docking(run_action: RunAction, cfg: DockConfig, ports: DockPorts | None) -> RunAction:
    """run_action(서비스, actionType, 매개변수)에 도킹을 끼운 함수. none 방식이면 run_action 그대로."""
    if cfg.mode == 'none':
        return run_action
    if ports is None:
        raise ValueError('dock_mode nav2에는 도킹 함수(DockPorts)가 필요함')

    def run(service: str, action_type: str, params: dict) -> Outcome:
        """pick 앞에 도킹, drop 뒤에 도킹 풀기, startCharging 앞에 충전소 도킹."""
        if action_type == PICK_TYPE:
            return _pick(service, action_type, params)
        if action_type == DROP_TYPE:
            return _drop(service, action_type, params)
        if action_type == START_CHARGING_TYPE:
            return _start_charging(service, action_type, params)
        return run_action(service, action_type, params)

    def _refs(params: dict) -> list[tuple[str, str]]:
        """파레트 밑 오류 참조: 지금 nodeId와 loadId(있을 때만)."""
        node_id = ports.node_id()
        refs = [('nodeId', node_id)] if node_id else []
        load_id = params.get('loadId')
        if isinstance(load_id, str) and load_id:
            refs.append(('loadId', load_id))
        return refs

    def _lift(service: str, action_type: str, params: dict) -> Outcome:
        """동작 서비스(들기 pick·drop, 충전 startCharging). 예외도 실패로 바꾼다(뒤따르는 파레트 밑·빠져나오기 처리를 건너뛰지 않게)."""
        try:
            return run_action(service, action_type, params)
        except Exception as exc:
            return Outcome(False, f'{action_type} 예외 {type(exc).__name__}: {exc}')

    def _attached() -> bool | None:
        """들기 노드 붙음 상태. 읽다가 예외면 모름(None)."""
        try:
            value = ports.attached()
        except Exception:                         # 읽기 실패는 「모름」으로 본다: 움직이지 않는 쪽으로 감
            return None
        return value if isinstance(value, bool) else None

    def _undock() -> tuple[bool, list[str]]:
        """undock_robot(2회까지, BA-05)."""
        return _undock_tries(ports)

    def _pick(service: str, action_type: str, params: dict) -> Outcome:
        """도킹 → 도킹 신호 → 들기 pick. 들기 실패면 붙음 상태에 따라 빠져나오거나 파레트 밑 표시(#551)."""
        load_id = params.get('loadId')
        if not valid_load_id(load_id):
            return Outcome(False, f'도킹할 파레트(loadId)가 없거나 잘못됨: {load_id!r}, 도킹·붙이기 안 함')
        node_id = ports.node_id()
        if not node_id:
            return Outcome(False, 'pick이 node에 붙어 있지 않아 도킹할 자리(dock_id = nodeId)를 모름, 도킹·붙이기 안 함')

        # 0) 충전소에 도킹해 있으면 먼저 빠져나옴(첫 node로 주행하지 않는 설정에서, #558)
        left, why = _leave_charger(ports)
        if not left:
            return Outcome(False, f'{why}, 파레트 도킹 안 함(붙이기 전)')

        # 1) dock_robot(dock_id = 그 자리 이름, 실패면 붙이기 전 실패)
        dock_id = cfg.dock_id_for(node_id)
        docked = ports.dock(dock_id)
        if not docked.ok:
            return Outcome(False, f'dock_robot {dock_id} 실패(붙이기 전): {docked.detail}')

        # 2) 들기 노드가 볼 도킹 신호
        ports.announce(load_id)

        # 3) 붙이기·올림
        picked = _lift(service, action_type, params)
        if picked.ok:
            return picked

        # 4) 붙었거나 모름: 움직이면 파레트를 끌거나 다리에 닿을 수 있음 → 그대로 두고 사용자 확인
        attached = _attached()
        if attached is not False:
            state = '붙음' if attached else '붙음 여부 모름'
            ports.under_pallet.mark(f'도킹 뒤 pick 실패, 파레트 {state}, 움직이지 않음: {picked.detail}',
                                    _refs(params))
            return Outcome(False, f'pick 실패(파레트 {state}, 움직이지 않음, 파레트 밑, 사용자 확인, D8): '
                                  f'{picked.detail}')

        # 5) 붙지 않음: 도킹 신호 풂 → 빠져나오기 → 붙이기 전 실패로 보고(자동 재시도 대상)
        ports.announce('')
        undocked, failures = _undock()
        if not undocked:
            why = ' / '.join(failures)
            ports.under_pallet.mark(f'pick 실패(파레트 붙지 않음) 뒤 undock_robot {UNDOCK_TRIES}회 실패, '
                                    f'로봇이 파레트 밑에 있음: {why}', _refs(params))
            return Outcome(False, f'pick 실패(파레트 붙지 않음): {picked.detail}; undock_robot {UNDOCK_TRIES}회 실패'
                                  f'(파레트 밑, 사용자 확인, D8): {why}')
        retried = f' (재시도 뒤 성공, 첫 실패: {failures[0]})' if failures else ''
        return Outcome(False, f'pick 실패(붙이기 전, 빠져나옴{retried}): {picked.detail}')

    def _drop(service: str, action_type: str, params: dict) -> Outcome:
        """들기 drop → 도킹 신호 풂 → undock_robot. drop 실패면 움직이지 않고 파레트 밑 표시(#551)."""
        # 1) 내림·떼기(실패면 도킹 풀지 않고 파레트 밑 표시, 사용자 확인)
        dropped = _lift(service, action_type, params)
        if not dropped.ok:
            ports.under_pallet.mark(f'도킹 중 drop 실패, 움직이지 않음: {dropped.detail}', _refs(params))
            return Outcome(False, f'drop 실패(움직이지 않음, 파레트 밑, 사용자 확인, D8): {dropped.detail}')

        # 2) 도킹 신호 풂(떨어진 파레트에 다시 붙지 않게)
        ports.announce('')

        # 3) undock_robot: 실패하면 한 번만 다시(직선 후진만, BA-05)
        undocked, failures = _undock()
        if not undocked:
            # 4) 두 번 모두 실패: 로봇은 파레트 밑에 그대로 → 새 order를 막고 사용자 확인(D8)
            why = ' / '.join(failures)
            ports.under_pallet.mark(f'undock_robot {UNDOCK_TRIES}회 실패, 로봇이 파레트 밑에 있음: {why}', _refs(params))
            return Outcome(False, f'내림·뗌은 끝, undock_robot {UNDOCK_TRIES}회 실패(파레트 밑, 사용자 확인, D8): {why}')

        retried = f' (재시도 뒤 성공, 첫 실패: {failures[0]})' if failures else ''
        return Outcome(True, f'{dropped.detail}; 도킹 풂{retried}'.lstrip('; '))

    def _start_charging(service: str, action_type: str, params: dict) -> Outcome:
        """충전소 dock_robot → 충전 서비스. 충전 실패면 빠져나옴(#558). 파레트 밑 표시는 하지 않는다."""
        node_id = ports.node_id()
        if not node_id:
            return Outcome(False, 'startCharging이 node에 붙어 있지 않아 도킹할 충전소(dock_id = nodeId)를 모름, 충전 안 함')
        dock_id = cfg.dock_id_for(node_id)

        # 1) 도킹(이미 그 충전소에 도킹해 있으면 건너뜀. 다른 충전소면 먼저 빠져나옴)
        if ports.charger.dock_id != dock_id:
            left, why = _leave_charger(ports)
            if not left:
                return Outcome(False, f'{why}, 충전소 {dock_id}에 도킹 안 함·충전 안 함')
            docked = ports.dock(dock_id)
            if not docked.ok:
                return Outcome(False, f'dock_robot {dock_id} 실패, 충전 안 함: {docked.detail}')
            ports.charger.remember(node_id, dock_id)

        # 2) 충전 서비스
        charged = _lift(service, action_type, params)
        if charged.ok:
            return charged

        # 3) 충전 실패: 빠져나옴(실패하면 「도킹해 있음」을 그대로 두고 다음 order 때 다시)
        left, why = _leave_charger(ports)
        if not left:
            return Outcome(False, f'충전 실패: {charged.detail}; {why}(충전소에 도킹해 있음)')
        return Outcome(False, f'충전 실패, 충전소에서 빠져나옴: {charged.detail}')

    return run
