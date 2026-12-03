"""VDA `instantActions` 처리: `stopCharging`·`cancelOrder` 두 가지만 받는다. ROS·MQTT에 의존하지 않는다(단위시험 대상).

받는 범위(A 결정 2026-12-02 「가」, 12/2 안건 13): `stopCharging`(배터리 노드 `battery/stop_charging`, order의
같은 이름 동작과 같은 서비스)과 `cancelOrder`(OrderRunner.cancel). 그 밖의 actionType은 FAILED +
`INVALID_INSTANT_ACTION`(VDA5050_EN.md 6.2.1)으로 거부한다.

상태(6.6.9): 받은 instant action마다 `instantActionStates`에 actionState 하나를 남기고 진행에 따라 바꾼다.
바뀔 때마다 on_change(= state 보내기, VDA 6.6.4 사건 목록의 `instantActionStates` 변화).
"""
from __future__ import annotations

import copy
import threading
from typing import Callable

from eyetoarm_amr import vda_messages as vm
from eyetoarm_amr.order_runner import OrderRunner, Outcome

STOP_CHARGING = 'stopCharging'
CANCEL_ORDER = 'cancelOrder'
SUPPORTED = (STOP_CHARGING, CANCEL_ORDER)
# VDA는 「재시작이나 clearInstantActions까지 남김」이지만 clearInstantActions는 범위 밖이라 끝없이 늘지 않게
# 끝난(FINISHED·FAILED) 것부터 오래된 순으로 버린다(이 프로젝트 상한, 가안).
MAX_INSTANT_STATES = 100
# 받은 actionId 기억 상한(#551). 상태 목록에서 지운 id가 다시 와도 중복으로 거르도록 상태 상한보다 크게 둔다(가안).
# 넘으면 가장 오래 받은 id부터 잊는다.
MAX_SEEN_ACTION_IDS = 1000


class InstantActions:
    """instant action을 받아 실행하고 `instantActionStates`를 들고 있는다."""

    def __init__(self, runner: OrderRunner, run_action: Callable[[str, str, dict], Outcome],
                 stop_charging_service: str, on_change: Callable[[], None],
                 start_thread: Callable[[Callable[[], None]], None]):
        """run_action: 동작 서비스 부르기(order와 같은 함수). start_thread: 오래 걸리는 서비스 호출을 띄우는 함수."""
        self._runner = runner
        self._run_action = run_action
        self._stop_charging_service = stop_charging_service
        self._on_change = on_change
        self._start = start_thread
        self._lock = threading.Lock()
        self._states: list[dict] = []
        self._seen_ids: dict[str, None] = {}     # 받은 actionId(넣은 순서 유지, 상한 MAX_SEEN_ACTION_IDS)

    # ── 조회 ─────────────────────────────────────────────────────────
    def states(self) -> list[dict]:
        """state의 `instantActionStates` 사본."""
        with self._lock:
            return copy.deepcopy(self._states)

    # ── 받기 ─────────────────────────────────────────────────────────
    def receive(self, msg) -> None:
        """`instantActions` 메시지 하나. action마다 받거나 거부하고, 바뀐 상태를 보낸다."""
        # 1) 머리 검사: 틀리면 action 하나도 실행하지 않음
        try:
            actions = vm.check_instant_actions_message(msg)
        except vm.InstantActionError as exc:
            refs = [('topic', 'instantActions')]
            if isinstance(msg, dict) and vm._is_int(msg.get('headerId')):
                refs.append(('headerId', str(msg['headerId'])))
            self._runner.add_error(vm.make_error(vm.VALIDATION_FAILURE, 'WARNING', str(exc), refs))
            self._on_change()
            return

        # 2) action마다(목록 차례대로)
        for act in actions:
            self._receive_one(act)

    def _receive_one(self, act) -> None:
        """action 하나: 형·종류·actionId 중복을 보고 거부하거나 실행을 시작한다."""
        problem = vm.check_instant_action(act)
        action_id = act.get('actionId') if isinstance(act, dict) and isinstance(act.get('actionId'), str) else ''
        if not problem and act['actionType'] not in SUPPORTED:
            problem = f'지원하지 않는 instant action {act["actionType"]!r}(받는 것: {", ".join(SUPPORTED)})'
        if not problem and self._known(action_id):
            problem = f'actionId {action_id!r}는 이미 받음'

        # 1) 거부: FAILED 상태(actionId를 알 때)와 INVALID_INSTANT_ACTION
        if problem:
            if action_id and not self._known(action_id):
                self._add_state(act, 'FAILED', problem)
            refs = [('actionId', action_id)] if action_id else [('topic', 'instantActions')]
            self._runner.add_error(vm.make_error(vm.INVALID_INSTANT_ACTION, 'WARNING', problem, refs))
            self._on_change()
            return

        # 2) 받음: 지난 INVALID_INSTANT_ACTION은 보고 기간 끝(「새 instant action을 받을 때까지」)
        self._runner.drop_errors(vm.INVALID_INSTANT_ACTION)
        params = {p['key']: p['value'] for p in act.get('actionParameters', [])}
        if act['actionType'] == STOP_CHARGING:
            self._stop_charging(act, params)
        else:
            self._cancel_order(act, params)

    # ── stopCharging ─────────────────────────────────────────────────
    def _stop_charging(self, act: dict, params: dict) -> None:
        """RUNNING으로 두고 배터리 서비스를 다른 스레드에서 부른다. 결과로 FINISHED·FAILED."""
        action_id = act['actionId']
        self._add_state(act, 'RUNNING')
        self._on_change()

        def call():
            """서비스 호출(예외도 실패로 보고)."""
            try:
                outcome = self._run_action(self._stop_charging_service, STOP_CHARGING, params)
            except Exception as exc:
                outcome = Outcome(False, f'{type(exc).__name__}: {exc}')

            if outcome.ok:
                self._set_state(action_id, 'FINISHED', outcome.detail or None)
            else:
                # VDA 6.2.3.2: 충전을 멈추지 못하면 FAILED이고 오류도 함께 낸다(오류 이름은 order 동작 실패와 같은 이름)
                self._set_state(action_id, 'FAILED', outcome.detail)
                self._runner.add_error(vm.make_error(vm.ACTION_FAILED, 'WARNING',
                                                     f'stopCharging 실패: {outcome.detail}', [('actionId', action_id)]))
            self._on_change()

        try:
            self._start(call)
        except Exception as exc:                  # 스레드를 못 띄우면 그 자리에서 실패로 보고
            self._set_state(action_id, 'FAILED', f'실행 못 함 {type(exc).__name__}: {exc}')
            self._on_change()

    # ── cancelOrder ──────────────────────────────────────────────────
    def _cancel_order(self, act: dict, params: dict) -> None:
        """OrderRunner에 취소를 건다. 못 걸면 FAILED + NO_ORDER_TO_CANCEL, 걸면 RUNNING → order가 멈춘 뒤 FINISHED."""
        action_id = act['actionId']
        order_id = params.get('orderId')
        if order_id is not None and not isinstance(order_id, str):
            self._add_state(act, 'FAILED', 'orderId 매개변수는 문자열')
            self._runner.add_error(vm.make_error(vm.INVALID_INSTANT_ACTION, 'WARNING', 'cancelOrder orderId는 문자열',
                                                 [('actionId', action_id)]))
            self._on_change()
            return

        # 1) 먼저 RUNNING을 넣어 둔다: 취소가 바로 끝나 on_done이 먼저 불려도 FINISHED로 바뀔 자리가 있게
        self._add_state(act, 'RUNNING')
        why = self._runner.cancel(order_id, lambda cancelled_id: self._cancel_finished(action_id, cancelled_id))
        if why:
            # 2) 취소할 order 없음(6.1.3.2)
            self._set_state(action_id, 'FAILED', why)
            self._runner.add_error(vm.make_error(vm.NO_ORDER_TO_CANCEL, 'WARNING', why, [('actionId', action_id)]))
        self._on_change()

    def _cancel_finished(self, action_id: str, cancelled_id: str) -> None:
        """order 실행 스레드가 멈춘 뒤 부름: cancelOrder FINISHED. cancelled_id는 취소를 받아들일 때의 orderId(#551)."""
        self._set_state(action_id, 'FINISHED', cancelled_id + ' 취소됨')
        self._on_change()

    # ── 상태 목록 ────────────────────────────────────────────────────
    def _known(self, action_id: str) -> bool:
        """이미 받은 actionId인지(상태 목록에서 지운 것도 기억 상한 안이면 받은 것으로 봄, #551)."""
        with self._lock:
            return action_id in self._seen_ids

    def _add_state(self, act: dict, status: str, result: str | None = None) -> None:
        """actionState 하나를 더한다(상한을 넘으면 오래된 끝난 것부터 버림)."""
        st = {'actionId': act['actionId'], 'actionStatus': status}
        if isinstance(act.get('actionType'), str):
            st['actionType'] = act['actionType']
        if isinstance(act.get('actionDescriptor'), str):
            st['actionDescriptor'] = act['actionDescriptor']
        if result is not None:
            st['actionResult'] = result

        with self._lock:
            self._states.append(st)
            self._seen_ids[act['actionId']] = None
            while len(self._seen_ids) > MAX_SEEN_ACTION_IDS:
                del self._seen_ids[next(iter(self._seen_ids))]
            while len(self._states) > MAX_INSTANT_STATES:
                done = next((i for i, s in enumerate(self._states) if s['actionStatus'] in ('FINISHED', 'FAILED')), None)
                if done is None:
                    break
                del self._states[done]

    def _set_state(self, action_id: str, status: str, result: str | None = None) -> None:
        """actionState 하나의 상태·결과를 바꾼다."""
        with self._lock:
            for st in self._states:
                if st['actionId'] == action_id:
                    st['actionStatus'] = status
                    if result is not None:
                        st['actionResult'] = result
