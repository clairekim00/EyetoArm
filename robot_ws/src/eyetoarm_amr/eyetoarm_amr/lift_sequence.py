"""파레트 붙이기·들기 순서(A 로봇 실행 상세설계 §4.3, #506 Gazebo 확인 반영). ROS에 의존하지 않는다(단위시험 대상).

- pick(파레트): 도킹 확인 → 붙이기 → `pallet/<p>/state`로 붙음 확인 → 들기 판 올림 → 위치 확인
- drop(파레트): 들기 판 내림 → 위치 확인 → `pallet/<p>/detach` → 떨어짐 확인
- `lift/load_state`의 `lifted`(BA-02, #522): 붙음 확인 뒤 false → 올림 확인 뒤 true → 내리기 명령 때 false.
  외곽을 바꾸는 쪽(담당자 B)이 「들기 완료」를 이 값으로 안다. `attached`·`pallet_id` 뜻은 그대로다.

#506(Gazebo Harmonic 8.15) 확인 결과:
- DetachableJoint를 로봇 SDF에 넣으면 불러오는 순간 붙는다. 그래서 파레트마다 **처음 붙일 때는** 실행 중
  `entity/system/add`로 플러그인을 더하고(더하는 순간 붙음), 그 뒤에는 `pallet/<p>/attach` 토픽으로 다시 붙인다.
- `attach`는 거리와 상관없이 그 자리에서 붙인다 → 도킹 확인 뒤에만 붙인다(dock_check).
- 짐을 실으면 들기 판이 0.03 m 명령에 0.016 m까지만 올랐다 → 들기 관절 이득을 올려(#509, A 결정) 운반 중 0.0270~0.0286 m.
  올림 확인은 0.03 m ±5 mm(A 결정 2026-12-01, #512).
- state 문자열은 `attached`·`detached`(#506에서 둘 다 받음).
"""
from __future__ import annotations

import json
import threading
import time
from dataclasses import dataclass, field
from typing import Callable


@dataclass(frozen=True)
class LiftConfig:
    """들기 값. 시간 한도와 높이 기준은 「미정(가안)」."""

    pallets: tuple[str, ...] = ('pallet_bolt_a', 'pallet_bolt_b', 'pallet_nut')   # 가안: #506 모델 이름
    lift_up_m: float = 0.03                 # lift_joint 상한(model.sdf), §4.3
    lift_down_m: float = 0.0
    lift_tolerance_m: float = 0.005         # A 결정 2026-12-01(#512): 0.03 m ±5 mm(짐 실은 운반 중 0.0270~0.0286 m 측정)
    attach_timeout_s: float = 3.0           # 미정(가안)
    detach_timeout_s: float = 3.0           # 미정(가안)
    lift_timeout_s: float = 5.0             # 미정(가안): #474·#506에서 3 s 명령 뒤 확인
    attached_text: str = 'attached'
    detached_text: str = 'detached'

    def __post_init__(self):
        """파레트 이름은 토픽 한 단계로 쓰므로 비어 있거나 '/'·빈칸이 있으면 안 된다."""
        if not self.pallets or any(not valid_pallet_name(p) for p in self.pallets):
            raise ValueError(f'파레트 이름이 잘못됨: {self.pallets!r}')
        if not 0.0 < self.lift_tolerance_m < (self.lift_up_m - self.lift_down_m) / 2:
            raise ValueError('lift_tolerance_m은 0보다 크고 올림·내림 간격의 절반보다 작아야 함')


def valid_pallet_name(name) -> bool:
    """토픽 한 단계로 쓸 수 있는 이름인지(영문·숫자·_ 만)."""
    return isinstance(name, str) and bool(name) and all(c.isascii() and (c.isalnum() or c == '_') for c in name)


@dataclass(frozen=True)
class LiftResult:
    """pick·drop 결과."""

    ok: bool
    detail: str


@dataclass
class LiftIO:
    """밖과 닿는 함수(ROS·Gazebo, 시험에서 가짜)."""

    first_attach: Callable[[str], tuple[bool, str]]   # 처음 붙이기(entity/system/add), (요청 성공, 이유)
    publish_attach: Callable[[str], None]              # pallet/<p>/attach
    publish_detach: Callable[[str], None]              # pallet/<p>/detach
    publish_lift: Callable[[float], None]              # lift/cmd_pos
    dock_check: Callable[[str], tuple[bool, str]] = field(default=lambda p: (False, '도킹 확인 함수 없음'))


class LiftSequencer:
    """파레트 여러 개의 붙음 상태와 들기 판 하나를 다룬다(한 번에 파레트 하나만 붙임)."""

    def __init__(self, cfg: LiftConfig, io: LiftIO,
                 on_load_change: Callable[[str | None], None] = lambda p: None,
                 monotonic: Callable[[], float] = time.monotonic):
        """on_load_change(붙은 파레트 또는 None)는 붙은 파레트나 들림(lifted)이 바뀔 때마다."""
        self._cfg = cfg
        self._io = io
        self._on_load_change = on_load_change
        self._now = monotonic
        self._cond = threading.Condition()
        self._busy = threading.Lock()
        self._attached: dict[str, bool | None] = {p: None for p in cfg.pallets}   # None = 상태 못 받음
        self._plugin_added: set[str] = set()
        self._lift_pos: float | None = None
        self._lifted = False                     # 붙은 파레트를 올림 확인까지 마쳤는지(BA-02)

    # ── 입력 ─────────────────────────────────────────────────────────
    def on_pallet_state(self, pallet: str, text: str) -> None:
        """`pallet/<p>/state` 문자열 하나. 모르는 파레트·문자열은 무시."""
        value = text.strip()
        if pallet not in self._attached or value not in (self._cfg.attached_text, self._cfg.detached_text):
            return

        with self._cond:
            before = self._holding_locked()
            self._attached[pallet] = value == self._cfg.attached_text
            if self._attached[pallet]:
                self._plugin_added.add(pallet)          # 붙음을 받았으면 플러그인은 이미 있음
            after = self._holding_locked()
            if after != before:
                self._lifted = False                    # 붙은 파레트가 바뀌거나 떨어지면 들림도 풂
            self._cond.notify_all()
        if after != before:
            self._on_load_change(after)

    def on_lift_position(self, pos_m: float) -> None:
        """들기 판 관절 위치(joint_states의 lift_joint)."""
        with self._cond:
            self._lift_pos = pos_m
            self._cond.notify_all()

    def _holding_locked(self) -> str | None:
        """붙은 파레트(없으면 None). 잠금 쥔 채."""
        held = [p for p, a in self._attached.items() if a]
        return held[0] if held else None

    @property
    def holding(self) -> str | None:
        """지금 붙은 파레트."""
        with self._cond:
            return self._holding_locked()

    @property
    def lifted(self) -> bool:
        """붙은 파레트를 올림 확인까지 마쳤는지."""
        with self._cond:
            return self._lifted

    def load_state_json(self) -> str:
        """`lift/load_state`로 낼 JSON(attached, pallet_id, lifted)."""
        with self._cond:
            held = self._holding_locked()
            lifted = self._lifted and held is not None
        return json.dumps({'attached': held is not None, 'pallet_id': held, 'lifted': lifted})

    def _set_lifted(self, value: bool) -> None:
        """들림 값을 바꾸고, 바뀌었으면 알린다(알림은 잠금 밖에서)."""
        with self._cond:
            changed = self._lifted != value
            self._lifted = value
            held = self._holding_locked()
        if changed:
            self._on_load_change(held)

    # ── 기다리기 ──────────────────────────────────────────────────────
    def _lift_near(self, target: float) -> Callable[[], bool]:
        """들기 판이 target ± 허용 안인지 보는 함수."""
        tol = self._cfg.lift_tolerance_m
        return lambda: self._lift_pos is not None and abs(self._lift_pos - target) <= tol

    def _wait(self, predicate: Callable[[], bool], timeout_s: float) -> bool:
        """predicate가 참이 될 때까지 기다린다. 한도 안에 되면 True."""
        deadline = self._now() + timeout_s
        with self._cond:
            while not predicate():
                left = deadline - self._now()
                if left <= 0:
                    return False
                self._cond.wait(timeout=min(left, 0.1))
            return True

    # ── 동작 ─────────────────────────────────────────────────────────
    def pick(self, pallet: str) -> LiftResult:
        """도킹 확인 → 붙이기(처음은 system/add, 다음은 attach 토픽) → 붙음 확인 → 올림 → 위치 확인."""
        if pallet not in self._attached:
            return LiftResult(False, f'모르는 파레트 {pallet!r}(설정 pallets)')
        if not self._busy.acquire(blocking=False):
            return LiftResult(False, '다른 들기 동작 중')
        try:
            cfg = self._cfg

            # 1) 이미 다른 파레트가 붙어 있으면 안 됨
            held = self.holding
            if held is not None and held != pallet:
                return LiftResult(False, f'다른 파레트 {held}가 붙어 있음, 들지 않음')

            # 2) 도킹 확인(attach는 거리와 상관없이 붙이므로)
            docked, why = self._io.dock_check(pallet)
            if not docked:
                return LiftResult(False, f'도킹 확인 안 됨: {why}, 들지 않음')

            # 3) 붙이기
            if held != pallet:
                if pallet in self._plugin_added:
                    self._io.publish_attach(pallet)
                else:
                    ok, reason = self._io.first_attach(pallet)
                    if not ok:
                        return LiftResult(False, f'붙이기 플러그인 더하기 실패: {reason}, 들지 않음')
                    with self._cond:
                        self._plugin_added.add(pallet)
                if not self._wait(lambda: self._attached[pallet] is True, cfg.attach_timeout_s):
                    return LiftResult(False, f'붙음 확인 시간 초과({cfg.attach_timeout_s} s), 들지 않음')

            # 4) 들기 판 올림(0.03 m ±5 mm)
            self._io.publish_lift(cfg.lift_up_m)
            if not self._wait(self._lift_near(cfg.lift_up_m), cfg.lift_timeout_s):
                return LiftResult(False, f'들기 판 올림 시간 초과({cfg.lift_timeout_s} s, {self._lift_pos} m), 붙은 채')

            # 5) 올림 확인 = 들기 완료 알림(lifted true)
            self._set_lifted(True)
            return LiftResult(True, f'{pallet} 붙임·올림({why})')
        finally:
            self._busy.release()

    def drop(self, pallet: str) -> LiftResult:
        """들기 판 내림 → 위치 확인 → 떼기 → 떨어짐 확인."""
        if pallet not in self._attached:
            return LiftResult(False, f'모르는 파레트 {pallet!r}(설정 pallets)')
        if not self._busy.acquire(blocking=False):
            return LiftResult(False, '다른 들기 동작 중')
        try:
            cfg = self._cfg

            # 1) 그 파레트가 붙어 있어야 함
            if self.holding != pallet:
                return LiftResult(False, f'{pallet}가 붙어 있지 않음(붙은 것: {self.holding})')

            # 2) 들기 판 내림(명령과 함께 lifted false 알림)
            self._set_lifted(False)
            self._io.publish_lift(cfg.lift_down_m)
            if not self._wait(self._lift_near(cfg.lift_down_m), cfg.lift_timeout_s):
                return LiftResult(False, f'들기 판 내림 시간 초과({cfg.lift_timeout_s} s), 붙은 채')

            # 3) 떼기
            self._io.publish_detach(pallet)
            if not self._wait(lambda: self._attached[pallet] is False, cfg.detach_timeout_s):
                return LiftResult(False, f'떨어짐 확인 시간 초과({cfg.detach_timeout_s} s)')
            return LiftResult(True, f'{pallet} 내림·뗌')
        finally:
            self._busy.release()
