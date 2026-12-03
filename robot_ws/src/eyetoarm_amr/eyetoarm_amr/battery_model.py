"""이동 로봇 배터리 잔량 계산. ROS에 의존하지 않는다(단위시험 대상).

출처: tandem_stow_ws `src/ts_power/ts_power/battery_model.py`·`battery_sim.py`의 방식(읽기만 함).
원 출처는 AMR 강의 참조 코드 `amr_mission`(Apache-2.0). 시간·주행 거리 비례 소모, 일정 속도 충전,
히스테리시스 저전력 판정, 충전소 반경 안에 멈췄을 때만 충전(A 로봇 실행 상세설계 §7).

충전소 거리는 지도 위치(amcl, map)로 잰다(A 결정 2026-12-03 「가」, #562). odom은 로봇 시작 자세가 원점이라
map 좌표의 충전소와 맞지 않는다. 주행 거리·속도(소모 계산, 움직임 판정)는 odom 그대로.
"""
from __future__ import annotations

import math
import threading
from dataclasses import dataclass

CHARGER_POSE_SOURCES = ('amcl', 'odom')   # 충전소 거리에 쓰는 위치: amcl(map, 기본) | odom(예전 동작, 시뮬 단독 시험용)
TELEPORT_STEP_M = 1.0     # 한 번에 이보다 크게 움직이면 순간 이동으로 보고 거리에서 뺀다(ts_power와 같음)


def clamp(value: float, low: float = 0.0, high: float = 100.0) -> float:
    """value를 [low, high]로 자른다."""
    return max(low, min(high, value))


def drain(percent: float, dt_s: float, distance_m: float, idle_per_sec: float, per_meter: float) -> float:
    """시간과 주행 거리에 따라 줄어든 잔량(%)."""
    if dt_s < 0 or distance_m < 0:
        raise ValueError('dt_s와 distance_m은 0 이상')
    return clamp(percent - idle_per_sec * dt_s - per_meter * distance_m)


def charge(percent: float, dt_s: float, per_sec: float) -> float:
    """충전 중 dt_s 동안 늘어난 잔량(%)."""
    if dt_s < 0:
        raise ValueError('dt_s는 0 이상')
    return clamp(percent + per_sec * dt_s)


def next_low_state(percent: float, was_low: bool, low_threshold: float, recover_threshold: float) -> bool:
    """히스테리시스 저전력 판정: low 미만이면 낮음, recover 이상이어야 풀림, 사이에서는 이전 값."""
    if recover_threshold < low_threshold:
        raise ValueError('recover_threshold는 low_threshold 이상')
    if was_low:
        return percent < recover_threshold
    return percent < low_threshold


@dataclass(frozen=True)
class BatteryConfig:
    """배터리 값. 기본값은 모두 「미정(참고값)」: ts_power 기본값(§7 표)."""

    initial_percent: float = 100.0
    idle_drain_per_sec: float = 0.01       # 미정(참고값) %/s
    drain_per_meter: float = 0.15          # 미정(참고값) %/m
    charge_per_sec: float = 2.0            # 미정(참고값) %/s
    low_threshold: float = 30.0            # 미정(참고값) %
    recover_threshold: float = 60.0        # 미정(참고값) %
    charger_x: float = 0.0                 # 자리표시(좌표계는 charger_pose_source). 실행 설정 amr_nodes.yaml은 map 기준
    charger_y: float = 0.0                 # D layout.yaml v0 CHARGER_1 (−7.425, 5.50)
    charger_radius: float = 0.8            # 미정(참고값) m, 0이면 자리 확인 안 함
    stopped_speed_mps: float = 0.03        # 미정(참고값) m/s
    charger_pose_source: str = 'amcl'      # 충전소 거리 위치: amcl(map) | odom(#562)

    def __post_init__(self):
        """음수 속도·뒤바뀐 기준을 막는다."""
        for name in ('idle_drain_per_sec', 'drain_per_meter', 'charge_per_sec', 'charger_radius', 'stopped_speed_mps'):
            if getattr(self, name) < 0:
                raise ValueError(f'{name}은 0 이상')
        if self.recover_threshold < self.low_threshold:
            raise ValueError('recover_threshold는 low_threshold 이상')
        if not 0.0 <= self.initial_percent <= 100.0:
            raise ValueError('initial_percent는 0~100')
        if self.charger_pose_source not in CHARGER_POSE_SOURCES:
            raise ValueError(f'charger_pose_source는 {CHARGER_POSE_SOURCES} 가운데 하나: {self.charger_pose_source!r}')


@dataclass(frozen=True)
class BatterySnapshot:
    """발행할 값."""

    percent: float
    charging: bool
    low: bool


class BatteryTracker:
    """잔량·충전·저전력 상태. 오도메트리와 시간 간격을 받아 갱신한다(스레드 안전)."""

    def __init__(self, cfg: BatteryConfig):
        """cfg 값으로 시작한다."""
        self._cfg = cfg
        self._percent = cfg.initial_percent
        self._charging = False
        self._low = next_low_state(self._percent, False, cfg.low_threshold, cfg.recover_threshold)
        self._pending_m = 0.0
        self._last_xy: tuple[float, float] | None = None
        self._odom_xy: tuple[float, float] | None = None
        self._map_xy: tuple[float, float] | None = None      # amcl 지도 위치(받기 전 None)
        self._speed = 0.0
        self._lock = threading.Lock()

    def on_odom(self, x: float, y: float, speed_mps: float) -> None:
        """오도메트리 한 개: 주행 거리를 쌓고 위치·속도를 기억한다."""
        with self._lock:
            if self._last_xy is not None:
                step = math.hypot(x - self._last_xy[0], y - self._last_xy[1])
                if step < TELEPORT_STEP_M:
                    self._pending_m += step
            self._last_xy = (x, y)
            self._odom_xy = (x, y)
            self._speed = abs(speed_mps)

    def on_map_pose(self, x: float, y: float) -> None:
        """지도 위치(amcl_pose, map) 한 개: 충전소 거리에 쓴다(charger_pose_source amcl)."""
        with self._lock:
            self._map_xy = (x, y)

    def _cannot_charge(self) -> str:
        """지금 충전할 수 없는 이유(할 수 있으면 ''). 잠금 쥔 채 부른다."""
        if self._speed > self._cfg.stopped_speed_mps:
            return f'로봇이 움직이고 있음({self._speed:.3f} m/s)'
        if self._cfg.charger_radius <= 0.0:
            return ''
        if self._cfg.charger_pose_source == 'amcl':
            xy = self._map_xy
            if xy is None:
                return '지도 위치 모름(amcl_pose 못 받음), 충전소 안인지 알 수 없음'
        else:
            xy = self._odom_xy
            if xy is None:
                return '위치를 몰라 충전소 안인지 알 수 없음'
        away = math.hypot(xy[0] - self._cfg.charger_x, xy[1] - self._cfg.charger_y)
        if away > self._cfg.charger_radius:
            return f'충전소에서 {away:.2f} m(허용 {self._cfg.charger_radius:.2f} m)'
        return ''

    def start_charging(self) -> tuple[bool, str]:
        """충전 시작 요청. (받음, 이유)."""
        with self._lock:
            if self._charging:
                return True, '이미 충전 중'
            why = self._cannot_charge()
            if why:
                return False, why
            self._charging = True
            return True, '충전 시작'

    def stop_charging(self) -> tuple[bool, str]:
        """충전 멈춤 요청(충전 중이 아니어도 성공, VDA stopCharging은 멱등)."""
        with self._lock:
            was = self._charging
            self._charging = False
        return True, '충전 멈춤' if was else '충전 중 아님'

    def step(self, dt_s: float) -> BatterySnapshot:
        """dt_s만큼 시간을 흘려 잔량을 갱신한다. dt_s ≤ 0이면 값만 돌려준다(시뮬 시계 멈춤)."""
        cfg = self._cfg
        with self._lock:
            if dt_s > 0.0:
                # 1) 충전 중인데 자리를 떴으면 충전을 끊는다
                if self._charging and self._cannot_charge():
                    self._charging = False

                # 2) 충전 또는 소모
                if self._charging:
                    self._percent = charge(self._percent, dt_s, cfg.charge_per_sec)
                    if self._percent >= 100.0:       # 가득 차면 충전을 멈춤(과충전 보호는 로봇 책임, VDA)
                        self._charging = False
                else:
                    self._percent = drain(self._percent, dt_s, self._pending_m,
                                          cfg.idle_drain_per_sec, cfg.drain_per_meter)
                self._pending_m = 0.0

                # 3) 저전력 판정
                self._low = next_low_state(self._percent, self._low, cfg.low_threshold, cfg.recover_threshold)
            return BatterySnapshot(self._percent, self._charging, self._low)
