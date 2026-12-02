"""설정 파일 읽기와 검사 (ROS 의존 없음).

config/agent.yaml, config/thresholds.yaml, config/slots.yaml을 읽어 하나로 묶는다.
값의 뜻은 E 상세설계 §4.4(기준값)·§4.5(자리)·§12(임시값)를 따른다.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

PART_CLASSES = ('BOLT_A', 'BOLT_B', 'NUT')
SLOT_KINDS = ('CELL', 'STAGE', 'STORE', 'DRAIN', 'CHARGER', 'PARK')


class ConfigError(ValueError):
    """설정 파일 내용이 맞지 않음."""


@dataclass(frozen=True)
class Threshold:
    part_class: str
    max_count: int          # 꽉 참(대시보드 설정의 시작값)
    near_full_count: int    # 꽉 참에 가까움(지금 쓰는 값, effective_near_full)
    near_full_from_d: bool  # True면 담당자 D가 준 값이 있음
    upper_limit: int | None
    d_near_full: int | None = None  # 담당자 D가 준 원래 값(최대 개수를 바꿔도 잃지 않음, A 요청 E-04)


def effective_near_full(max_count: int, d_value: int | None, margin: int) -> int:
    """지금 쓰는 「꽉 참에 가까움」.

    - 담당자 D 값이 있으면 min(D 값, 최대)  (E-04: D 값은 따로 보관하고 매번 계산)
    - 없으면 임시값 max(1, 최대 - 여유)       (E-05: 하한 1이라 빈 상자는 NEAR_FULL이 아님)
    """
    if d_value is not None:
        return min(d_value, max_count)
    return max(1, max_count - margin)


@dataclass(frozen=True)
class SlotConfig:
    slot_id: str
    kind: str
    part_class: str | None
    vda_node_id: str
    in_handover_zone: bool
    x: float = 0.0
    y: float = 0.0


@dataclass(frozen=True)
class PalletConfig:
    pallet_id: str
    part_class: str
    slot_id: str
    gazebo_bin: str
    color: str
    load_id: str = ''   # VDA pick·drop의 loadId = Gazebo 파레트 모델 이름(EA-04 A 보탬). 비면 pallet_id

    @property
    def bin_id(self) -> str:
        return f'{self.pallet_id}/{self.gazebo_bin}'


@dataclass(frozen=True)
class AgentConfig:
    agent: dict[str, Any]
    thresholds: dict[str, Threshold]
    slots: dict[str, SlotConfig]
    initial_pallets: tuple[PalletConfig, ...] = field(default_factory=tuple)
    near_full_margin: int = 3   # 담당자 D 값이 없을 때 near_full = max - margin

    def summary(self) -> str:
        kinds = {k: sum(1 for s in self.slots.values() if s.kind == k) for k in SLOT_KINDS}
        th = ', '.join(f'{t.part_class} {t.near_full_count}/{t.max_count}'
                       for t in self.thresholds.values())
        return (f'tick {self.agent["tick_period_s"]} s, stale {self.agent["stale_after_s"]} s, '
                f'slots {len(self.slots)} ({", ".join(f"{k} {n}" for k, n in kinds.items() if n)}), '
                f'pallets {len(self.initial_pallets)}, near_full/max [{th}]')


def _read_yaml(path: Path) -> dict[str, Any]:
    try:
        with path.open(encoding='utf-8') as f:
            data = yaml.safe_load(f)
    except FileNotFoundError as e:
        raise ConfigError(f'설정 파일 없음: {path}') from e
    if not isinstance(data, dict):
        raise ConfigError(f'설정 파일 형식이 맞지 않음(최상위가 표가 아님): {path}')
    return data


def _int(value: Any, where: str) -> int:
    """설정 값을 정수로. 실패하면 어느 항목인지 붙인 ConfigError (E-07)."""
    if isinstance(value, bool):
        raise ConfigError(f'{where}: 정수여야 함 ({value!r})')
    try:
        return int(value)
    except (TypeError, ValueError):
        raise ConfigError(f'{where}: 정수여야 함 ({value!r})') from None


def _opt_int(value: Any, where: str) -> int | None:
    return None if value is None else _int(value, where)


def _thresholds(data: dict[str, Any]) -> dict[str, Threshold]:
    default_max = _int(data.get('default_max_count', 10), 'thresholds.yaml default_max_count')
    margin = _int(data.get('near_full_margin', 3), 'thresholds.yaml near_full_margin')
    classes = data.get('part_classes') or {}
    out: dict[str, Threshold] = {}
    for pc in PART_CLASSES:
        row = classes.get(pc) or {}
        where = f'thresholds.yaml part_classes.{pc}'
        # 값이 아예 없을 때만 기본값. 0은 0으로 읽어 아래에서 오류(E-06).
        v = row.get('max_count')
        max_count = default_max if v is None else _int(v, f'{where}.max_count')
        upper = _opt_int(row.get('upper_limit'), f'{where}.upper_limit')
        d_near = _opt_int(row.get('near_full_count'), f'{where}.near_full_count')
        if max_count <= 0:
            raise ConfigError(f'{pc}: max_count는 1 이상이어야 함 ({max_count})')
        if upper is not None and max_count > upper:
            raise ConfigError(f'{pc}: max_count {max_count} > upper_limit {upper}')
        if d_near is not None and not 1 <= d_near <= max_count:
            raise ConfigError(f'{pc}: near_full_count {d_near}는 1 이상 max_count {max_count} 이하')
        out[pc] = Threshold(pc, max_count, effective_near_full(max_count, d_near, margin),
                            d_near is not None, upper, d_near)
    unknown = set(classes) - set(PART_CLASSES)
    if unknown:
        raise ConfigError(f'모르는 부품 종류: {sorted(unknown)}')
    return out


def _slots(data: dict[str, Any]) -> dict[str, SlotConfig]:
    out: dict[str, SlotConfig] = {}
    for i, row in enumerate(data.get('slots') or []):
        where = f'slots.yaml slots[{i}]'
        try:
            xy = row.get('xy') or [0.0, 0.0]
            slot = SlotConfig(
                slot_id=str(row['slot_id']),
                kind=str(row['kind']),
                part_class=row.get('part_class'),
                vda_node_id=str(row['vda_node_id']),
                in_handover_zone=bool(row.get('in_handover_zone', False)),
                x=float(xy[0]),
                y=float(xy[1]),
            )
        except KeyError as e:
            raise ConfigError(f'{where}: {e.args[0]} 없음') from None
        except (TypeError, ValueError, IndexError, AttributeError) as e:
            raise ConfigError(f'{where}: 값 형식이 맞지 않음 ({e})') from None
        if slot.slot_id in out:
            raise ConfigError(f'자리 이름 중복: {slot.slot_id}')
        if slot.kind not in SLOT_KINDS:
            raise ConfigError(f'{slot.slot_id}: 모르는 자리 종류 {slot.kind}')
        if slot.kind in ('CELL', 'STAGE') and slot.part_class not in PART_CLASSES:
            raise ConfigError(f'{slot.slot_id}: {slot.kind} 자리에는 부품 종류가 있어야 함')
        out[slot.slot_id] = slot
    for pc in PART_CLASSES:
        if not any(s.kind == 'CELL' and s.part_class == pc for s in out.values()):
            raise ConfigError(f'{pc}의 CELL 자리가 없음 (파레트 하나에 상자 하나, 계획 v2.5)')
    return out


def is_valid_load_id(value: str) -> bool:
    """로봇 쪽 연결부가 받는 loadId인지: 비지 않고 영문·숫자·_만(eyetoarm_amr order_runner와 같은 규칙)."""
    return bool(value) and all(c.isascii() and (c.isalnum() or c == '_') for c in value)


def _pallets(data: dict[str, Any], slots: dict[str, SlotConfig]) -> tuple[PalletConfig, ...]:
    out: list[PalletConfig] = []
    used_slots: set[str] = set()
    for i, row in enumerate(data.get('initial_pallets') or []):
        try:
            p = PalletConfig(**{k: str(row[k]) for k in
                                ('pallet_id', 'part_class', 'slot_id', 'gazebo_bin', 'color')},
                             load_id=str(row.get('load_id') or row['pallet_id']))
        except KeyError as e:
            raise ConfigError(f'slots.yaml initial_pallets[{i}]: {e.args[0]} 없음') from None
        except (TypeError, AttributeError) as e:
            raise ConfigError(f'slots.yaml initial_pallets[{i}]: 형식이 맞지 않음 ({e})') from None
        if p.part_class not in PART_CLASSES:
            raise ConfigError(f'{p.pallet_id}: 모르는 부품 종류 {p.part_class}')
        slot = slots.get(p.slot_id)
        if slot is None:
            raise ConfigError(f'{p.pallet_id}: 없는 자리 {p.slot_id}')
        if slot.part_class not in (None, p.part_class):
            raise ConfigError(f'{p.pallet_id}: {p.part_class} 파레트를 {slot.slot_id}'
                              f'({slot.part_class} 자리)에 둘 수 없음')
        if p.slot_id in used_slots:
            raise ConfigError(f'{p.slot_id}에 파레트가 둘')
        if any(q.pallet_id == p.pallet_id for q in out):
            raise ConfigError(f'파레트 이름 중복: {p.pallet_id}')
        if not is_valid_load_id(p.load_id):
            raise ConfigError(f'{p.pallet_id}: load_id {p.load_id!r}는 영문·숫자·_만 (로봇 쪽 규칙)')
        if any(q.load_id == p.load_id for q in out):
            raise ConfigError(f'load_id 중복: {p.load_id}')
        used_slots.add(p.slot_id)
        out.append(p)
    return tuple(out)


def load_config(config_dir: str | Path) -> AgentConfig:
    d = Path(config_dir)
    agent = _read_yaml(d / 'agent.yaml')
    for key in ('tick_period_s', 'stale_after_s'):
        try:
            ok = float(agent.get(key, 0)) > 0
        except (TypeError, ValueError):
            ok = False
        if not ok:
            raise ConfigError(f'agent.yaml: {key}는 0보다 큰 수여야 함 ({agent.get(key)!r})')
    th_data = _read_yaml(d / 'thresholds.yaml')
    thresholds = _thresholds(th_data)
    slots_data = _read_yaml(d / 'slots.yaml')
    slots = _slots(slots_data)
    pallets = _pallets(slots_data, slots)
    return AgentConfig(agent=agent, thresholds=thresholds, slots=slots, initial_pallets=pallets,
                       near_full_margin=_int(th_data.get('near_full_margin', 3),
                                             'thresholds.yaml near_full_margin'))
