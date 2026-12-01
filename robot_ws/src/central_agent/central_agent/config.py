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
    near_full_count: int    # 꽉 참에 가까움(담당자 D 값, 없으면 max - margin)
    near_full_from_d: bool  # True면 담당자 D가 준 값
    upper_limit: int | None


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


def _thresholds(data: dict[str, Any]) -> dict[str, Threshold]:
    default_max = int(data.get('default_max_count', 10))
    margin = int(data.get('near_full_margin', 3))
    classes = data.get('part_classes') or {}
    out: dict[str, Threshold] = {}
    for pc in PART_CLASSES:
        row = classes.get(pc) or {}
        max_count = int(row.get('max_count') or default_max)
        upper = row.get('upper_limit')
        near = row.get('near_full_count')
        from_d = near is not None
        near_count = int(near) if from_d else max(0, max_count - margin)
        if max_count <= 0:
            raise ConfigError(f'{pc}: max_count는 1 이상이어야 함 ({max_count})')
        if upper is not None and max_count > int(upper):
            raise ConfigError(f'{pc}: max_count {max_count} > upper_limit {upper}')
        if near_count > max_count:
            raise ConfigError(f'{pc}: near_full_count {near_count} > max_count {max_count}')
        out[pc] = Threshold(pc, max_count, near_count, from_d,
                            int(upper) if upper is not None else None)
    unknown = set(classes) - set(PART_CLASSES)
    if unknown:
        raise ConfigError(f'모르는 부품 종류: {sorted(unknown)}')
    return out


def _slots(data: dict[str, Any]) -> dict[str, SlotConfig]:
    out: dict[str, SlotConfig] = {}
    for row in data.get('slots') or []:
        slot = SlotConfig(
            slot_id=str(row['slot_id']),
            kind=str(row['kind']),
            part_class=row.get('part_class'),
            vda_node_id=str(row['vda_node_id']),
            in_handover_zone=bool(row.get('in_handover_zone', False)),
            x=float((row.get('xy') or [0.0, 0.0])[0]),
            y=float((row.get('xy') or [0.0, 0.0])[1]),
        )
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


def _pallets(data: dict[str, Any], slots: dict[str, SlotConfig]) -> tuple[PalletConfig, ...]:
    out: list[PalletConfig] = []
    used_slots: set[str] = set()
    for row in data.get('initial_pallets') or []:
        p = PalletConfig(**{k: str(row[k]) for k in
                            ('pallet_id', 'part_class', 'slot_id', 'gazebo_bin', 'color')})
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
        used_slots.add(p.slot_id)
        out.append(p)
    return tuple(out)


def load_config(config_dir: str | Path) -> AgentConfig:
    d = Path(config_dir)
    agent = _read_yaml(d / 'agent.yaml')
    for key in ('tick_period_s', 'stale_after_s'):
        if float(agent.get(key, 0)) <= 0:
            raise ConfigError(f'agent.yaml: {key}는 0보다 커야 함')
    th_data = _read_yaml(d / 'thresholds.yaml')
    thresholds = _thresholds(th_data)
    slots_data = _read_yaml(d / 'slots.yaml')
    slots = _slots(slots_data)
    pallets = _pallets(slots_data, slots)
    return AgentConfig(agent=agent, thresholds=thresholds, slots=slots, initial_pallets=pallets,
                       near_full_margin=int(th_data.get('near_full_margin', 3)))
