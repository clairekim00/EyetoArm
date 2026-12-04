"""설정 파일 읽기와 검사 (ROS 의존 없음).

config/agent.yaml, config/thresholds.yaml, config/slots.yaml(E)과 담당자 D의
config/logistics/layout.yaml(자리·좌표·VDA node·교대 구역)을 읽어 하나로 묶는다.
값의 뜻은 E 상세설계 §4.4(기준값)·§4.5(자리)·§12(임시값)를 따른다.
"""

from __future__ import annotations

import dataclasses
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
    vda_node_id: str
    zone_id: str = ''               # 교대 구역(D layout zones). '' = 구역 밖
    transport: bool = True          # False면 이동 로봇이 들어가지 않음(너트 셀, N3)
    part_class: str | None = None   # 옮기지 않는 자리에 놓인 상자의 종류(너트 셀). 나머지는 None
    x: float = 0.0                  # 지도 좌표 m (배터리 어림)
    y: float = 0.0
    passes_through: tuple[str, ...] = ()   # 들고 나올 때 지나는 자리(비어 있어야 함)
    temporary: bool = False         # D 파일에 없는 E 임시 자리

    @property
    def in_handover_zone(self) -> bool:
        return bool(self.zone_id)


@dataclass(frozen=True)
class BinConfig:
    part_class: str
    gazebo_bin: str
    color: str


@dataclass(frozen=True)
class PalletConfig:
    """파레트 하나에 상자 여럿(12/2 팀 회의: 볼트 A·B 둘). 너트 상자는 옮기지 않는 파레트 하나로."""
    pallet_id: str
    slot_id: str
    bins: tuple[BinConfig, ...]
    load_id: str = ''   # VDA pick·drop의 loadId = Gazebo 파레트 모델 이름(EA-04 A 보탬). 비면 pallet_id

    def bin_id(self, part_class: str) -> str:
        b = next(b for b in self.bins if b.part_class == part_class)
        return f'{self.pallet_id}/{b.gazebo_bin}'

    @property
    def part_classes(self) -> tuple[str, ...]:
        return tuple(b.part_class for b in self.bins)


@dataclass(frozen=True)
class AgentConfig:
    agent: dict[str, Any]
    thresholds: dict[str, Threshold]
    slots: dict[str, SlotConfig]
    initial_pallets: tuple[PalletConfig, ...] = field(default_factory=tuple)
    near_full_margin: int = 3   # 담당자 D 값이 없을 때 near_full = max - margin
    zones: tuple[str, ...] = ()  # 교대 구역(D layout zones 순서)
    layout_path: str = ''
    map_id: str = ''

    def summary(self) -> str:
        kinds = {k: sum(1 for s in self.slots.values() if s.kind == k) for k in SLOT_KINDS}
        th = ', '.join(f'{t.part_class} {t.near_full_count}/{t.max_count}'
                       for t in self.thresholds.values())
        temp = [s.slot_id for s in self.slots.values() if s.temporary]
        return (f'tick {self.agent["tick_period_s"]} s, stale {self.agent["stale_after_s"]} s, '
                f'layout {self.layout_path} ({self.map_id}), '
                f'slots {len(self.slots)} ({", ".join(f"{k} {n}" for k, n in kinds.items() if n)}'
                f'{", E 임시 " + "·".join(temp) if temp else ""}), zones {list(self.zones)}, '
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


def find_layout(config_dir: Path, rel: str) -> Path:
    """layout 파일: 절대 경로면 그대로, 아니면 설정 폴더에서 위로 올라가며 rel을 찾는다(소스·설치 폴더 모두)."""
    p = Path(rel)
    if p.is_absolute():
        return p
    here = config_dir.resolve()
    for d in (here, *here.parents):
        if (d / p).exists():
            return d / p
    raise ConfigError(f'layout 파일을 찾지 못함: {rel} ({config_dir}에서 위로)')


def _xy(pose: Any, where: str) -> tuple[float, float]:
    try:
        if isinstance(pose, dict):
            return float(pose['x']), float(pose['y'])
        return float(pose[0]), float(pose[1])
    except (KeyError, IndexError, TypeError, ValueError):
        raise ConfigError(f'{where}: 좌표 형식이 맞지 않음 ({pose!r})') from None


def _slot_row(row: Any, where: str, temporary: bool) -> SlotConfig:
    if not isinstance(row, dict):
        raise ConfigError(f'{where}: 표여야 함')
    try:
        slot_id, kind = str(row['slot_id']), str(row['kind'])
        node = str(row.get('vda_node_id') or slot_id)
    except KeyError as e:
        raise ConfigError(f'{where}: {e.args[0]} 없음') from None
    if kind not in SLOT_KINDS:
        raise ConfigError(f'{slot_id}: 모르는 자리 종류 {kind}')
    pose = row.get('pose', row.get('xy', [0.0, 0.0]))
    x, y = _xy(pose, f'{where}.pose')
    transport = row.get('transport', True)
    if not isinstance(transport, bool):
        raise ConfigError(f'{slot_id}: transport는 true/false ({transport!r})')
    classes = {str(b.get('part_class')) for b in (row.get('bins') or []) if isinstance(b, dict)}
    part_class = next(iter(classes)) if not transport and len(classes) == 1 else None
    return SlotConfig(slot_id=slot_id, kind=kind, vda_node_id=node,
                      zone_id=str(row.get('zone_id') or ''), transport=transport,
                      part_class=part_class, x=x, y=y, temporary=temporary)


def _slots(layout: dict[str, Any], e: dict[str, Any]) -> tuple[dict[str, SlotConfig], tuple[str, ...]]:
    """D layout slots + E 임시 자리 + E 자리 규칙. 구역 이름은 D layout zones."""
    zones = []
    for i, z in enumerate(layout.get('zones') or []):
        if not isinstance(z, dict) or not z.get('zone_id'):
            raise ConfigError(f'layout zones[{i}]: zone_id 없음')
        zones.append(str(z['zone_id']))
    if len(set(zones)) != len(zones):
        raise ConfigError(f'layout 구역 이름 중복: {zones}')
    out: dict[str, SlotConfig] = {}
    rows = [(f'layout slots[{i}]', r, False) for i, r in enumerate(layout.get('slots') or [])]
    rows += [(f'slots.yaml temporary_slots[{i}]', r, True)
             for i, r in enumerate(e.get('temporary_slots') or [])]
    for where, row, temp in rows:
        slot = _slot_row(row, where, temp)
        if slot.slot_id in out:
            raise ConfigError(f'자리 이름 중복: {slot.slot_id}' +
                              (' (D가 정했으면 slots.yaml 임시 자리를 지움)' if temp else ''))
        if slot.zone_id and slot.zone_id not in zones:
            raise ConfigError(f'{slot.slot_id}: layout zones에 없는 구역 {slot.zone_id}')
        out[slot.slot_id] = slot
    nodes = [s.vda_node_id for s in out.values()]
    dup = sorted({n for n in nodes if nodes.count(n) > 1})
    # 같은 자리 두 이름(충전소 = 대기소)은 node가 달라야 VDA에서 구별된다
    if dup:
        raise ConfigError(f'VDA node 이름 중복: {dup}')
    for slot_id, rule in (e.get('slot_rules') or {}).items():
        if slot_id not in out:
            raise ConfigError(f'slots.yaml slot_rules: 없는 자리 {slot_id}')
        through = tuple(str(x) for x in (rule or {}).get('passes_through') or [])
        bad = [x for x in through if x not in out or x == slot_id]
        if bad:
            raise ConfigError(f'slots.yaml slot_rules.{slot_id}.passes_through: 없는 자리 {bad}')
        out[slot_id] = dataclasses.replace(out[slot_id], passes_through=through)
    if not any(s.kind == 'CELL' and s.transport for s in out.values()):
        raise ConfigError('이동 로봇이 들어가는 CELL 자리(transport: true)가 없음')
    return out, tuple(zones)


def is_valid_load_id(value: str) -> bool:
    """로봇 쪽 연결부가 받는 loadId인지: 비지 않고 영문·숫자·_만(eyetoarm_amr order_runner와 같은 규칙)."""
    return bool(value) and all(c.isascii() and (c.isalnum() or c == '_') for c in value)


def _bin_models(e: dict[str, Any]) -> dict[str, BinConfig]:
    out = {}
    for pc in PART_CLASSES:
        row = (e.get('bins') or {}).get(pc)
        if not isinstance(row, dict) or not row.get('gazebo_bin') or not row.get('color'):
            raise ConfigError(f'slots.yaml bins.{pc}: gazebo_bin·color가 있어야 함')
        out[pc] = BinConfig(pc, str(row['gazebo_bin']), str(row['color']))
    return out


def _pallets(e: dict[str, Any], slots: dict[str, SlotConfig]) -> tuple[PalletConfig, ...]:
    models = _bin_models(e)
    out: list[PalletConfig] = []
    used_slots: set[str] = set()
    for i, row in enumerate(e.get('initial_pallets') or []):
        where = f'slots.yaml initial_pallets[{i}]'
        try:
            classes = [str(c) for c in row['bins']]
            p = PalletConfig(pallet_id=str(row['pallet_id']), slot_id=str(row['slot_id']),
                             bins=tuple(models[c] for c in classes if c in models),
                             load_id=str(row.get('load_id') or row['pallet_id']))
        except KeyError as e_:
            raise ConfigError(f'{where}: {e_.args[0]} 없음') from None
        except (TypeError, AttributeError) as e_:
            raise ConfigError(f'{where}: 형식이 맞지 않음 ({e_})') from None
        unknown = [c for c in classes if c not in PART_CLASSES]
        if unknown or not classes:
            raise ConfigError(f'{p.pallet_id}: 상자 종류가 없거나 모름 {unknown}')
        if len(set(classes)) != len(classes):
            raise ConfigError(f'{p.pallet_id}: 같은 종류 상자가 둘')
        slot = slots.get(p.slot_id)
        if slot is None:
            raise ConfigError(f'{p.pallet_id}: 없는 자리 {p.slot_id}')
        if not slot.transport and slot.part_class not in (None, *classes):
            raise ConfigError(f'{p.pallet_id}: {classes} 상자를 {slot.slot_id}'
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
    for pc in PART_CLASSES:
        if not any(pc in p.part_classes and slots[p.slot_id].kind == 'CELL' for p in out):
            raise ConfigError(f'{pc} 상자가 있는 파레트가 CELL 자리에 없음')
    fixed = {pc for p in out if not slots[p.slot_id].transport for pc in p.part_classes}
    moved = {pc for p in out if slots[p.slot_id].transport for pc in p.part_classes}
    if fixed & moved:
        raise ConfigError(f'옮기는 파레트와 옮기지 않는 자리에 같은 종류 {sorted(fixed & moved)}')
    return tuple(out)


def load_config(config_dir: str | Path, layout_file: str | Path | None = None) -> AgentConfig:
    """agent.yaml·thresholds.yaml·slots.yaml(E)과 D layout.yaml을 읽는다.

    layout_file: 주면 그 파일(시험·다른 배치), 아니면 slots.yaml의 layout_file.
    """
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
    e = _read_yaml(d / 'slots.yaml')
    rel = layout_file or e.get('layout_file')
    if not rel:
        raise ConfigError('slots.yaml: layout_file 없음 (D config/logistics/layout.yaml)')
    path = find_layout(d, str(rel))
    layout = _read_yaml(path)
    slots, zones = _slots(layout, e)
    pallets = _pallets(e, slots)
    return AgentConfig(agent=agent, thresholds=thresholds, slots=slots, initial_pallets=pallets,
                       near_full_margin=_int(th_data.get('near_full_margin', 3),
                                             'thresholds.yaml near_full_margin'),
                       zones=zones, layout_path=str(path), map_id=str(layout.get('map_id', '')))
