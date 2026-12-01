"""설정 파일 읽기 시험 (ROS 없이 실행)."""

from pathlib import Path

import pytest
import yaml

from central_agent.config import PART_CLASSES, ConfigError, load_config

CONFIG_DIR = Path(__file__).resolve().parent.parent / 'config'


def test_shipped_config_loads():
    cfg = load_config(CONFIG_DIR)
    assert set(cfg.thresholds) == set(PART_CLASSES)
    for t in cfg.thresholds.values():
        assert t.max_count == 10                      # 팀 회의 2026-12-01 기본값
        assert t.near_full_count == 7 and not t.near_full_from_d   # D 값 전 임시: max - 3
    cells = {s.part_class for s in cfg.slots.values() if s.kind == 'CELL'}
    assert cells == set(PART_CLASSES)                 # 파레트 하나에 상자 하나 → 셀 자리 셋
    active = [p for p in cfg.initial_pallets if cfg.slots[p.slot_id].kind == 'CELL']
    assert sorted(p.part_class for p in active) == sorted(PART_CLASSES)
    assert active[0].bin_id.startswith(active[0].pallet_id + '/sort_bin_')
    assert 'tick 1.0 s' in cfg.summary()


def _copy_config(tmp_path: Path, **overrides) -> Path:
    for name in ('agent.yaml', 'thresholds.yaml', 'slots.yaml'):
        data = yaml.safe_load((CONFIG_DIR / name).read_text(encoding='utf-8'))
        if name in overrides:
            overrides[name](data)
        (tmp_path / name).write_text(yaml.safe_dump(data, allow_unicode=True), encoding='utf-8')
    return tmp_path


def test_near_full_from_d_is_used(tmp_path):
    def set_d(d):
        d['part_classes']['NUT']['near_full_count'] = 8
    cfg = load_config(_copy_config(tmp_path, **{'thresholds.yaml': set_d}))
    assert cfg.thresholds['NUT'].near_full_count == 8 and cfg.thresholds['NUT'].near_full_from_d


def test_max_over_upper_limit_rejected(tmp_path):
    def over(d):
        d['part_classes']['BOLT_A']['upper_limit'] = 5
    with pytest.raises(ConfigError, match='upper_limit'):
        load_config(_copy_config(tmp_path, **{'thresholds.yaml': over}))


def test_missing_cell_slot_rejected(tmp_path):
    def drop_cell(d):
        d['slots'] = [s for s in d['slots'] if s['slot_id'] != 'CELL_NUT']
        d['initial_pallets'] = [p for p in d['initial_pallets'] if p['slot_id'] != 'CELL_NUT']
    with pytest.raises(ConfigError, match='NUT의 CELL'):
        load_config(_copy_config(tmp_path, **{'slots.yaml': drop_cell}))


def test_pallet_in_wrong_class_slot_rejected(tmp_path):
    def wrong(d):
        d['initial_pallets'][0]['slot_id'] = 'STAGE_NUT'   # BOLT_A 파레트를 너트 예비 자리에
    with pytest.raises(ConfigError, match='둘 수 없음'):
        load_config(_copy_config(tmp_path, **{'slots.yaml': wrong}))


# ---- 담당자 A 코드 검토 요청 (A 협업 요청 §9 E-05~E-07) ----

def test_zero_max_count_is_error(tmp_path):
    # E-06 재현: max_count 0은 기본값 10이 아니라 오류
    def zero(d):
        d['part_classes']['NUT']['max_count'] = 0
    with pytest.raises(ConfigError, match='1 이상'):
        load_config(_copy_config(tmp_path, **{'thresholds.yaml': zero}))


def test_small_max_without_d_has_near_full_at_least_1(tmp_path):
    # E-05: D 값이 없을 때 하한 1
    def small(d):
        d['part_classes']['NUT']['max_count'] = 2
    cfg = load_config(_copy_config(tmp_path, **{'thresholds.yaml': small}))
    assert cfg.thresholds['NUT'].near_full_count == 1


@pytest.mark.parametrize('name,change,match', [
    ('thresholds.yaml', lambda d: d['part_classes']['NUT'].update(max_count='ten'),
     r'part_classes\.NUT\.max_count'),
    ('slots.yaml', lambda d: d['slots'][0].pop('slot_id'), r'slots\[0\]: slot_id 없음'),
    ('slots.yaml', lambda d: d['slots'][1].update(xy='x'), r'slots\[1\]'),
    ('slots.yaml', lambda d: d['initial_pallets'][0].pop('color'),
     r'initial_pallets\[0\]: color 없음'),
    ('agent.yaml', lambda d: d.update(tick_period_s='fast'), 'tick_period_s'),
])
def test_bad_values_give_config_error_with_item(tmp_path, name, change, match):
    # E-07: 생 ValueError·KeyError 대신 어느 항목인지 붙인 ConfigError
    with pytest.raises(ConfigError, match=match):
        load_config(_copy_config(tmp_path, **{name: change}))
