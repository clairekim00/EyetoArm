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
    # 자리·구역은 D layout.yaml(12/2 회의: 셀 앞자리 둘·자리별 구역, 너트 셀은 운반 안 함)
    assert cfg.layout_path.endswith('config/logistics/layout.yaml')
    cells = {s.slot_id: (s.zone_id, s.transport) for s in cfg.slots.values() if s.kind == 'CELL'}
    assert cells == {'CELL_1': ('HZ_CELL_1', True), 'CELL_2': ('HZ_CELL_2', True),
                     'CELL_NUT': ('', False)}
    assert cfg.zones == ('HZ_CELL_1', 'HZ_CELL_2')
    assert cfg.slots['SHIP_2'].passes_through == ('SHIP_1',)
    assert [s.slot_id for s in cfg.slots.values() if s.temporary] == ['STORE_1', 'STORE_2']
    # 파레트 하나에 볼트 A·B 상자 둘, 너트 상자는 너트 셀에 그대로
    p1 = cfg.initial_pallets[0]
    assert (p1.slot_id, p1.part_classes, p1.load_id) == ('CELL_1', ('BOLT_A', 'BOLT_B'),
                                                         'pallet_p1')
    assert p1.bin_id('BOLT_B') == 'P1/sort_bin_bolt_b'
    assert 'tick 1.0 s' in cfg.summary() and 'E 임시 STORE_1·STORE_2' in cfg.summary()


LAYOUT = Path(load_config(CONFIG_DIR).layout_path)


def _copy_config(tmp_path: Path, **overrides) -> Path:
    """E 설정 셋과 D layout.yaml을 임시 폴더로 복사(바꿀 것은 overrides[파일 이름](data))."""
    for name, src in (('agent.yaml', CONFIG_DIR), ('thresholds.yaml', CONFIG_DIR),
                      ('slots.yaml', CONFIG_DIR), ('layout.yaml', LAYOUT.parent)):
        data = yaml.safe_load((src / name).read_text(encoding='utf-8'))
        if name == 'slots.yaml':
            data['layout_file'] = str(tmp_path / 'layout.yaml')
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


def test_missing_nut_bin_rejected(tmp_path):
    def drop_nut(d):
        d['initial_pallets'] = [p for p in d['initial_pallets'] if p['slot_id'] != 'CELL_NUT']
    with pytest.raises(ConfigError, match='NUT 상자가 있는 파레트가 CELL'):
        load_config(_copy_config(tmp_path, **{'slots.yaml': drop_nut}))


def test_no_transport_cell_rejected(tmp_path):
    def no_cells(d):
        for s in d['slots']:
            if s['kind'] == 'CELL':
                s['transport'] = False
    with pytest.raises(ConfigError, match='transport: true'):
        load_config(_copy_config(tmp_path, **{'layout.yaml': no_cells}))


def test_bolt_pallet_on_nut_cell_rejected(tmp_path):
    def wrong(d):
        d['initial_pallets'][2]['slot_id'] = 'CELL_NUT'    # 볼트 파레트를 너트 셀에
        d['initial_pallets'] = [p for p in d['initial_pallets'] if p['pallet_id'] != 'PN']
    with pytest.raises(ConfigError, match='둘 수 없음'):
        load_config(_copy_config(tmp_path, **{'slots.yaml': wrong}))


def test_temporary_slot_named_like_d_slot_rejected(tmp_path):
    # D가 같은 이름의 자리를 정하면 E 임시 자리를 지우라고 알려 줌
    def dup(d):
        d['temporary_slots'][0]['slot_id'] = 'SHIP_1'
    with pytest.raises(ConfigError, match='임시 자리를 지움'):
        load_config(_copy_config(tmp_path, **{'slots.yaml': dup}))


def test_unknown_zone_and_rule_slot_rejected(tmp_path):
    def zone(d):
        d['slots'][0]['zone_id'] = 'HZ_X'
    with pytest.raises(ConfigError, match='없는 구역 HZ_X'):
        load_config(_copy_config(tmp_path, **{'layout.yaml': zone}))
    def rule(d):
        d['slot_rules'] = {'SHIP_2': {'passes_through': ['SHIP_9']}}
    with pytest.raises(ConfigError, match='SHIP_9'):
        load_config(_copy_config(tmp_path, **{'slots.yaml': rule}))


def test_missing_layout_file_is_config_error(tmp_path):
    def gone(d):
        d['layout_file'] = 'no/such/layout.yaml'
    with pytest.raises(ConfigError, match='layout 파일을 찾지 못함'):
        load_config(_copy_config(tmp_path, **{'slots.yaml': gone}))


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
    ('layout.yaml', lambda d: d['slots'][0].pop('slot_id'), r'slots\[0\]: slot_id 없음'),
    ('layout.yaml', lambda d: d['slots'][1].update(pose='x'), r'slots\[1\]'),
    ('slots.yaml', lambda d: d['initial_pallets'][0].pop('bins'),
     r'initial_pallets\[0\]: bins 없음'),
    ('slots.yaml', lambda d: d['bins'].pop('NUT'), r'bins\.NUT'),
    ('agent.yaml', lambda d: d.update(tick_period_s='fast'), 'tick_period_s'),
])
def test_bad_values_give_config_error_with_item(tmp_path, name, change, match):
    # E-07: 생 ValueError·KeyError 대신 어느 항목인지 붙인 ConfigError
    with pytest.raises(ConfigError, match=match):
        load_config(_copy_config(tmp_path, **{name: change}))
