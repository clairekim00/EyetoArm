"""A 코드 검토 이슈 #351·#352의 재현 절차를 그대로 옮긴 회귀 시험 (12/8)."""

import json

from central_agent import persistence
from central_agent.config import load_config
from central_agent.core import AgentCore
from central_agent.model import AgentMode as M
from central_agent.registry import DEFAULT_MAX_COUNT_LIMIT, build_world
from test_core import CONFIG_DIR, SEC, cmd, core, robot_state  # noqa: F401

STATE_TOPIC = 'vda5050/v3/eyetoarm/amr_1/state'


def _no_nan(_):
    raise ValueError('표준 JSON이 아닌 수')


def _strict_json(obj) -> dict:
    """엄격한 해석기처럼: Infinity·NaN이 있으면 실패."""
    return json.loads(json.dumps(obj), parse_constant=_no_nan)


# ---- #351-1: orderUpdateId 1e400 ----

def test_351_order_update_id_infinity_is_dropped_not_crash(core):
    snap = robot_state()
    good = core.on_vda(STATE_TOPIC, snap, SEC)
    assert good == ''
    bad = json.loads(json.dumps(snap).replace('"orderUpdateId": 0', '"orderUpdateId": 1e400'))
    assert bad['orderUpdateId'] == float('inf')
    r = core.on_vda(STATE_TOPIC, bad, 2 * SEC)              # 예외 없이 버림
    assert r.startswith('VDA 메시지 버림')
    assert core.world.amrs['amr_1'].last_seen_ns == SEC     # 사본은 그대로
    for v in (float('nan'), 1.5, True, '3'):
        assert core.on_vda(STATE_TOPIC, {**snap, 'orderUpdateId': v}, 3 * SEC).startswith('VDA')


# ---- #351-2: 잠금 서비스 요청자 검사 ----

def _lock(core, zone, who, serial='', action='ACQUIRE', lease=''):
    return core.on_zone_lock({'zone_id': zone, 'requester': who, 'serial': serial,
                              'action': action, 'lease_id': lease}, SEC)


def test_351_zone_lock_refuses_unknown_requester(core):
    cmd(core, 'START', SEC)
    for zone, who, serial in (('HZ_CELL_1', '', ''), ('HZ_CELL_2', 'NOBODY', 'x'),
                              ('HZ_CELL_1', 'AMR', 'x'), ('HZ_CELL_1', 'arm', '')):
        r = _lock(core, zone, who, serial)
        assert (r.granted, r.reason, r.lease_id) == (False, 'BAD_REQUESTER', ''), (who, serial)
        assert core.world.zone_locks[zone].holder == 'NONE'
    assert _lock(core, 'HZ_CELL_1', 'AMR', 'amr_1').granted          # 아는 로봇은 그대로
    assert _lock(core, 'HZ_CELL_2', 'ARM').granted                    # 분류 팔도 그대로


# ---- #352-1: 객체가 아닌 상태 파일 ----

def test_352_state_file_not_an_object_starts_fresh(tmp_path):
    cfg = load_config(CONFIG_DIR)
    for text in ('[]', '5', '"x"'):
        path = tmp_path / f'state_{len(text)}.json'
        path.write_text(text, encoding='utf-8')
        c = AgentCore(cfg, build_world(cfg), store=persistence.Store(path))
        msg = c.restore(SEC)                                    # AttributeError로 끝나지 않음
        assert '복원 안 함' in msg and '새로 시작' in msg, msg
        assert not path.exists()                                # .bad-날짜로 옮김
        assert c.world.agent.mode == M.OFF


# ---- #352-2: 잠금 action 오타 ----

def test_352_zone_lock_unknown_action_is_refused_not_acquire(core):
    cmd(core, 'START', SEC)
    first = _lock(core, 'HZ_CELL_1', 'AMR', 'amr_1')
    assert (first.granted, first.lease_id) == (True, 'L1')
    until = core.world.zone_locks['HZ_CELL_1'].lease_until_ns
    for action in ('RELAESE', 'release', ''):
        r = core.on_zone_lock({'zone_id': 'HZ_CELL_1', 'requester': 'AMR', 'serial': 'amr_1',
                               'action': action, 'lease_id': 'L1'}, 5 * SEC)
        assert (r.granted, r.reason) == (False, 'BAD_ACTION'), action
    lock = core.world.zone_locks['HZ_CELL_1']
    assert (lock.lease_id, lock.lease_until_ns) == ('L1', until)    # 갱신도 반납도 안 됨
    assert _lock(core, 'HZ_CELL_1', 'AMR', 'amr_1', 'RELEASE', 'L1').granted


# ---- #352-3: stateOfCharge·위치 무한대 ----

def test_352_infinite_soc_or_position_is_dropped(core):
    assert core.on_vda(STATE_TOPIC, robot_state(), SEC) == ''
    for path in (('powerSupply', 'stateOfCharge'), ('mobileRobotPosition', 'x'),
                 ('mobileRobotPosition', 'y'), ('mobileRobotPosition', 'theta')):
        snap = robot_state()
        snap[path[0]][path[1]] = float('inf')
        assert core.on_vda(STATE_TOPIC, snap, 2 * SEC).startswith('VDA 메시지 버림'), path
        snap[path[0]][path[1]] = float('nan')
        assert core.on_vda(STATE_TOPIC, snap, 2 * SEC).startswith('VDA 메시지 버림'), path
    _strict_json(core.status(3 * SEC, 3 * SEC))               # status에 Infinity 없음


# ---- #352-4: SET_MAX_COUNT 상한 ----

def test_352_set_max_count_has_default_upper_limit(core):
    huge = cmd(core, 'SET_MAX_COUNT', part_class='BOLT_A', max_count=10 ** 400)
    assert (huge['accepted'], huge['reason']) == (False, 'OVER_LIMIT')
    over = cmd(core, 'SET_MAX_COUNT', part_class='BOLT_A', max_count=DEFAULT_MAX_COUNT_LIMIT + 1)
    assert over['reason'] == 'OVER_LIMIT'
    assert cmd(core, 'SET_MAX_COUNT', part_class='BOLT_A',
               max_count=DEFAULT_MAX_COUNT_LIMIT)['accepted']
    assert core.world.thresholds['BOLT_A'].max_count == DEFAULT_MAX_COUNT_LIMIT
