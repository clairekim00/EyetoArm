"""A 코드 검토 이슈 #351의 재현 절차를 그대로 옮긴 회귀 시험 (12/8)."""

import json

from test_core import SEC, cmd, core, robot_state  # noqa: F401

STATE_TOPIC = 'vda5050/v3/eyetoarm/amr_1/state'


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
