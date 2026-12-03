"""파레트별 붙이기·들기 순서, 처음 붙이기(system/add)와 다시 붙이기(attach 토픽), 도킹 확인, 시간 초과 시험(Gazebo 가짜)."""
import json
import threading

import pytest

from eyetoarm_amr.lift_sequence import LiftConfig, LiftIO, LiftSequencer

FAST = LiftConfig(attach_timeout_s=0.2, detach_timeout_s=0.2, lift_timeout_s=0.2)
P = 'pallet_bolt_a'
DOCKED = lambda p: (True, '도킹됨')  # noqa: E731  도킹 확인 가짜


class FakeGazebo:
    """명령을 기록하고, 설정에 따라 붙음·들기 판 위치를 바로 돌려준다(올림은 명령 0.05보다 2 mm 낮게, 이득 조정 뒤 가정)."""

    def __init__(self, attach_ok=True, detach_ok=True, lift_ok=True, add_ok=True, docked=True, loaded_height=0.048):
        """각 확인을 돌려줄지 정한다."""
        self.log = []
        self.attach_ok, self.detach_ok, self.lift_ok, self.add_ok, self.docked = attach_ok, detach_ok, lift_ok, add_ok, docked
        self.loads = []
        self.states = []
        self.loaded_height = loaded_height
        io = LiftIO(self.first_attach, self.attach, self.detach, self.lift, self.dock_check)
        self.seq = LiftSequencer(FAST, io, on_load_change=self.on_load)

    def on_load(self, pallet):
        """알림마다 붙은 파레트와 그때의 load_state JSON을 남긴다."""
        self.loads.append(pallet)
        self.states.append(json.loads(self.seq.load_state_json()))

    def first_attach(self, p):
        """system/add 기록, 설정이면 더하는 순간 붙음."""
        self.log.append(('add', p))
        if not self.add_ok:
            return False, 'gz model 실패'
        if self.attach_ok:
            self.seq.on_pallet_state(p, 'attached')
        return True, 'added'

    def attach(self, p):
        """attach 토픽 기록, 설정이면 attached."""
        self.log.append(('attach', p))
        if self.attach_ok:
            self.seq.on_pallet_state(p, 'attached')

    def detach(self, p):
        """detach 토픽 기록, 설정이면 detached."""
        self.log.append(('detach', p))
        if self.detach_ok:
            self.seq.on_pallet_state(p, 'detached')

    def lift(self, pos):
        """들기 판 명령 기록, 설정이면 위치 반영(올림은 loaded_height까지)."""
        self.log.append(('lift', pos))
        if self.lift_ok:
            self.seq.on_lift_position(self.loaded_height if pos > 0 else pos)

    def dock_check(self, p):
        """도킹 확인 가짜."""
        return (True, '도킹됨') if self.docked else (False, '도킹 아님')


def test_first_pick_uses_system_add_then_lifts():
    """처음 pick: system/add로 붙이고(attach 토픽 아님) 들기 판을 0.05 m로 올린다(0.048 m는 ±5 mm 안)."""
    g = FakeGazebo()
    res = g.seq.pick(P)
    assert res.ok, res.detail
    assert g.log == [('add', P), ('lift', 0.05)]
    assert g.seq.holding == P and g.loads[0] == P


def test_second_pick_uses_attach_topic():
    """한 번 붙였다 뗀 파레트는 다시 붙일 때 attach 토픽을 쓴다(플러그인은 이미 있음)."""
    g = FakeGazebo()
    g.seq.pick(P)
    g.seq.drop(P)
    g.log.clear()

    assert g.seq.pick(P).ok
    assert g.log[0] == ('attach', P)


def test_drop_order_lower_then_detach():
    """drop: 들기 판 0 내림 → 위치 확인 → 떼기 → 떨어짐 확인."""
    g = FakeGazebo()
    g.seq.pick(P)
    g.log.clear()

    res = g.seq.drop(P)
    assert res.ok, res.detail
    assert g.log == [('lift', 0.0), ('detach', P)]
    assert g.seq.holding is None and g.loads[-1] is None


def test_not_docked_does_not_attach():
    """도킹 확인이 안 되면 붙이지 않는다(attach는 거리와 상관없이 붙이므로, #506)."""
    g = FakeGazebo(docked=False)
    res = g.seq.pick(P)
    assert not res.ok and '도킹 확인 안 됨' in res.detail and g.log == []


def test_system_add_failure_reported():
    """system/add가 실패하면 들지 않음으로 실패한다."""
    g = FakeGazebo(add_ok=False)
    res = g.seq.pick(P)
    assert not res.ok and '플러그인 더하기 실패' in res.detail
    assert ('lift', 0.05) not in g.log


def test_pick_attach_timeout_does_not_lift():
    """붙음이 확인되지 않으면 시간 초과로 실패하고 들기 판을 올리지 않는다(들지 않음 확인)."""
    g = FakeGazebo(attach_ok=False)
    res = g.seq.pick(P)
    assert not res.ok and '붙음 확인 시간 초과' in res.detail
    assert ('lift', 0.05) not in g.log and g.seq.holding is None


def test_attach_timeout_detach_confirmed_reports_not_attached():
    """붙음 확인 시간 초과 → 떼기를 보내고 떨어짐 확인 → 「떼기 확인함」 실패, 붙음 False(연결부가 빠져나옴, #551 r2)."""
    g = FakeGazebo(attach_ok=False)
    res = g.seq.pick(P)

    assert not res.ok and '붙음 확인 시간 초과' in res.detail and '떼기 확인함' in res.detail
    assert g.log == [('add', P), ('detach', P)]
    assert g.seq.attach_unknown is None
    assert json.loads(g.seq.load_state_json()) == {'attached': False, 'pallet_id': None, 'lifted': False}


def test_attach_timeout_detach_unconfirmed_reports_unknown():
    """붙음 확인 시간 초과 → 떼기 보냈지만 떨어짐 확인 안 됨 → 「붙음 여부 모름」 실패, load_state attached null·그 파레트·
    lifted false(키는 그대로). 그 파레트 state를 다시 받으면 모름이 풀리고 알림이 나간다."""
    g = FakeGazebo(attach_ok=False, detach_ok=False)
    res = g.seq.pick(P)

    assert not res.ok and '떼기 확인 안 됨' in res.detail and '붙음 여부 모름' in res.detail
    assert ('lift', 0.05) not in g.log and g.seq.attach_unknown == P
    assert json.loads(g.seq.load_state_json()) == {'attached': None, 'pallet_id': P, 'lifted': False}
    assert g.states[-1] == {'attached': None, 'pallet_id': P, 'lifted': False}     # 모름을 알림

    g.seq.on_pallet_state(P, 'detached')
    assert g.seq.attach_unknown is None
    assert g.states[-1] == {'attached': False, 'pallet_id': None, 'lifted': False}


def test_late_attached_after_timeout_is_detached():
    """붙음 확인 시간 초과 뒤 늦게 온 attached는 보낸 떼기로 떨어진다: 떨어짐까지 기다려 붙지 않음으로 끝난다."""
    g = FakeGazebo(attach_ok=False, detach_ok=False)

    def late_then_detach(p):
        """떼기 명령을 받은 뒤 늦은 attached가 먼저 오고, 다른 스레드에서 detached가 뒤따름."""
        g.log.append(('detach', p))
        g.seq.on_pallet_state(p, 'attached')
        threading.Timer(0.05, g.seq.on_pallet_state, (p, 'detached')).start()
    g.seq._io.publish_detach = late_then_detach

    res = g.seq.pick(P)
    assert not res.ok and '떼기 확인함' in res.detail
    assert g.seq.holding is None and g.seq.attach_unknown is None
    assert ('lift', 0.05) not in g.log
    assert P in g.loads and g.loads[-1] is None          # 늦은 붙음과 떨어짐이 차례로 알려짐


def gazebo_like_detach(g):
    """Gazebo DetachableJoint처럼 떼기: 붙어 있을 때만 detached를 낸다(바뀔 때만 발행, 2026-12-02 확인)."""
    def detach(p):
        """붙어 있으면 detached, 이미 떨어져 있으면 메시지 없음."""
        g.log.append(('detach', p))
        if g.seq.holding == p:
            g.seq.on_pallet_state(p, 'detached')
    return detach


def test_already_detached_pallet_without_new_message_is_unknown():
    """① 한 번 떼어 둔 파레트(붙음 값 이미 False)의 붙음 확인 시간 초과: 떼기 뒤 새 detached가 없으면 「모름」(#551 r4).
    이전 값 False를 떼기 확인으로 치지 않는다."""
    g = FakeGazebo()
    assert g.seq.pick(P).ok and g.seq.drop(P).ok        # 붙음 값이 False로 남음
    g.attach_ok = False
    g.seq._io.publish_detach = gazebo_like_detach(g)

    res = g.seq.pick(P)
    assert not res.ok and '떼기 확인 안 됨' in res.detail and '붙음 여부 모름' in res.detail
    assert g.seq.attach_unknown == P
    assert json.loads(g.seq.load_state_json())['attached'] is None


def test_already_detached_pallet_with_new_detached_is_not_attached():
    """② 이미 False인 파레트라도 떼기 뒤 새 detached 메시지를 받으면 「떼기 확인함」, 붙음 False."""
    g = FakeGazebo()
    assert g.seq.pick(P).ok and g.seq.drop(P).ok
    g.attach_ok = False                                  # detach_ok는 참: 떼기마다 새 detached를 냄

    res = g.seq.pick(P)
    assert not res.ok and '떼기 확인함' in res.detail
    assert g.seq.attach_unknown is None
    assert json.loads(g.seq.load_state_json())['attached'] is False


def test_late_attached_then_ignored_detach_is_unknown():
    """③ 시간 초과 뒤 늦은 attached가 오고 바로 뒤 detach가 무시되어(붙이기 직후 떼기, 2026-12-02 확인) detached가 없으면
    「모름」으로 실패하고 붙음 상태는 False로 알리지 않는다(연결부가 움직이지 않음)."""
    g = FakeGazebo(attach_ok=False, detach_ok=False)
    assert g.seq.pick(P).ok is False                     # 첫 pick: 붙지 않고 떼기 확인도 없음 → 모름
    g.seq.on_pallet_state(P, 'detached')                 # 사람이 떼어 둠(모름 풂, 값 False)

    def late_attach_detach_ignored(p):
        """떼기 명령과 거의 같이 늦은 attached가 처리되고 떼기는 무시됨."""
        g.log.append(('detach', p))
        g.seq.on_pallet_state(p, 'attached')
    g.seq._io.publish_detach = late_attach_detach_ignored

    res = g.seq.pick(P)
    assert not res.ok and '떼기 확인 안 됨' in res.detail and '붙음 여부 모름' in res.detail
    assert json.loads(g.seq.load_state_json())['attached'] is not False
    assert ('lift', 0.05) not in g.log


def test_pick_lift_timeout_reports_attached():
    """붙었지만 들기 판이 안 올라오면 실패(붙은 채)로 알린다."""
    g = FakeGazebo(lift_ok=False)
    res = g.seq.pick(P)
    assert not res.ok and '붙은 채' in res.detail and g.seq.holding == P


def test_drop_detach_timeout():
    """떨어짐이 확인되지 않으면 drop 실패."""
    g = FakeGazebo(detach_ok=False)
    g.seq.pick(P)
    res = g.seq.drop(P)
    assert not res.ok and '떨어짐 확인 시간 초과' in res.detail


def test_second_pallet_refused_while_holding():
    """한 파레트를 붙인 채 다른 파레트를 pick하면 거부한다."""
    g = FakeGazebo()
    g.seq.pick(P)
    res = g.seq.pick('pallet_nut')
    assert not res.ok and '다른 파레트' in res.detail


def test_drop_of_not_held_pallet_refused():
    """붙어 있지 않은 파레트를 drop하면 거부한다."""
    g = FakeGazebo()
    res = g.seq.drop(P)
    assert not res.ok and '붙어 있지 않음' in res.detail


def test_unknown_pallet_refused():
    """설정에 없는 파레트 이름은 거부한다."""
    g = FakeGazebo()
    assert not g.seq.pick('pallet_x').ok


def test_bad_pallet_names_rejected_in_config():
    """토픽에 쓸 수 없는 파레트 이름('/' 등)은 설정에서 막는다."""
    with pytest.raises(ValueError):
        LiftConfig(pallets=('a/b',))


def test_state_arriving_later_from_other_thread():
    """붙음 상태가 다른 스레드에서 늦게 와도 기다렸다가 성공한다."""
    seq = None
    timers = []

    def first_attach(p):
        """0.05 s 뒤 다른 스레드에서 attached."""
        t = threading.Timer(0.05, lambda: seq.on_pallet_state(p, 'attached'))
        timers.append(t)
        t.start()
        return True, 'added'

    io = LiftIO(first_attach, lambda p: None, lambda p: None, lambda pos: seq.on_lift_position(pos), DOCKED)
    seq = LiftSequencer(FAST, io)
    assert seq.pick(P).ok
    for t in timers:
        t.join()


def test_unknown_state_text_ignored():
    """모르는 pallet/state 문자열·모르는 파레트는 무시한다."""
    g = FakeGazebo()
    g.seq.on_pallet_state(P, 'something')
    g.seq.on_pallet_state('pallet_x', 'attached')
    assert g.seq.holding is None


def test_concurrent_call_rejected():
    """들기 동작 중 또 부르면 바로 실패(동시에 두 동작 안 함)."""
    started = threading.Event()
    release = threading.Event()
    seq = None

    def first_attach(p):
        """풀어 줄 때까지 붙이기를 붙잡는다."""
        started.set()
        release.wait(1.0)
        seq.on_pallet_state(p, 'attached')
        return True, 'added'

    io = LiftIO(first_attach, lambda p: None, lambda p: None, lambda pos: seq.on_lift_position(pos), DOCKED)
    seq = LiftSequencer(FAST, io)
    worker = threading.Thread(target=seq.pick, args=(P,))
    worker.start()
    started.wait(1.0)

    res = seq.drop(P)
    release.set()
    worker.join()
    assert not res.ok and '다른 들기 동작 중' in res.detail


def test_load_state_json():
    """lift/load_state JSON에 attached·pallet_id(붙은 파레트)·lifted(올림 확인)."""
    g = FakeGazebo()
    assert json.loads(g.seq.load_state_json()) == {'attached': False, 'pallet_id': None, 'lifted': False}
    g.seq.pick(P)
    assert json.loads(g.seq.load_state_json()) == {'attached': True, 'pallet_id': P, 'lifted': True}


def test_lifted_follows_attach_lift_lower_detach():
    """붙음 → 올림 확인 → 내리기 시작 → 떼기 차례로 lifted·attached 알림이 나간다(BA-02)."""
    g = FakeGazebo()
    assert g.seq.pick(P).ok
    assert g.seq.drop(P).ok

    up = {'attached': True, 'pallet_id': P, 'lifted': False}
    lifted = {'attached': True, 'pallet_id': P, 'lifted': True}
    down = {'attached': False, 'pallet_id': None, 'lifted': False}
    assert g.states == [up, lifted, up, down]


def test_lifted_stays_false_when_lift_not_confirmed():
    """올림 확인에 실패하면 붙은 채 lifted는 false로 남는다(외곽을 바꾸지 않게)."""
    g = FakeGazebo(loaded_height=0.016)
    assert not g.seq.pick(P).ok
    assert json.loads(g.seq.load_state_json()) == {'attached': True, 'pallet_id': P, 'lifted': False}
    assert all(not s['lifted'] for s in g.states)


def test_lifted_cleared_when_pallet_detaches_unexpectedly():
    """들린 채 파레트가 떨어졌다는 상태가 오면 lifted도 false로 알린다."""
    g = FakeGazebo()
    g.seq.pick(P)

    g.seq.on_pallet_state(P, 'detached')
    assert g.states[-1] == {'attached': False, 'pallet_id': None, 'lifted': False}


def test_low_lift_fails_without_gain_fix():
    """짐 실은 들기 판이 0.016 m에서 멈추면(#506 이득 그대로) 0.05 m ±5 mm 확인에 실패한다."""
    g = FakeGazebo(loaded_height=0.016)
    res = g.seq.pick(P)
    assert not res.ok and '올림 시간 초과' in res.detail


def test_default_tolerance_is_5mm():
    """기본 들기 0.05 m(#542 r1)·허용 ±5 mm(A 결정 #512): 짐 실은 0.0455 m는 통과, 0.0445 m는 실패."""
    assert LiftConfig().lift_up_m == 0.05 and LiftConfig().lift_tolerance_m == 0.005
    assert FakeGazebo(loaded_height=0.0455).seq.pick(P).ok
    res = FakeGazebo(loaded_height=0.0445).seq.pick(P)
    assert not res.ok and '올림 시간 초과' in res.detail


def test_default_dock_check_refuses():
    """도킹 확인 함수를 주지 않으면 붙이지 않는다(확인 없이 붙이는 기본값 없음)."""
    calls = []
    io = LiftIO(lambda p: calls.append(p) or (True, ''), lambda p: None, lambda p: None, lambda pos: None)
    res = LiftSequencer(FAST, io).pick(P)
    assert not res.ok and '도킹 확인 안 됨' in res.detail and calls == []


def test_lift_tolerance_validated():
    """허용치가 0 이하이거나 올림·내림 간격 절반 이상이면 설정 오류(기본 0.05 m면 절반 0.025, #542 r1)."""
    with pytest.raises(ValueError):
        LiftConfig(lift_tolerance_m=0.0)
    with pytest.raises(ValueError):
        LiftConfig(lift_tolerance_m=0.025)
    with pytest.raises(ValueError):
        LiftConfig(lift_up_m=0.03, lift_tolerance_m=0.02)     # 예전 0.03 m에서의 경계
