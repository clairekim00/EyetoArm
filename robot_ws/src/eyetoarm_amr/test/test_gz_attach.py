"""처음 붙이기(entity/system/add) 요청 글과 명령 순서 시험(명령 실행은 가짜)."""
import pytest

from eyetoarm_amr import gz_attach


def test_topics_match_506_bridge():
    """Gazebo 토픽은 amr1/pallet/<파레트>/{attach,detach,state}(#506 브리지와 같음)."""
    assert gz_attach.pallet_topic('/amr1/', 'pallet_nut', 'state') == 'amr1/pallet/pallet_nut/state'
    with pytest.raises(ValueError):
        gz_attach.pallet_topic('amr1', 'p', 'lift')


def test_request_uses_entity_id_and_escapes_quotes():
    """요청은 로봇을 엔티티 번호로 가리키고, innerxml에 세 토픽과 부모·자식 링크를 넣는다."""
    req = gz_attach.system_add_request(73, 'amr1', 'pallet_bolt_a')
    assert req.startswith('entity { id: 73 }')
    assert '<child_model>pallet_bolt_a</child_model>' in req
    assert '<attach_topic>amr1/pallet/pallet_bolt_a/attach</attach_topic>' in req
    assert 'filename: "gz-sim-detachable-joint-system"' in req


@pytest.mark.parametrize('bad', [0, -1, True, '73'])
def test_bad_entity_id_rejected(bad):
    """엔티티 번호는 양의 정수만(이름·bool 거부)."""
    with pytest.raises(ValueError):
        gz_attach.system_add_request(bad, 'amr1', 'p')


def test_model_entity_id_parse():
    """`gz model -m` 출력에서 Model: [번호]를 읽고, 없으면 ValueError."""
    assert gz_attach.model_entity_id('Requesting state...\nModel: [73]\n  - Name: amr1') == 73
    with pytest.raises(ValueError):
        gz_attach.model_entity_id('no such model')


def test_first_attach_runs_model_then_service():
    """first_attach는 gz model → gz service(system/add) 차례로 부르고 data: true면 성공."""
    calls = []

    def run(cmd, timeout):
        """명령 기록, 정해 둔 출력."""
        calls.append(cmd)
        return (0, 'Model: [73]') if cmd[1] == 'model' else (0, 'data: true')

    ok, why = gz_attach.first_attach('sort_cell', 'amr1', 'amr1', 'pallet_nut', 3.0, run)
    assert ok, why
    assert calls[0] == ['gz', 'model', '-m', 'amr1']
    assert calls[1][:3] == ['gz', 'service', '-s'] and calls[1][3] == '/world/sort_cell/entity/system/add'
    assert 'entity { id: 73 }' in calls[1][-1]


def test_first_attach_failures():
    """로봇을 못 찾거나 서비스가 true가 아니면 실패와 이유를 돌려준다."""
    assert gz_attach.first_attach('w', 'amr1', 'amr1', 'p', 1.0, lambda c, t: (1, 'not found'))[0] is False
    assert gz_attach.first_attach('w', 'amr1', 'amr1', 'p', 1.0, lambda c, t: (0, 'nothing'))[0] is False

    def run(cmd, timeout):
        """서비스만 false."""
        return (0, 'Model: [5]') if cmd[1] == 'model' else (0, 'data: false')

    ok, why = gz_attach.first_attach('w', 'amr1', 'amr1', 'p', 1.0, run)
    assert not ok and 'system/add 실패' in why


def test_run_command_missing_program():
    """없는 명령은 예외 없이 실패 코드로 돌려준다."""
    code, out = gz_attach.run_command(['/nonexistent/gz_507_test'], 1.0)
    assert code == -2 and 'FileNotFoundError' in out


def test_dock_by_distance_within_tolerance():
    """#506 도킹 자리(0.049 m)는 허용 0.10 m 안이라 확인됨."""
    ok, why = gz_attach.dock_by_distance((1.049, 0.0), (1.0, 0.0), 0.10)
    assert ok, why


def test_dock_by_distance_far_refused():
    """1.04 m 떨어진 채(#506: attach 토픽이 그래도 붙였음)는 확인 안 됨."""
    ok, why = gz_attach.dock_by_distance((-0.04, 0.0), (1.0, 0.0), 0.10)
    assert not ok and '1.040' in why


def test_dock_by_distance_unknown_or_stale_refused():
    """자세를 모르거나 오래된 자세면 확인 안 됨."""
    assert gz_attach.dock_by_distance(None, (1.0, 0.0), 0.1)[0] is False
    assert gz_attach.dock_by_distance((1.0, 0.0), (1.0, 0.0), 0.1, age_s=5.0)[0] is False
