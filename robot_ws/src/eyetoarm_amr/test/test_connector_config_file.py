"""패키지 설정 파일 config/vda_connector.yaml 시험: 도킹 자리·대기소 node 좌표가 준비 자세인지(A 결정 2026-12-03 「가」, #562·#564)."""
import math
from pathlib import Path

from eyetoarm_amr.settings import load_settings

CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'vda_connector.yaml'

# D config/logistics/layout.yaml v0 approach_points(준비 자세, 셀 x 0.16 — BD-05·#588). CHARGER_1 θ는 BA-07(앞으로 들어가기) +π/2
PRE = {
    'CELL_1': (0.16, -1.15, 1.5708),
    'CELL_2': (0.16, 1.15, -1.5708),
    'SHIP_1': (-7.425, 1.45, -1.5708),
    'SHIP_2': (-7.425, 0.30, -1.5708),
    'CHARGER_1': (-7.425, 4.85, 1.5708),
    'PARK': (-7.425, 4.85, 1.5708),          # PRE_PARK = PRE_CHARGER_1, 도킹 없이 대기(#564)
}
# 같은 파일의 자리 pose(도킹 목표 = 파레트·충전소 가운데). node 표에 이 값이 들어가면 일반 주행이 자리 안까지 들어감
SLOT_POSE = {
    'CELL_1': (0.16, -0.50),
    'CELL_2': (0.16, 0.50),
    'SHIP_1': (-7.425, 0.80),
    'SHIP_2': (-7.425, -0.35),
    'CHARGER_1': (-7.425, 5.50),
    'PARK': (-7.425, 5.50),                  # 충전소와 같은 자리(D BD-03)
}


def test_dock_nodes_are_staging_poses_not_slot_poses():
    """여섯 node(도킹 자리 다섯 + 대기소)가 준비 자세 값이고, 자리 pose에서 0.65 m 떨어져 있다(자리 pose 자체가 아님)."""
    table = load_settings(str(CONFIG), 'map').node_table

    assert set(table) == set(PRE)
    for node_id, (x, y, theta) in PRE.items():
        target = table[node_id]
        assert (target.x, target.y, target.theta) == (x, y, theta), node_id
        sx, sy = SLOT_POSE[node_id]
        assert math.isclose(math.hypot(target.x - sx, target.y - sy), 0.65, abs_tol=1e-9), node_id


def test_park_is_charger_staging_pose():
    """PARK는 CHARGER_1과 같은 좌표(충전소 앞 준비 자세)이고 충전 반경 0.8 m 안에 있다."""
    table = load_settings(str(CONFIG), 'map').node_table
    park, charger = table['PARK'], table['CHARGER_1']

    assert (park.x, park.y, park.theta) == (charger.x, charger.y, charger.theta)
    assert math.hypot(park.x - (-7.425), park.y - 5.50) < 0.8


def test_place_dock_poses_are_cell_slot_poses():
    """내려놓기 도킹 표(BA-08)는 셀 두 자리뿐이고 값은 D layout.yaml v0 자리 자세(map), 종류는 place_dock."""
    s = load_settings(str(CONFIG), 'map')

    assert s.place_dock_type == 'place_dock'
    assert set(s.place_docks) == {'CELL_1', 'CELL_2'}
    for node_id, theta in (('CELL_1', 1.5708), ('CELL_2', -1.5708)):
        pose = s.place_docks[node_id]
        assert (pose.x, pose.y, pose.theta, pose.frame) == (*SLOT_POSE[node_id], theta, 'map'), node_id
