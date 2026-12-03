"""#551 2번: 공급기 정리 영역을 C 실행기와 같은 상자 자리 표(bin_layout)에서 만든다.

- 표가 없으면 예전 고정 상자 영역(BIN_REGIONS·BIN_FLOOR_Z·BIN_TOP_Z) 그대로다.
- 파레트 판 표(config/robot/bin_layout_pallets.yaml)면 상자 바닥 0.10 m 위 부품도 지운다.
- 너트 개수용 NUT_BIN_REGION(#515)의 뜻은 바뀌지 않는다.
Gazebo 전송 모듈(gz.transport13)이 없으면 건너뛴다.
"""
from __future__ import annotations

import math
from pathlib import Path
from types import SimpleNamespace

import pytest

pytest.importorskip("gz.transport13")

from robot_server_package import gazebo_part_feeder as F  # noqa: E402
from robot_server_package.bin_layout import FIXED_LAYOUT, load_layout  # noqa: E402

ROOT = Path(__file__).resolve().parents[4]
PALLETS = load_layout(ROOT / "config" / "robot" / "bin_layout_pallets.yaml")


def region_delay(regions, xyz):
    """xyz를 담는 첫 정리 영역의 머무는 시간. 없으면 None(공급기 tick과 같은 판정)."""
    x, y, z = xyz
    return next((delay for (cx, cy), (hx, hy), delay, (low_z, high_z) in regions
                 if abs(x - cx) <= hx and abs(y - cy) <= hy and low_z <= z <= high_z), None)


def bare_feeder(snapshot, spawned, bin_layout=None):
    """Gazebo 생성자 없는 공급기: 자세는 정해 두고 지우기는 늘 성공. 표를 주면 그 정리 영역을 쓴다."""
    feeder = object.__new__(F.GazeboPartFeeder)
    if bin_layout is not None:
        feeder.clear_regions = F.clear_regions(bin_layout)
    feeder.run = "r"
    feeder.inlet = SimpleNamespace(snapshot_stamped=lambda: (dict(snapshot), 7))
    feeder.bin_entered, feeder.spawned = {}, dict(spawned)
    feeder.nut_counted, feeder.nut_arrivals = set(), []
    feeder.removed = []
    feeder._remove = lambda name: feeder.removed.append(name) or True
    return feeder


def test_no_layout_keeps_fixed_regions():
    """표가 없으면 정리 영역이 예전 고정 상자 상수(BIN_REGIONS, z 0.003~0.075)와 같다."""
    assert F.clear_regions() == F.FIXED_CLEAR_REGIONS
    assert F.GazeboPartFeeder.clear_regions == F.FIXED_CLEAR_REGIONS
    assert [r[:3] for r in F.FIXED_CLEAR_REGIONS] == list(F.BIN_REGIONS)
    assert {r[3] for r in F.FIXED_CLEAR_REGIONS} == {(0.003, 0.075)}


def test_fixed_layout_table_gives_the_same_regions():
    """고정 상자 표(FIXED_LAYOUT)로 만든 영역도 예전 상수와 같다(여유값이 고정 판에 맞음)."""
    made = F.clear_regions(FIXED_LAYOUT)
    assert len(made) == len(F.FIXED_CLEAR_REGIONS)
    for got, want in zip(made, F.FIXED_CLEAR_REGIONS):
        assert got[0] == pytest.approx(want[0]) and got[1] == pytest.approx(want[1])
        assert got[2] == want[2] and got[3] == pytest.approx(want[3])


def test_nut_region_meaning_unchanged():
    """너트 개수 영역(#515)은 주황 상자 그대로이고, 파레트 판 정리 영역의 첫 칸도 같은 주황 상자다."""
    assert F.NUT_BIN_REGION == ((0.55, 0.70), (0.075, 0.055), 1.0)
    assert F.clear_regions(PALLETS)[0][:3] == F.NUT_BIN_REGION


@pytest.mark.parametrize("bin_id", ["P1-A", "P2-B"])
@pytest.mark.parametrize("z", [0.105, 0.14, 0.17])
def test_pallet_bin_points_are_in_a_region(bin_id, z):
    """파레트 판 표의 P1-A·P2-B 안 점(z 0.10~0.18 사이)이 볼트 정리 영역(2 s)에 든다. 고정 영역에는 들지 않는다."""
    spot = next(s for s in PALLETS.bins if s.bin_id == bin_id)
    cx, cy = spot.center_xy_m
    regions = F.clear_regions(PALLETS)
    for dx, dy in ((0., 0.), (0.05, 0.07), (-0.05, -0.07)):
        assert region_delay(regions, (cx + dx, cy + dy, z)) == 2.0
        assert region_delay(F.FIXED_CLEAR_REGIONS, (cx + dx, cy + dy, z)) is None


def test_pallet_regions_exclude_outside_points():
    """파레트 상자 밖(벽 너머, 바닥 아래, 윗면 위)은 정리 영역이 아니다."""
    regions = F.clear_regions(PALLETS)
    cx, cy = next(s for s in PALLETS.bins if s.bin_id == "P1-A").center_xy_m
    for xyz in ((cx + 0.06, cy, 0.14), (cx, cy + 0.08, 0.14), (cx, cy, 0.10), (cx, cy, 0.18)):
        assert region_delay(regions, xyz) is None


def test_feeder_with_pallet_layout_removes_part_in_pallet_bin(monkeypatch):
    """파레트 판 표를 받은 공급기는 P1-A 상자(바닥 0.10) 안에 2 s 머문 볼트를 지운다. 고정 판 공급기는 그대로 둔다."""
    bolt = "part_supply_r_0"
    cx, cy = next(s for s in PALLETS.bins if s.bin_id == "P1-A").center_xy_m
    snapshot, spawned = {bolt: (cx, cy, 0.11)}, {bolt: "bolt_m3x20"}
    monkeypatch.setattr(F.time, "monotonic", lambda: 100.0)

    pallet = bare_feeder(snapshot, spawned, PALLETS)
    pallet.bin_entered = {bolt: (90.0, 2.0)}
    pallet.tick(spawn_enabled=False)
    assert pallet.removed == [bolt]

    fixed = bare_feeder(snapshot, spawned)
    fixed.bin_entered = {bolt: (90.0, 2.0)}
    fixed.tick(spawn_enabled=False)
    assert fixed.removed == [] and bolt not in fixed.bin_entered


def test_constructor_takes_bin_layout():
    """생성자가 bin_layout 인자를 받는다(sort_goal_receiver가 --bin-layout 표를 넘김)."""
    import inspect
    assert "bin_layout" in inspect.signature(F.GazeboPartFeeder.__init__).parameters
    assert math.isclose(F.CLEAR_FLOOR_ABOVE_M, F.BIN_FLOOR_Z)
