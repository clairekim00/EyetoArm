#!/usr/bin/env python3
"""warehouse_slam_v1 기록용 매핑 월드 만들기 (D, 2026-12-08).

저장소 최신 simulation/rack_preview/worlds/sort_warehouse_racks.sdf(랙 하부 차단 c_underside_block 3개 포함)를 읽어
세 가지만 바꿔 world/sort_warehouse_racks_v1rec.sdf 에 씀. 저장소 파일은 읽기만 함.
  ① Sensors 시스템(ogre2) 추가(라이다가 돌게)
  ② 셀 파레트 include pallet_p1·pallet_p2 제거(D 상세설계 §5.2 「지도에서 빼는 것: 파레트」)
  ③ 미리 놓인 amr1 include 제거(amr_spawn start_world:=false 가 라이다 0.06 사본으로 생성)
벽·랙(차단 상자 포함)·벨트·너트 상자·충전소·출하장 등 고정 설비와 모든 model 은 그대로(verify 가 확인).

    python3 make_world.py            # 쓰고 verify
    python3 make_world.py --verify   # 비교만
"""
import hashlib
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[4]   # <repo>/evaluation/logistics/map_coords/warehouse_slam_v1/record
SRC = ROOT / "simulation" / "rack_preview" / "worlds" / "sort_warehouse_racks.sdf"
DST = HERE / "world" / "sort_warehouse_racks_v1rec.sdf"
DROP = {"amr1", "pallet_p1", "pallet_p2"}
SENSORS = ('    <!-- v1 record 매핑 사본: 라이다용 Sensors(ogre2). UR5e 카메라도 함께 그려짐 → RTF 기록 -->\n'
           '    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">\n'
           '      <render_engine>ogre2</render_engine>\n    </plugin>\n')
LINES = {
    "amr1": '<include><uri>model://amr_lowdeck</uri><name>amr1</name><pose>-2.975 1.000 0 0 0 0</pose></include>',
    "pallet_p1": '<include><uri>model://pallet_bolt_ab</uri><name>pallet_p1</name><pose>0.16 -0.50 0 0 0 0</pose></include>',
    "pallet_p2": '<include><uri>model://pallet_bolt_ab</uri><name>pallet_p2</name>'
                 '<pose>0.16 0.50 0 0 0 3.141593</pose></include>',
}


def build():
    s = SRC.read_text()
    anchor = '    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>\n'
    assert s.count(anchor) == 1, "저장소 월드 모양이 예상과 다름(SceneBroadcaster)"
    s = s.replace(anchor, anchor + SENSORS, 1)
    for name, line in LINES.items():
        assert s.count(line) == 1, f"저장소 월드 모양이 예상과 다름({name})"
        s = s.replace(line, f"<!-- v1 record: {name} 제거 -->", 1)
    DST.parent.mkdir(exist_ok=True)
    DST.write_text(s)


def verify():
    a = ET.parse(SRC).getroot().find("world")
    b = ET.parse(DST).getroot().find("world")
    ok = a.get("name") == b.get("name") == "sort_cell"
    ok &= [ET.tostring(m) for m in a.findall("model")] == [ET.tostring(m) for m in b.findall("model")]
    ok &= sum(1 for c in b.iter("collision") if c.get("name") == "c_underside_block") == 3
    inc = lambda w: [(i.findtext("uri"), i.findtext("name"), i.findtext("pose")) for i in w.findall("include")]  # noqa
    ok &= [i for i in inc(a) if i[1] not in DROP] == inc(b) and len(inc(a)) == len(inc(b)) + 3
    pa = [p.get("filename") for p in a.findall("plugin")]
    pb = [p.get("filename") for p in b.findall("plugin")]
    ok &= pb == pa + ["gz-sim-sensors-system"]
    md5 = lambda p: hashlib.md5(p.read_bytes()).hexdigest()[:8]  # noqa: E731
    print(f"verify {DST.name}: src md5 {md5(SRC)} → dst md5 {md5(DST)}; model·랙 차단 3개 같음, "
          f"include = 저장소 − {sorted(DROP)}, plugin + Sensors → {'OK' if ok else 'DIFF'}")
    return 0 if ok else 1


if __name__ == "__main__":
    if "--verify" not in sys.argv:
        build()
    sys.exit(verify())
