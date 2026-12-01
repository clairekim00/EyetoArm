#!/usr/bin/env python3
"""파레트 모델 SDF를 만든다(4~5주차 로봇 실행 기능, 로봇 실행 상세설계 §4.2).

치수는 모두 이 파일의 상수 한 곳에서 바꾼다. **가안이며, 지도·좌표 기능(담당자 D)과 함께 정한다**(A 결정 2026-12-01).
가안 출처는 A 작업 기록 #470 3.2절이다. 윗판 0.48 × 0.48 × 0.02 m, 다리 0.03 × 0.03 m 네 귀퉁이, 다리 안쪽 0.42 m,
윗판 밑면 0.20 m. 이 값은 이동 로봇이 다리 사이로 지나갈 폭에서 나왔다.

만드는 모델(원점 = 다리 바닥면 가운데, z 0이 바닥):
- `pallet`: 파레트만.
- `pallet_bolt_a`·`pallet_bolt_b`·`pallet_nut`: 파레트 윗판 가운데에 상자(`sort_bin_bolt_a`·`_bolt_b`·`sort_bin_nut`와 같은
  크기·색)를 **같은 링크로 묶은 모델**. 파레트 하나에 상자 하나다(A 결정 2026-12-01).
  - 상자를 따로 두고 마찰로 얹으면 들고 움직일 때 미끄러질 수 있다. 접촉 계산도 늘어난다(#456: 접촉이 비용을 1.5~5.9배로 키움).
  - 상자를 DetachableJoint로 하나 더 붙이면 플러그인·관절이 늘어난다.
  - 그래서 상자 충돌 모양 5개를 파레트 링크에 직접 넣었다. 상자는 파레트와 한 몸으로 움직인다.
  - 상자 안 부품은 시뮬 정리가 지우므로 상자만 따라오면 된다.

충돌 모양: 윗판 1 + 다리 4 = 5개(파레트), 상자가 있으면 + 바닥 1 + 벽 4 = 10개. 메시 충돌 없음.
DetachableJoint의 child_link 이름은 `link`다(scripts/amr_sdf.py가 이 이름으로 붙인다).

사용: python3 scripts/pallet_sdf.py        # simulation/models/pallet*/ 네 모델을 다시 쓴다
      python3 scripts/pallet_sdf.py --check  # 파일이 이 스크립트 출력과 같은지만 확인(다르면 종료 코드 1)
"""
import sys
from pathlib import Path

MODELS = Path(__file__).resolve().parent.parent / "simulation" / "models"

# ---- 파레트 치수(가안, 담당자 D와 함께 정함) ----
TOP_X = 0.48          # 윗판 가로(m)
TOP_Y = 0.48          # 윗판 세로(m)
TOP_T = 0.02          # 윗판 두께(m)
UNDERSIDE_Z = 0.20    # 윗판 밑면 높이(m). 이동 로봇 들기 판 올림 윗면 0.20 m와 같음(amr_lowdeck)
LEG = 0.03            # 다리 단면 한 변(m), 네 귀퉁이

# ---- 질량(가안, 근거 아래) ----
WOOD_DENSITY = 500.0  # kg/m³. 가안: 연목 합판 밀도 범위(약 400~600)의 가운데로 잡은 값
BIN_MASS = 0.3        # kg. 가안: 얇은 플라스틱 상자 하나의 무게로 잡은 값(근거 없음)

# ---- 상자(지금 모델 sort_bin_* 와 같은 크기, scripts/write_sim_model_sdfs.py bin_sdf) ----
BIN_X, BIN_Y, BIN_H, BIN_WALL = 0.16, 0.12, 0.08, 0.004
BINS = {  # 모델 이름 → (상자 모델 이름, ambient, diffuse) — 색은 write_sim_model_sdfs.py MATS와 같음
    "pallet_bolt_a": ("sort_bin_bolt_a", (0.108, 0.264, 0.504), (0.18, 0.44, 0.84)),
    "pallet_bolt_b": ("sort_bin_bolt_b", (0.126, 0.378, 0.228), (0.21, 0.63, 0.38)),
    "pallet_nut": ("sort_bin_nut", (0.546, 0.324, 0.102), (0.91, 0.54, 0.17)),
}
WOOD = ((0.45, 0.33, 0.20), (0.62, 0.47, 0.30))   # 겉색(ambient, diffuse)


def leg_inner_gap():
    """다리 안쪽 틈(m): (가로, 세로). 이동 로봇이 지나가는 폭."""
    return TOP_X - 2 * LEG, TOP_Y - 2 * LEG


def top_z():
    """윗판 윗면 높이(m). 상자 바닥이 놓이는 높이."""
    return UNDERSIDE_Z + TOP_T


def _fmt(v):
    """SDF용 수 글(불필요한 0 없이)."""
    return f"{v:.6g}"


def _box_inertia(m, x, y, z):
    """직육면체 관성 (ixx, iyy, izz)."""
    return m * (y * y + z * z) / 12, m * (x * x + z * z) / 12, m * (x * x + y * y) / 12


def _parts(with_bin):
    """(이름, 중심 x y z, 크기 x y z, 질량) 목록. 질량은 관성 합산에만 쓴다."""
    parts = [("top", (0, 0, UNDERSIDE_Z + TOP_T / 2), (TOP_X, TOP_Y, TOP_T), WOOD_DENSITY * TOP_X * TOP_Y * TOP_T)]
    lx, ly = TOP_X / 2 - LEG / 2, TOP_Y / 2 - LEG / 2
    for name, sx, sy in (("leg_pp", 1, 1), ("leg_pn", 1, -1), ("leg_np", -1, 1), ("leg_nn", -1, -1)):
        parts.append((name, (sx * lx, sy * ly, UNDERSIDE_Z / 2), (LEG, LEG, UNDERSIDE_Z),
                      WOOD_DENSITY * LEG * LEG * UNDERSIDE_Z))
    if with_bin:
        z0, w = top_z(), BIN_WALL
        shell = [("bin_floor", (0, 0, z0 + w / 2), (BIN_X, BIN_Y, w)),
                 ("bin_wall_py", (0, BIN_Y / 2 - w / 2, z0 + BIN_H / 2), (BIN_X, w, BIN_H)),
                 ("bin_wall_ny", (0, -(BIN_Y / 2 - w / 2), z0 + BIN_H / 2), (BIN_X, w, BIN_H)),
                 ("bin_wall_px", (BIN_X / 2 - w / 2, 0, z0 + BIN_H / 2), (w, BIN_Y, BIN_H)),
                 ("bin_wall_nx", (-(BIN_X / 2 - w / 2), 0, z0 + BIN_H / 2), (w, BIN_Y, BIN_H))]
        vols = [s[0] * s[1] * s[2] for _, _, s in shell]
        parts += [(n, c, s, BIN_MASS * v / sum(vols)) for (n, c, s), v in zip(shell, vols)]
    return parts


def mass_properties(with_bin):
    """(전체 질량, 질량 중심 z, ixx, iyy, izz) — 상자 조각들의 평행축 정리 합."""
    parts = _parts(with_bin)
    m = sum(p[3] for p in parts)
    cx = sum(p[3] * p[1][0] for p in parts) / m
    cy = sum(p[3] * p[1][1] for p in parts) / m
    cz = sum(p[3] * p[1][2] for p in parts) / m
    ixx = iyy = izz = 0.0
    for _, (x, y, z), (sx, sy, sz), pm in parts:
        a, b, c = _box_inertia(pm, sx, sy, sz)
        dx, dy, dz = x - cx, y - cy, z - cz
        ixx += a + pm * (dy * dy + dz * dz)
        iyy += b + pm * (dx * dx + dz * dz)
        izz += c + pm * (dx * dx + dy * dy)
    return m, cz, ixx, iyy, izz


def model_sdf(name):
    """모델 이름(`pallet` 또는 BINS의 키)의 SDF 글."""
    with_bin = name in BINS
    m, cz, ixx, iyy, izz = mass_properties(with_bin)
    ix, iy = leg_inner_gap()
    out = ['<?xml version="1.0"?>',
           '<!-- scripts/pallet_sdf.py가 만든 파일. 직접 고치지 말고 스크립트 상수를 바꾼 뒤 다시 만든다.',
           f'  파레트 치수는 가안(지도·좌표 기능 담당자 D와 함께 정함, A 결정 2026-12-01; 출처 A 작업 기록 #470 3.2절):',
           f'  윗판 {_fmt(TOP_X)} x {_fmt(TOP_Y)} x {_fmt(TOP_T)} m, 밑면 {_fmt(UNDERSIDE_Z)} m, 다리 {_fmt(LEG)} x {_fmt(LEG)} m 네 귀퉁이,',
           f'  다리 안쪽 {_fmt(ix)} x {_fmt(iy)} m. 원점 = 다리 바닥면 가운데. 링크 이름 link(DetachableJoint child_link).',
           f'  질량 {m:.3f} kg은 가안: 나무 밀도 {_fmt(WOOD_DENSITY)} kg/m³로 셈' + (f', 상자 {_fmt(BIN_MASS)} kg(근거 없음).' if with_bin else '.'),
           '  관성은 상자 조각들의 평행축 정리 합(스크립트가 셈). 충돌 모양은 상자(box)만, 메시 없음.']
    if with_bin:
        bin_model, amb, dif = BINS[name]
        out.append(f'  윗판 가운데의 상자는 {bin_model}와 같은 크기({_fmt(BIN_X)} x {_fmt(BIN_Y)} x {_fmt(BIN_H)} m, 벽 {_fmt(BIN_WALL)} m)·색이고')
        out.append('  파레트와 같은 링크(한 몸)다: 들고 움직일 때 미끄러지지 않고 접촉·관절이 늘지 않는다(pallet_sdf.py 머리 설명).')
    out += ['-->', '<sdf version="1.9">', f'  <model name="{name}">', '    <link name="link">',
            '      <inertial>', f'        <pose>0 0 {cz:.6f} 0 0 0</pose>', f'        <mass>{m:.6f}</mass>',
            f'        <inertia><ixx>{ixx:.6g}</ixx><ixy>0</ixy><ixz>0</ixz><iyy>{iyy:.6g}</iyy><iyz>0</iyz><izz>{izz:.6g}</izz></inertia>',
            '      </inertial>']
    for pname, (x, y, z), (sx, sy, sz), _ in _parts(with_bin):
        geo = f'<geometry><box><size>{_fmt(sx)} {_fmt(sy)} {_fmt(sz)}</size></box></geometry>'
        out.append(f'      <collision name="{pname}"><pose>{_fmt(x)} {_fmt(y)} {_fmt(z)} 0 0 0</pose>{geo}</collision>')
        if not pname.startswith("bin_"):
            out.append(f'      <visual name="{pname}_visual"><pose>{_fmt(x)} {_fmt(y)} {_fmt(z)} 0 0 0</pose>{geo}')
            out.append(f'        <material><ambient>{" ".join(map(_fmt, WOOD[0]))} 1</ambient>'
                       f'<diffuse>{" ".join(map(_fmt, WOOD[1]))} 1</diffuse></material></visual>')
    if with_bin:
        out += [f'      <visual name="bin_visual"><pose>0 0 {_fmt(top_z())} 0 0 0</pose>',
                '        <geometry><mesh><uri>model://sort_bin/meshes/bin.stl</uri></mesh></geometry>',
                f'        <material><ambient>{" ".join(map(_fmt, amb))} 1</ambient><diffuse>{" ".join(map(_fmt, dif))} 1</diffuse>'
                '<specular>0.3 0.3 0.3 1</specular></material>',
                '      </visual>']
    out += ['    </link>', '  </model>', '</sdf>', '']
    return "\n".join(out)


def model_config(name):
    """model.config 글."""
    desc = ("Pallet (provisional size, to be fixed with the map/coordinates function)." if name == "pallet" else
            f"Pallet carrying one {BINS[name][0]} bin as a single link (provisional size).")
    return ('<?xml version="1.0"?>\n<model>\n'
            f'  <name>{name}</name>\n  <version>1.0</version>\n  <sdf version="1.9">model.sdf</sdf>\n'
            f'  <description>{desc} Generated by scripts/pallet_sdf.py.</description>\n</model>\n')


def names():
    """만드는 모델 이름 목록."""
    return ["pallet", *BINS]


def main(argv):
    """모델 파일을 쓰거나(--check면) 같은지 확인한다."""
    check = "--check" in argv
    bad = []
    for name in names():
        d = MODELS / name
        files = {d / "model.sdf": model_sdf(name), d / "model.config": model_config(name)}
        for path, text in files.items():
            if check:
                if not path.exists() or path.read_text(encoding="utf-8") != text:
                    bad.append(str(path))
            else:
                d.mkdir(parents=True, exist_ok=True)
                path.write_text(text, encoding="utf-8")
    if bad:
        print("다름:", *bad, sep="\n  ")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
