#!/usr/bin/env python3
"""objects.xml 의 메시를 볼록 조각으로 쪼개서 objects_coacd.xml 을 만든다.

MuJoCo 는 type="mesh" 충돌을 항상 볼록껍질로 바꾼다. 케이스의 움푹한 곳이나 퓨즈의 구멍은
그대로 메워진다. CoACD 로 메시를 "볼록한 조각 여러 개"로 근사해 두면, 조각들이 합쳐져
원래의 오목한 형상처럼 충돌한다 (sdf 플러그인과 달리 실행 시 굽는 시간이 없다).

    pip install coacd
    python3 rby1-sim/scene/coacd_decompose.py              # 기본값으로 다시 생성
    python3 rby1-sim/scene/coacd_decompose.py --threshold 0.03

- 입력: custom/objects.xml (위치/자세/질량/마찰의 단일 출처) 와 custom/meshes/*.stl
- 출력: custom/meshes/coacd/<이름>_###.stl 과 custom/objects_coacd.xml (덮어쓴다)
- 위치를 바꾸고 싶으면 objects.xml 을 고치고 이 스크립트를 다시 돌린다. 생성물을 직접
  고치면 다음 실행 때 날아간다.

threshold 가 작을수록 원형에 가깝지만 조각이 많아진다 (조각 수 = 충돌 geom 수).
0.05 기준 실측: 케이스 53312 tri -> 211 조각 32 초, 퓨즈 7684 tri -> 21 조각 5 초.
"""
import argparse
import os
import struct
import time
import xml.etree.ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CUSTOM = os.path.join(HERE, "custom")
MESHES = os.path.join(CUSTOM, "meshes")
PARTS = os.path.join(MESHES, "coacd")


def read_stl(path):
    """binary STL -> (vertices, faces). 같은 좌표의 정점은 합친다."""
    d = open(path, "rb").read()
    n = struct.unpack("<I", d[80:84])[0]
    if 84 + 50 * n != len(d):
        raise SystemExit(f"{path}: binary STL 이 아니다. stl_to_binary.py 로 변환할 것")
    tri = np.frombuffer(d[84:], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]), count=n)
    v = tri["v"].reshape(-1, 3).astype(np.float64)
    uniq, inv = np.unique(np.round(v, 7), axis=0, return_inverse=True)
    f = inv.reshape(-1, 3)
    keep = (f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])
    return uniq, f[keep]


def write_stl(path, verts, faces):
    v = verts[faces]
    n = np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0])
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    ln[ln == 0] = 1.0
    rec = np.zeros(len(faces), dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    rec["n"] = n / ln
    rec["v"] = v.reshape(-1, 9)
    with open(path, "wb") as fh:
        fh.write(b"coacd part".ljust(80, b"\0"))
        fh.write(struct.pack("<I", len(faces)))
        fh.write(rec.tobytes())


def decompose(stl, prefix, threshold, resolution):
    import coacd

    coacd.set_log_level("error")
    verts, faces = read_stl(stl)
    t0 = time.perf_counter()
    parts = coacd.run_coacd(coacd.Mesh(verts, faces), threshold=threshold,
                            preprocess_mode="auto", resolution=resolution, merge=True)
    os.makedirs(PARTS, exist_ok=True)
    for old in os.listdir(PARTS):
        if old.startswith(prefix) and old.endswith(".stl"):
            os.remove(os.path.join(PARTS, old))
    for i, (pv, pf) in enumerate(parts):
        write_stl(os.path.join(PARTS, f"{prefix}{i:03d}.stl"),
                  np.asarray(pv, dtype=np.float64), np.asarray(pf, dtype=np.int64))
    print(f"  {os.path.basename(stl)}: {len(faces)} tri -> {len(parts)} 조각, {time.perf_counter()-t0:.0f} 초")
    return [f"{prefix}{i:03d}" for i in range(len(parts))]


def attrs(el, *names):
    return {k: el.get(k) for k in names if el.get(k) is not None}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--threshold", type=float, default=0.05, help="케이스: 작을수록 정밀, 조각 많음 (기본 0.05)")
    ap.add_argument("--threshold-fuse", type=float, default=None,
                    help="--fuse coacd 일 때 퓨즈 threshold (기본 --threshold)")
    ap.add_argument("--fuse", choices=("sdf", "coacd"), default="sdf",
                    help="퓨즈 충돌: sdf 가 기본. CoACD 로 쪼개면 조각 경계 때문에 쥔 퓨즈가 "
                         "옮기는 중에 빠져나온다 (0.05/0.15/0.3 전부 실패). SDF 는 굽는 데 13초.")
    ap.add_argument("--resolution", type=int, default=2000, help="CoACD 복셀 해상도 (기본 2000)")
    args = ap.parse_args()

    src = os.path.join(CUSTOM, "objects.xml")
    root = ET.parse(src).getroot()
    meshes = {m.get("name"): m for m in root.iter("mesh")}
    bodies = {b.get("name"): b for b in root.find("worldbody").iter("body")}

    print(f"CoACD threshold={args.threshold} resolution={args.resolution}")
    parts = {}
    todo = [("lline_case", "case_")] + ([] if args.fuse == "sdf" else [("lline_fuse", "fuse_")])
    for mesh_name, prefix in todo:
        mesh = meshes[mesh_name]
        # mesh file 경로는 model_v1.2.xml 기준(= scene/) 이라 HERE 에 붙인다
        stl = os.path.join(HERE, mesh.get("file"))
        parts[mesh_name] = (decompose(stl, prefix, args.threshold, args.resolution), mesh.get("scale", "1 1 1"))

    if args.fuse == "sdf":
        parts["lline_fuse"] = ([], meshes["lline_fuse"].get("scale", "1 1 1"))

    out = ['<!--',
           '  이 파일은 coacd_decompose.py 가 만든 것이다. 직접 고치지 말 것.',
           '  위치/자세/마찰은 custom/objects.xml 에서 읽어온다 (그쪽이 단일 출처).',
           '  충돌 geom 만 볼록 조각 여러 개로 바뀌어 있어서, 케이스 홈과 퓨즈 구멍이 살아 있다.',
           '  95_mujoco_teleop.py 의 기본값이다 (--sdf / --convex 로 다른 파일 강제).',
           '-->',
           '<mujoco>']
    if args.fuse == "sdf":
        out += ['  <!-- 퓨즈는 구멍까지 살리면서 쥐어지려면 SDF 여야 한다 (굽는 데 약 13초). -->',
                '  <extension>',
                '    <plugin plugin="mujoco.sdf.sdflib">',
                '      <instance name="lline_fuse_sdf"/>',
                '    </plugin>',
                '  </extension>']
    out += ['  <asset>']
    for mesh_name, (names, scale) in parts.items():
        out.append(f'    <mesh name="{mesh_name}_vis" file="{meshes[mesh_name].get("file")}" scale="{scale}"/>')
        for n in names:
            out.append(f'    <mesh name="{n}" file="custom/meshes/coacd/{n}.stl" scale="{scale}"/>')
    out.append("  </asset>")
    out.append("")
    out.append("  <worldbody>")

    table = bodies["table"]
    out.append(f'    <body name="table" pos="{table.get("pos")}">')
    for g in table.findall("geom"):
        a = " ".join(f'{k}="{v}"' for k, v in g.attrib.items())
        out.append(f"      <geom {a}/>")
    out.append("    </body>")
    out.append("")

    for body_name, mesh_name, vis_rgba in (("lline_case", "lline_case", "0.25 0.35 0.5 1"),
                                           ("lline_fuse", "lline_fuse", "0.9 0.5 0.1 1")):
        b = bodies[body_name]
        head = f'    <body name="{body_name}" pos="{b.get("pos")}"'
        if b.get("quat"):
            head += f' quat="{b.get("quat")}"'
        out.append(head + ">")
        for j in b.findall("freejoint"):
            out.append(f'      <freejoint name="{j.get("name")}"/>')
        # 충돌 파라미터는 objects.xml 의 충돌 geom(그룹 3 또는 메시 geom)에서 그대로 가져온다
        src_geom = next((g for g in b.findall("geom") if g.get("group") != "2"), None)
        keep = attrs(src_geom, "contype", "conaffinity", "condim", "friction", "priority", "solref", "solimp")
        if body_name == "lline_fuse":
            # 조각마다 mass 를 주면 합쳐져 버리므로 관성을 바디에 직접 박는다
            # (objects.xml 의 충돌 박스 크기 = 퓨즈 외형, 그 질량의 균일 직육면체)
            m = float(src_geom.get("mass", "0.05"))
            a, bb, c = (2 * float(s) for s in src_geom.get("size").split())
            ix = m / 12 * (bb * bb + c * c)
            iy = m / 12 * (a * a + c * c)
            iz = m / 12 * (a * a + bb * bb)
            out.append(f'      <inertial pos="0 0 0" mass="{m}" diaginertia="{ix:.6g} {iy:.6g} {iz:.6g}"/>')
        else:
            out.append(f'      <inertial pos="0 0 0" mass="{src_geom.get("mass", "0.6")}" diaginertia="0.01 0.01 0.01"/>')
        kv = " ".join(f'{k}="{v}"' for k, v in keep.items())
        if body_name == "lline_fuse" and not parts[mesh_name][0]:
            out.append(f'      <geom name="lline_fuse_geom" type="sdf" mesh="{mesh_name}_vis" mass="0"')
            out.append(f'            rgba="{vis_rgba}" {kv}>')
            out.append('        <plugin instance="lline_fuse_sdf"/>')
            out.append('      </geom>')
            out.append("    </body>")
            out.append("")
            continue
        out.append(f'      <geom name="{body_name}_visual" type="mesh" mesh="{mesh_name}_vis" mass="0"')
        out.append(f'            rgba="{vis_rgba}" group="2" contype="0" conaffinity="0"/>')
        for n in parts[mesh_name][0]:
            out.append(f'      <geom name="{n}_col" type="mesh" mesh="{n}" mass="0" group="3" rgba="0.4 0.8 0.4 0.35" {kv}/>')
        out.append("    </body>")
        out.append("")

    out.append("  </worldbody>")
    out.append("</mujoco>")
    dst = os.path.join(CUSTOM, "objects_coacd.xml")
    open(dst, "w", encoding="utf-8").write("\n".join(out) + "\n")
    total = sum(len(v[0]) for v in parts.values())
    print(f"  -> {os.path.relpath(dst, os.path.dirname(HERE))}  (충돌 geom {total} 개)")


if __name__ == "__main__":
    main()
