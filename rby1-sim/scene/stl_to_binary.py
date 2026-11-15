#!/usr/bin/env python3
"""ASCII STL -> binary STL 변환 (MuJoCo 는 binary STL 만 읽는다).

    python3 stl_to_binary.py in.stl [out.stl]   # out 생략 시 덮어씀

이미 binary 면 그대로 둔다. 외부 패키지 불필요.
"""
import struct
import sys


def is_ascii(data: bytes) -> bool:
    if not data[:5].lower() == b"solid":
        return False
    # binary 인데 헤더가 'solid' 로 시작하는 경우가 있어 크기로 한 번 더 확인
    if len(data) >= 84:
        n = struct.unpack("<I", data[80:84])[0]
        if 84 + 50 * n == len(data):
            return False
    return True


def main():
    src = sys.argv[1]
    dst = sys.argv[2] if len(sys.argv) > 2 else src
    data = open(src, "rb").read()
    if not is_ascii(data):
        print(f"{src}: already binary")
        if dst != src:
            open(dst, "wb").write(data)
        return
    facets, normal, verts = [], None, []
    for line in data.decode(errors="ignore").splitlines():
        t = line.split()
        if not t:
            continue
        if t[0] == "facet":
            normal, verts = tuple(map(float, t[2:5])), []
        elif t[0] == "vertex":
            verts.append(tuple(map(float, t[1:4])))
        elif t[0] == "endfacet":
            facets.append((normal, verts))
    with open(dst, "wb") as f:
        f.write(b"binary stl".ljust(80, b"\0"))
        f.write(struct.pack("<I", len(facets)))
        for n, vs in facets:
            f.write(struct.pack("<12fH", *n, *vs[0], *vs[1], *vs[2], 0))
    print(f"{src} -> {dst}: {len(facets)} faces")


if __name__ == "__main__":
    main()
