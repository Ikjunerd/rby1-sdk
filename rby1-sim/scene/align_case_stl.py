#!/usr/bin/env python3
"""Bring a re-exported case STL into the frame the scene uses for custom/meshes/lline-lower-case.stl.

The scene (objects*.xml, 96_mujoco_replay.py's pin coordinates) assumes the case mesh is in
metres, centred on its bounding box, long side (0.26 m) along y. CAD re-exports tend to
come out in mm with the origin at a corner and the axes swapped. This script

  1. scales to metres if the mesh is obviously in mm,
  2. centres it on its bounding box,
  3. simplifies it to --max-faces triangles (MuJoCo loads at most 200000),
  4. tries the 8 axis-aligned turns/flips about z and keeps the one whose top-down height
     map matches the reference mesh best (median height difference over the footprint --
     robust to a few changed features, e.g. studs that were removed),

and writes the result as a binary STL.

    python3 rby1-sim/scene/align_case_stl.py windows/lower-case-assy-kimm-config.stl \
        rby1-sim/scene/custom/meshes/lower-case-assy-kimm-config.stl
"""
import argparse
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from coacd_decompose import read_stl, write_stl  # noqa: E402

REFERENCE = os.path.join(HERE, "custom", "meshes", "lline-lower-case.stl")
RES = 0.001   # height-map cell, m


def heightmap(v, lo, shape):
    """Max z per cell from the vertices (dense enough for a 1 mm grid on these meshes)."""
    hm = np.full(shape, np.nan)
    ij = np.floor((v[:, :2] - lo) / RES).astype(int)
    ok = (ij >= 0).all(1) & (ij[:, 0] < shape[0]) & (ij[:, 1] < shape[1])
    flat = np.full(shape[0] * shape[1], -np.inf)
    np.maximum.at(flat, ij[ok, 0] * shape[1] + ij[ok, 1], v[ok, 2])
    hm = flat.reshape(shape)
    hm[~np.isfinite(hm)] = np.nan
    return hm


def centred(v):
    return v - (v.min(0) + v.max(0)) / 2


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("src")
    ap.add_argument("dst")
    ap.add_argument("--reference", default=REFERENCE)
    ap.add_argument("--max-faces", type=int, default=120000,
                    help="Simplify above this (MuJoCo's STL limit is 200000; fewer also bakes the SDF faster)")
    args = ap.parse_args()

    v, f = read_stl(args.src)
    if np.ptp(v, axis=0).max() > 5:          # nothing here is 5 m long: it is in mm
        v = v * 0.001
        print("scaled mm -> m")
    v = centred(v)
    if len(f) > args.max_faces:
        # MuJoCo refuses STL files with more than 200000 faces.
        import fast_simplification  # pip install fast-simplification
        n0 = len(f)
        v, f = fast_simplification.simplify(v.astype(np.float32), f.astype(np.int32),
                                            target_reduction=1 - args.max_faces / n0)
        v = centred(v.astype(np.float64))
        print(f"simplified {n0} -> {len(f)} triangles")
    ref, _ = read_stl(args.reference)
    ref = centred(ref)

    half = np.maximum(np.abs(ref).max(0), np.abs(v).max(0))[:2] + 0.002
    lo = -half
    shape = tuple(np.ceil(2 * half / RES).astype(int))
    h_ref = heightmap(ref, lo, shape)

    best = None
    for k in range(4):
        c, s = np.cos(k * np.pi / 2), np.sin(k * np.pi / 2)
        for mirror in (False, True):
            R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
            if mirror:
                R = R @ np.diag([1, -1, 1])
            w = v @ R.T
            h = heightmap(w, lo, shape)
            both = ~np.isnan(h) & ~np.isnan(h_ref)
            if both.sum() < 0.5 * (~np.isnan(h_ref)).sum():
                continue
            err = float(np.median(np.abs(h[both] - h_ref[both])))
            ext = np.ptp(w, axis=0)
            print(f"turn {k * 90:3d} deg{' + mirror' if mirror else '         '}  extent {ext[0]:.3f} x {ext[1]:.3f}  "
                  f"median |dz| {err * 1000:.2f} mm  ({100 * np.mean(np.abs(h[both] - h_ref[both]) < 0.001):.0f}% cells within 1 mm)")
            if best is None or err < best[0]:
                best = (err, k, mirror, R)
    err, k, mirror, R = best
    if mirror:
        print("WARNING: the best match is mirrored -- a mirrored export flips the triangle winding.")
        f = f[:, ::-1]
    out = v @ R.T
    write_stl(args.dst, out, f)
    print(f"-> turn {k * 90} deg{' + mirror' if mirror else ''}, median |dz| {err * 1000:.2f} mm; "
          f"bounds {out.min(0).round(4)} .. {out.max(0).round(4)}; wrote {args.dst}")


if __name__ == "__main__":
    main()
