#!/usr/bin/env python3
"""Planes + cylinders on a real scan cloud (the sim's shape detection: scansim.prims, CGAL Efficient RANSAC).

    ./.venv/bin/python tools/realshapes.py runs/real/<scan>/raw_scan_ba          (folder with cloud.ply)
    ./.venv/bin/python tools/realshapes.py <dir> --voxel 1.0 --eps 0.6 --min-points 150

Thin the cloud to --voxel, normals from a 3 mm neighbourhood, RANSAC (planes + cylinders), each shape classified
and fitted. A Lego model is mostly flat faces + stud/axle cylinders (studs: r 2.4 mm, axles/pins: r 2.4 mm).
Writes <dir>/shapes/: shapes.json, shapes.png (points coloured by shape, grey = no shape),
freecad_shapes.py (FreeCAD macro), snapped.ply (points on a shape projected onto it = noise removed).
"""
import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np
import open3d as o3d

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from scansim.prims import classify, detect, freecad_macro, _basis   # noqa: E402


def snap(P, planes, cyls):
    """Project the points of each fitted shape onto it (noise across the surface removed)."""
    Q = P.copy()
    for pl in planes:
        i = pl["idx"]
        Q[i] -= np.outer((P[i] - pl["point"]) @ pl["normal"], pl["normal"])
    for c in cyls:
        i = c["idx"]
        rel = P[i] - c["point"]
        ax = np.outer(rel @ c["axis"], c["axis"])
        rad = rel - ax
        Q[i] = c["point"] + ax + rad / np.maximum(np.linalg.norm(rad, axis=1, keepdims=True), 1e-9) * c["radius"]
    return Q


def render(P, lab_col, path, W=900, H=650):
    """Two orthographic views, colour per shape."""
    def view(u, v, title):
        img = np.zeros((H, W, 3), np.uint8)
        lo, hi = np.percentile(u, [0.5, 99.5]); lo2, hi2 = np.percentile(v, [0.5, 99.5])
        s = min((W - 40) / max(hi - lo, 1), (H - 40) / max(hi2 - lo2, 1))
        x = (20 + (u - lo) * s).astype(int); y = (20 + (v - lo2) * s).astype(int)
        k = (x >= 0) & (x < W) & (y >= 0) & (y < H)
        order = np.argsort((lab_col[:, 0] == 90) & (lab_col[:, 1] == 90))[::-1]   # grey first, shapes on top
        order = order[k[order]]
        img[y[order], x[order]] = lab_col[order]
        cv2.putText(img, title, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        return img
    cv2.imwrite(str(path), np.hstack([view(P[:, 0], P[:, 1], "front"), view(P[:, 0], P[:, 2], "top")]))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scan", help="folder with cloud.ply (dottrack output)")
    ap.add_argument("--voxel", type=float, default=1.0)
    ap.add_argument("--eps", type=float, default=0.6, help="RANSAC distance tolerance, mm")
    ap.add_argument("--min-points", type=int, default=150)
    ap.add_argument("--zmax", type=float, default=None, help="drop points farther than this from the world origin (mm)")
    a = ap.parse_args()
    d = Path(a.scan)
    pc = o3d.io.read_point_cloud(str(d / "cloud.ply"))
    print(f"cloud: {len(pc.points)} points")
    pc = pc.voxel_down_sample(a.voxel)
    P = np.asarray(pc.points)
    if a.zmax:
        pc = pc.select_by_index(np.flatnonzero(np.linalg.norm(P, axis=1) < a.zmax))
    pc, _ = pc.remove_statistical_outlier(20, 2.0)
    pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=3.0, max_nn=30))
    pc.orient_normals_towards_camera_location(np.zeros(3))      # world origin = the first rig pose
    P, N = np.asarray(pc.points), np.asarray(pc.normals)
    print(f"thinned to {a.voxel} mm: {len(P)} points; RANSAC ...", flush=True)
    lab = detect(P, N, min_points=a.min_points, eps=a.eps, cluster_eps=3 * a.voxel)
    planes, cyls = classify(P, N, lab)
    out = d / "shapes"
    out.mkdir(exist_ok=True)
    rng = np.random.default_rng(1)
    col = np.full((len(P), 3), 90, np.uint8)
    for sh in planes:
        col[sh["idx"]] = rng.integers(60, 255, 3)
    for c in cyls:
        col[c["idx"]] = (0, 0, 255)                 # cylinders red (BGR)
    render(P, col, out / "shapes.png")
    on = np.zeros(len(P), bool)
    for sh in planes + cyls:
        on[sh["idx"]] = True
    Q = snap(P, planes, cyls)
    o3d.io.write_point_cloud(str(out / "snapped.ply"), o3d.geometry.PointCloud(o3d.utility.Vector3dVector(Q[on])))
    js = dict(points=len(P), on_shapes=int(on.sum()),
              planes=[dict(n=len(p["idx"]), normal=p["normal"].round(4).tolist(), point=p["point"].round(2).tolist(),
                           rms=round(p["rms"], 3)) for p in planes],
              cylinders=[dict(n=len(c["idx"]), axis=c["axis"].round(4).tolist(), point=c["point"].round(2).tolist(),
                              radius=round(c["radius"], 2), length=round(c["length"], 1), arc=round(c["arc"]),
                              rms=round(c["rms"], 3)) for c in cyls])
    (out / "shapes.json").write_text(json.dumps(js, indent=1))
    freecad_macro(planes, [dict(c, pipe=k) for k, c in enumerate(cyls)], out / "freecad_shapes.py")
    rp = np.array([p["rms"] for p in planes]) if planes else np.zeros(1)
    print(f"{len(planes)} planes (fit rms median {np.median(rp):.2f} mm), {len(cyls)} cylinders "
          f"(radii {sorted(round(c['radius'], 1) for c in cyls)[:20]}), {100 * on.mean():.0f}% of points on a shape "
          f"-> {out}")


if __name__ == "__main__":
    main()
