"""Headless orthographic snapshot of a reconstruction: top / front / side views coloured by error."""
import sys
from pathlib import Path

import cv2
import numpy as np
import open3d as o3d


def snapshot(run, px_per_mm=6, pad=8, recon_dir="recon"):
    run = Path(run)
    pc = o3d.io.read_point_cloud(str(run / recon_dir / "cloud.ply"))
    P, C = np.asarray(pc.points), (np.asarray(pc.colors) * 255).astype(np.uint8)[:, ::-1]
    bb = o3d.io.read_triangle_mesh(str(run / "part.ply")).get_axis_aligned_bounding_box()
    lo, hi = bb.min_bound - pad, bb.max_bound + pad
    keep = np.all((P >= lo) & (P <= hi), axis=1) & (P[:, 2] > 0.5)  # part only, drop table
    P, C = P[keep], C[keep]
    views = []
    for name, (a, b, depth, flip) in {"top": (0, 1, 2, 1), "front": (0, 2, 1, -1), "side": (1, 2, 0, 1)}.items():
        W = int((hi[a] - lo[a]) * px_per_mm)
        H = int((hi[b] - lo[b]) * px_per_mm)
        img = np.full((H, W, 3), 255, np.uint8)
        order = np.argsort(P[:, depth] * flip)  # painter's: nearest drawn last
        u = ((P[order, a] - lo[a]) * px_per_mm).astype(int).clip(0, W - 1)
        v = (H - 1 - (P[order, b] - lo[b]) * px_per_mm).astype(int).clip(0, H - 1)
        img[v, u] = C[order]
        cv2.putText(img, name, (6, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 2)
        views.append(img)
    h = max(v.shape[0] for v in views)
    row = np.concatenate([np.pad(v, ((0, h - v.shape[0]), (0, 6), (0, 0)), constant_values=200) for v in views], 1)
    out = run / recon_dir / "snapshot.png"
    cv2.imwrite(str(out), row)
    return out


if __name__ == "__main__":
    print(snapshot(sys.argv[1], recon_dir=sys.argv[2] if len(sys.argv) > 2 else "recon"))
