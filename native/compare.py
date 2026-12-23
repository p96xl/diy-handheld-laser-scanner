#!/usr/bin/env python3
"""Native replay output vs the Python tracker's on the same features.   compare.py PY_DIR NATIVE_DIR [--cloud]"""
import sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "tools")]
import numpy as np
P, N = Path(sys.argv[1]), Path(sys.argv[2])


def poses(f, extra):
    a = np.loadtxt(f, ndmin=2)
    return {int(r[0]): (r[1] if extra else 1, r[1 + extra:].reshape(4, 4)) for r in a if np.isfinite(r[-16:]).all()}


def diff(a, b, what):
    c = sorted(k for k in set(a) & set(b) if a[k][0] and b[k][0])
    dt = np.array([np.linalg.norm(a[k][1][:3, 3] - b[k][1][:3, 3]) for k in c])
    # what matters on the part: how far a point 400 mm in front of the rig moves
    q = np.array([0, 0, 400, 1.0])
    dp = np.array([np.linalg.norm((a[k][1] @ q - b[k][1] @ q)[:3]) for k in c])
    print(f"{what}: {len(c)} poses in both (python only {sum(1 for k in a if a[k][0] and not (k in b and b[k][0]))}, native only "
          f"{sum(1 for k in b if b[k][0] and not (k in a and a[k][0]))}); difference on the part, mm: median {np.median(dp):.3f}, "
          f"p95 {np.percentile(dp, 95):.3f}, max {dp.max():.2f} (rig centre median {np.median(dt):.3f})")


diff(poses(P / "poses_online.txt", 4), poses(N / "poses_online.txt", 4), "while scanning")
diff(poses(P / "poses_final.txt", 0), poses(N / "poses_final.txt", 0), "final")
if "--cloud" in sys.argv:
    import dottrack as D
    from scipy.spatial import cKDTree
    out = {}
    for name, C in (("python", np.load(P / "cloud.npy")), ("native", np.fromfile(N / "cloud_raw.f32", "<f4").reshape(-1, 3))):
        if name == "native":
            C = C[cKDTree(C).query_ball_point(C, D.CLEAN_R, return_length=True, workers=8) >= D.CLEAN_K]
            np.save(N / "cloud.npy", C)
            D.preview(C, np.loadtxt(N / "dots.txt")[:, :3], N / "preview.png")
        out[name] = C
        print(f"{name}: {len(C)} points, surface thickness {D.thickness(C):.3f} mm")
    for a, b in (("native", "python"), ("python", "native")):
        d = cKDTree(out[b]).query(out[a][::20], workers=8)[0]
        print(f"{a} -> nearest {b} point, mm: median {np.median(d):.3f}, p95 {np.percentile(d, 95):.3f}, over 2 mm {100 * np.mean(d > 2):.2f}%")
