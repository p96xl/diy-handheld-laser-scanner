"""Stitch several scans of the same part (turned between scans) into one cloud.

Uses only what real hardware has: each scan's cloud (in its own frame) and the dots it saw.
  dots    : the stickers move with the part, so scans share dots. Find the same constellation in both
            (pairwise distances, no IDs), Kabsch on the matches.            [how marker scanners merge]
  surface : FPFH features + RANSAC on the clouds (for scans that share no dots).
Then point-to-plane ICP on the overlap, and the scan is added to the model. Scans are added greedily:
next is the one that matches the model best.

The simulator's true part poses (part_pose.txt) are used ONLY to score the result.
Output is a run-like folder (part.ply + recon/cloud.ply), so `compare`, `view`, `shots` work on it.
"""
import json
import shutil
from pathlib import Path

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

from .scene import _escapes


# ------------------------------------------------------------------ dot constellations
def kabsch(A, B):
    """R, t with R @ A + t ~= B (rows are points)."""
    ca, cb = A.mean(0), B.mean(0)
    H = (A - ca).T @ (B - cb)
    U, _, Vt = np.linalg.svd(H)
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return R, cb - R @ ca


def match_dots(src, dst, tol=0.5, inlier_mm=1.0, iters=3000, seed=0):
    """Rigid transform taking the src dot set onto the dst dot set, from geometry alone.
    Returns (T 4x4, n_inliers) or (None, 0)."""
    if len(src) < 3 or len(dst) < 3:
        return None, 0
    rng = np.random.default_rng(seed)
    Dd = np.linalg.norm(dst[:, None] - dst[None], axis=2)
    pairs = np.argwhere(np.triu(Dd > 8.0))            # dst pairs, indexed by length
    plen = Dd[pairs[:, 0], pairs[:, 1]]
    order = np.argsort(plen)
    pairs, plen = pairs[order], plen[order]
    tree = cKDTree(dst)
    best, best_n = None, 0
    for _ in range(iters):
        i, j, k = rng.choice(len(src), 3, replace=False)
        dij, dik, djk = (np.linalg.norm(src[a] - src[b]) for a, b in ((i, j), (i, k), (j, k)))
        if min(dij, dik, djk) < 8.0:
            continue
        lo, hi = np.searchsorted(plen, dij - tol), np.searchsorted(plen, dij + tol)
        for a, b in pairs[lo:hi]:
            for a_, b_ in ((a, b), (b, a)):
                c = np.flatnonzero((np.abs(Dd[a_] - dik) < tol) & (np.abs(Dd[b_] - djk) < tol))
                for c_ in c:
                    R, t = kabsch(src[[i, j, k]], dst[[a_, b_, c_]])
                    d, _ = tree.query(src @ R.T + t)
                    n = int((d < inlier_mm).sum())
                    if n > best_n:
                        best_n, best = n, (R, t)
        if best_n >= max(8, 0.8 * min(len(src), len(dst))):
            break
    if best is None:
        return None, 0
    R, t = best
    for _ in range(3):                                # refine on all inliers
        d, j = tree.query(src @ R.T + t)
        m = d < inlier_mm
        if m.sum() < 3:
            break
        R, t = kabsch(src[m], dst[j[m]])
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T, int((tree.query(src @ R.T + t)[0] < inlier_mm).sum())


# ------------------------------------------------------------------ surfaces
def _prep(pc, voxel):
    p = pc.voxel_down_sample(voxel)
    p.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=voxel * 2.5, max_nn=30))
    f = o3d.pipelines.registration.compute_fpfh_feature(
        p, o3d.geometry.KDTreeSearchParamHybrid(radius=voxel * 5, max_nn=100))
    return p, f


def match_surface(src, dst, voxel=2.0):
    s, fs = _prep(src, voxel)
    d, fd = _prep(dst, voxel)
    reg = o3d.pipelines.registration
    r = reg.registration_ransac_based_on_feature_matching(
        s, d, fs, fd, True, voxel * 1.5, reg.TransformationEstimationPointToPoint(False), 3,
        [reg.CorrespondenceCheckerBasedOnEdgeLength(0.9), reg.CorrespondenceCheckerBasedOnDistance(voxel * 1.5)],
        reg.RANSACConvergenceCriteria(200000, 0.999))
    return r.transformation, r.fitness


def icp(src, dst, T0, steps=(2.0, 1.0, 0.5)):
    reg = o3d.pipelines.registration
    s, d = src.voxel_down_sample(0.5), dst.voxel_down_sample(0.5)
    for p in (s, d):
        p.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=1.5, max_nn=30))
    T, r = T0, None
    for dist in steps:
        r = reg.registration_icp(s, d, dist, T, reg.TransformationEstimationPointToPlane(reg.TukeyLoss(k=dist)),
                                 reg.ICPConvergenceCriteria(max_iteration=60))
        T = r.transformation
    return T, r.fitness, r.inlier_rmse


# ------------------------------------------------------------------ main
def _load(run, recon="recon"):
    run = Path(run)
    pc = o3d.io.read_point_cloud(str(run / recon / "cloud.ply"))
    ds = np.load(run / recon / "dots_seen.npz")["centers"] if (run / recon / "dots_seen.npz").exists() else np.zeros((0, 3))
    pose = np.loadtxt(run / "part_pose.txt") if (run / "part_pose.txt").exists() else None
    return dict(run=run, name=run.name, pc=pc, dots=ds, pose=pose)


def _transform_pc(pc, T):
    q = o3d.geometry.PointCloud(pc)
    q.transform(T)                     # also rotates the stored "towards scanner" vectors
    return q


def merge(runs, out, method="dots", use_icp=True, log=print, voxel=0.15, recon="recon"):
    scans = [_load(r, recon) for r in runs]
    out = Path(out)
    (out / "recon").mkdir(parents=True, exist_ok=True)
    ref = scans[0]
    shutil.copy(ref["run"] / "part.ply", out / "part.ply")
    model_pc = o3d.geometry.PointCloud(ref["pc"])
    model_dots = ref["dots"].copy()
    est = {0: np.eye(4)}
    how = {0: "reference"}
    left = list(range(1, len(scans)))
    while left:
        cands = []
        for i in left:
            s = scans[i]
            T, n = (match_dots(s["dots"], model_dots) if method == "dots" else (None, 0))
            cands.append((n, i, T))
        n, i, T = max(cands, key=lambda c: c[0])
        s = scans[i]
        if T is not None and n >= 5:
            how[i] = f"dots ({n} shared)"
        else:
            # no usable shared dots: surface features, against the model
            if method == "dots":
                i = left[0]
                s = scans[i]
            T, fit = match_surface(s["pc"], model_pc)
            how[i] = f"surface (fitness {fit:.2f})"
        if use_icp:
            T, fit, rmse = icp(s["pc"], model_pc, T)
            how[i] += f" + ICP (overlap {fit:.0%}, rms {rmse:.3f} mm)"
        est[i] = T
        model_pc += _transform_pc(s["pc"], T)
        d = s["dots"] @ T[:3, :3].T + T[:3, 3]
        if len(model_dots):
            dd, _ = cKDTree(model_dots).query(d)
            d = d[dd > 1.5]                               # new stickers only
        model_dots = np.concatenate([model_dots, d]) if len(d) else model_dots
        left.remove(i)
        log(f"  + {s['name']}: {how[i]}")

    model_pc = model_pc.voxel_down_sample(voxel)    # overlapping scans: thin to one point per voxel
    from .recon import remove_strays                  # specks the per-scan cleanup missed (thinning makes
    keep = remove_strays(np.asarray(model_pc.points))   # them count more: dense good points get merged)
    model_pc = model_pc.select_by_index(np.flatnonzero(keep))
    log(f"  merged cloud: dropped {(~keep).sum()} stray points")
    # ---- score against the truth (never used above)
    part0 = o3d.io.read_triangle_mesh(str(ref["run"] / "part.ply"))
    part0.compute_triangle_normals()
    samp = np.asarray(part0.sample_points_uniformly(200000).points)
    rc = o3d.t.geometry.RaycastingScene()
    rc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(part0))
    nrm = rc.compute_closest_points(o3d.core.Tensor(samp.astype(np.float32)))["primitive_normals"].numpy()
    outer = samp[_escapes(rc, samp, nrm.astype(np.float64))]   # outer surface (skip sealed crevices)
    rows = []
    for i, s in enumerate(scans):
        row = dict(scan=s["name"], how=how[i])
        if s["pose"] is not None and ref["pose"] is not None:
            T_true = ref["pose"] @ np.linalg.inv(s["pose"])          # scan i frame -> scan 0 frame
            q = outer[::50] @ np.linalg.inv(T_true)[:3, :3].T + np.linalg.inv(T_true)[:3, 3]   # part pts in scan i frame
            e = np.linalg.norm((q @ est[i][:3, :3].T + est[i][:3, 3]) - (q @ T_true[:3, :3].T + T_true[:3, 3]), axis=1)
            row.update(stitch_err_mean_mm=float(e.mean()), stitch_err_max_mm=float(e.max()))
        P = np.asarray(_transform_pc(s["pc"], est[i]).points)
        d, _ = cKDTree(P).query(outer) if len(P) else (np.full(len(outer), np.inf), None)
        row.update(alone_cov_1mm=float(np.mean(d < 1.0)), alone_cov_0p5mm=float(np.mean(d < 0.5)))
        rows.append(row)
    M = np.asarray(model_pc.points)
    d, _ = cKDTree(M).query(outer)
    dist = np.abs(rc.compute_signed_distance(o3d.core.Tensor(M.astype(np.float32))).numpy())
    rep = dict(scans=rows, merged=dict(points=len(M), cov_1mm=float(np.mean(d < 1.0)), cov_0p5mm=float(np.mean(d < 0.5)),
                                       err_mean_mm=float(dist.mean()), err_p95_mm=float(np.percentile(dist, 95)),
                                       within_0p3=float(np.mean(dist <= 0.3))), method=method)
    # merged cloud, coloured by error like recon's (blue good -> red >= 1 mm)
    x = np.clip(dist / 1.0, 0, 1)
    model_pc.colors = o3d.utility.Vector3dVector(np.stack([x, 1 - np.abs(2 * x - 1) * 0.6, 1 - x], 1))
    o3d.io.write_point_cloud(str(out / "recon" / "cloud.ply"), model_pc)
    (out / "recon" / "merge.json").write_text(json.dumps(rep, indent=1))
    txt = format_merge(rep)
    (out / "recon" / "report.txt").write_text(txt + "\n")
    return rep, txt


def format_merge(rep):
    L = [f"merge ({rep['method']}): outer surface covered within 1 mm / 0.5 mm, stitch error vs truth"]
    for r in rep["scans"]:
        se = (f"stitch err mean {r['stitch_err_mean_mm']:.3f} max {r['stitch_err_max_mm']:.3f} mm"
              if "stitch_err_mean_mm" in r else "")
        L.append(f"  {r['scan']:<24} alone {100 * r['alone_cov_1mm']:5.1f}% / {100 * r['alone_cov_0p5mm']:5.1f}%  "
                 f"{se}  | {r['how']}")
    m = rep["merged"]
    L.append(f"  {'MERGED':<24} {100 * m['cov_1mm']:5.1f}% / {100 * m['cov_0p5mm']:5.1f}%  "
             f"| {m['points']} pts, error vs STL mean {m['err_mean_mm']:.3f} p95 {m['err_p95_mm']:.3f} mm, "
             f"<=0.3 mm {100 * m['within_0p3']:.1f}%")
    return "\n".join(L)
