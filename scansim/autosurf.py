"""Auto-surface: the scan becomes exact CAD-style surfaces wherever a plane or cylinder really explains it.

  ./sim autosurf <run> [--box x0,y0,z0,x1,y1,z1] [--no-split] [--no-regular] [--no-edges]

Needs `./sim prims <run>` first (coarse whole-scan shapes). Steps:
  1. every coarse shape is refit on the full-resolution points that really sit on it, then CHECKED: noise
     averages out over a few mm, a wrong shape leaves a pattern (bulges, steps). Shapes that fail are split
     by a fine detection on their own points (a "flat" face that is really several pads at different heights).
  2. regularise: near-parallel / near-perpendicular directions made exact, cylinder axes snapped to them,
     then positions refit with the direction fixed.
  3. each surviving shape becomes a patch exactly on the shape, covering what the scan saw, small holes
     (stickers) filled; neighbouring flats are extended to their exact line of intersection -> sharp edges.
Outputs in <run>/<recon>/autosurf/: patches.ply (exact surfaces), shapes.json, report.txt, + truth check.
"""
import argparse
import json
import time
from pathlib import Path

import numpy as np
import open3d as o3d
from scipy import ndimage as ndi
from scipy.spatial import cKDTree

from .prims import _basis, fit_cylinder, detect, classify

CELL = 0.25          # patch raster (mm)
INL = 0.25           # a point is "on" a shape within this (mm)
GATE_RMS = 0.112   # good flats/cylinders sit at 0.08-0.11 mm; above that: mixed surfaces or glancing scans
HOLE_MM2 = 400.0     # enclosed holes smaller than this get filled (stickers ~ 80-200 mm2)
EDGE_MM = 5.0        # flats are extended at most this far to meet a neighbour


# ------------------------------------------------------------------ shape geometry
def surf_coords(sh, X):
    """(uv, signed offset, inverse) in the shape's own flat coordinates.  sh = (kind, vec, point, R, cut)"""
    kind, a, p0, R = sh[:4]
    u, w = _basis(a)
    Q = X - p0
    if kind == 0:
        return np.c_[Q @ u, Q @ w], Q @ a, lambda uv: p0 + uv[:, :1] * u + uv[:, 1:] * w
    t = Q @ a
    cut = sh[4] if len(sh) > 4 else 0.0
    th = (np.arctan2(Q @ w, Q @ u) - cut) % (2 * np.pi)
    off = np.linalg.norm(Q - t[:, None] * a, axis=1) - R
    inv = lambda uv: p0 + uv[:, 1:] * a + R * (np.cos(uv[:, :1] / R + cut) * u + np.sin(uv[:, :1] / R + cut) * w)
    return np.c_[th * R, t], off, inv


def _open_cut(sh, X):
    """cylinders: open the tube at its emptiest angle so the unrolled raster is one piece"""
    if sh[0] == 0:
        return sh
    kind, a, p0, R = sh[:4]
    u, w = _basis(a)
    Q = X - p0
    th = np.arctan2(Q @ w, Q @ u)
    h = np.histogram(th, 72, (-np.pi, np.pi))[0]
    return (kind, a, p0, R, -np.pi + (np.argmin(h) + .5) * 2 * np.pi / 72)


def _circle_fixed_axis(X, a):
    """cylinder with a given axis: centre + radius (Kasa then 3 Gauss-Newton steps)"""
    u, w = _basis(a)
    q = np.c_[X @ u, X @ w]
    A = np.c_[2 * q, np.ones(len(q))]
    c0, c1, k = np.linalg.lstsq(A, (q ** 2).sum(1), rcond=None)[0]
    c = np.array([c0, c1])
    R = np.sqrt(max(k + c @ c, 1e-9))
    for _ in range(3):
        d = q - c
        L = np.linalg.norm(d, axis=1)
        J = np.c_[-d / L[:, None], -np.ones(len(q))]
        x = np.linalg.lstsq(J, -(L - R), rcond=None)[0]
        c, R = c + x[:2], R + x[2]
    p0 = c[0] * u + c[1] * w + a * (X @ a).mean()
    return p0, R


def misfit(sh, X):
    """(rms of on-shape points, systematic misfit at 4 and 8 mm) -- noise averages out, a wrong shape doesn't"""
    uv, off, _ = surf_coords(sh, X)
    m = np.abs(off) < INL
    out = [float(np.sqrt(np.mean(off[m] ** 2))) if m.any() else 9.0]
    for cs in (4.0, 8.0):
        ij = np.floor(uv[m] / cs).astype(np.int64)
        key = (ij[:, 0] << 32) + ij[:, 1]
        _, inv, cnt = np.unique(key, return_inverse=True, return_counts=True)
        bm = (np.bincount(inv, off[m]) / cnt)[cnt >= (20 if cs == 4 else 60)]
        out.append(float(np.percentile(np.abs(bm), 90)) if len(bm) else 9.0)
    return out, m


def refit(sh, P, N, idx, min_pts=2000):
    """robust refit on full-res points; returns (shape, inlier idx, misfit) or None"""
    for thr in (0.6, 0.35, INL):
        off = surf_coords(sh, P[idx])[1]
        inl = idx[np.abs(off) < thr]
        if len(inl) < min_pts:
            return None
        if sh[0] == 0:
            c = P[inl].mean(0)
            n = np.linalg.svd(P[inl] - c, full_matrices=False)[2][2]
            sh = (0, n, c, 0.0)
        else:
            a, p0, R, _ = fit_cylinder(P[inl], N[inl], max_pts=20000)
            if not (1.0 < R < 400):
                return None
            sh = (1, a, p0, R)
    sh = _open_cut(sh, P[idx])
    mf, m = misfit(sh, P[idx])
    return sh, idx[m], mf


# ------------------------------------------------------------------ step 1: candidates, check, split
class GridIndex:
    """points binned in 8 mm cells: fast 'all points in this box'."""
    def __init__(self, P, cell=8.0):
        self.c = cell
        k = np.floor(P / cell).astype(np.int64)
        self.lo = k.min(0)
        k -= self.lo
        self.dim = k.max(0) + 1
        key = (k[:, 0] * self.dim[1] + k[:, 1]) * self.dim[2] + k[:, 2]
        self.order = np.argsort(key, kind="stable")
        self.sk = key[self.order]

    def box(self, lo, hi):
        a = np.clip(np.floor(lo / self.c).astype(np.int64) - self.lo, 0, self.dim - 1)
        b = np.clip(np.floor(hi / self.c).astype(np.int64) - self.lo, 0, self.dim - 1)
        out = []
        for i in range(a[0], b[0] + 1):
            for j in range(a[1], b[1] + 1):
                k0 = (i * self.dim[1] + j) * self.dim[2]
                s, e = np.searchsorted(self.sk, [k0 + a[2], k0 + b[2] + 1])
                out.append(self.order[s:e])
        return np.concatenate(out) if out else np.zeros(0, int)


def consistency(sh, P, inl, grid, cell=1.0):
    """of all scan points lying over the patch (within 1 mm of the surface), the share that is ON it.
    A fit to every other sweep stroke (ribbing), or one face of a stepped surface, scores low."""
    X = P[inl]
    near = grid.box(X.min(0) - 1, X.max(0) + 1)
    uv, off, _ = surf_coords(sh, P[near])
    m = np.abs(off) < 1.0
    near, uv, off = near[m], uv[m], off[m]
    uvi = surf_coords(sh, X)[0]
    o = uvi.min(0)
    ii = np.floor((uvi - o) / cell).astype(np.int64)
    occ = set(map(tuple, np.unique(ii, axis=0)))
    jj = np.floor((uv - o) / cell).astype(np.int64)
    over = np.fromiter((tuple(t) in occ for t in jj), bool, len(jj))
    if not over.any():
        return 0.0
    return float(np.mean(np.abs(off[over]) < INL))


def find_shapes(P, N, coarse, gate, split=True, grow=True, log=print, truth=None, min_consist=0.85):
    """coarse: list of (initial shape, point idx). Returns accepted [(shape, inlier idx, misfit)], candidate log."""
    acc, cand = [], []
    taken = np.zeros(len(P), bool)
    grid = GridIndex(P)

    def judge(sh0, idx, src):
        idx = idx[~taken[idx]]
        r = refit(sh0, P, N, idx)
        if r is None:
            return False
        sh, inl, mf = r
        ok = mf[0] < GATE_RMS and gate(mf)
        cons = consistency(sh, P, inl, grid) if ok or truth is not None else 0.0
        ok = ok and cons > min_consist
        row = dict(src=src, kind=int(sh[0]), n=int(len(inl)), rms=mf[0], sys4=mf[1], sys8=mf[2], cons=cons, ok=bool(ok))
        if truth is not None:
            proj = _project(sh, P[inl[:: max(1, len(inl) // 5000)]])
            row["err"] = float(truth(proj).mean())
        cand.append(row)
        if ok:
            acc.append((sh, inl, mf))
            taken[inl] = True
        return ok

    rejected = []
    for k, (sh0, idx) in enumerate(coarse):
        if not judge(sh0, idx, f"c{k}"):
            rejected.append(idx)
    log(f"  pass 1: {len(acc)} of {len(coarse)} coarse shapes pass the check")
    if split:
        n0 = len(acc)
        t0 = time.time()
        for k, idx in enumerate(rejected):
            idx = idx[~taken[idx]]
            if len(idx) < 4000:
                continue
            q = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P[idx]))
            q.normals = o3d.utility.Vector3dVector(N[idx])
            q = q.voxel_down_sample(0.4)
            Pd, Nd = np.asarray(q.points), np.asarray(q.normals)
            Nd = Nd / np.maximum(np.linalg.norm(Nd, axis=1, keepdims=True), 1e-9)
            if len(Pd) < 300:
                continue
            lab = detect(Pd, Nd, min_points=150, eps=0.15, cluster_eps=1.0, log=lambda *a: None)
            pl, cy = classify(Pd, Nd, lab)
            near = lab[cKDTree(Pd).query(P[idx], workers=-1)[1]]
            for s in pl + cy:
                L = lab[s["idx"][0]]
                sh0 = (0, s["normal"], s["point"], 0.0) if "normal" in s else (1, s["axis"], s["point"], s["radius"])
                judge(sh0, idx[near == L], f"s{k}")
        log(f"  pass 2 (split rejected shapes): +{len(acc) - n0} shapes  {time.time() - t0:.0f}s")
    if grow:
        n0 = len(acc)
        t0 = time.time()
        rest = np.flatnonzero(~taken)
        regions, nseed = grow_planes(P[rest], N[rest])
        for k, ridx in enumerate(regions):
            judge(ridx[0], rest[ridx[1]], f"g{k}")
        log(f"  pass 3 (multi-scale flat seeds, grown): {nseed} seed points, {len(regions)} regions, "
            f"+{len(acc) - n0} shapes  {time.time() - t0:.0f}s")
    return acc, cand


def _pca(X, nb):
    """per point: (normal, rms along it) of its neighbours nb (n, k)"""
    Q = X[nb] - X[nb].mean(1, keepdims=True)
    w, v = np.linalg.eigh(np.einsum("nki,nkj->nij", Q, Q) / nb.shape[1])
    return v[:, :, 0], np.sqrt(np.maximum(w[:, 0], 0))


def grow_planes(X, NX, voxel=0.5, scales=(16, 64, 256), chunk=100_000, min_region=300):
    """Multi-scale flatness, like short / medium / long moving averages: a point is a plane seed when its local
    plane at ~1, ~2 and ~4.5 mm agrees (same tilt, only noise-level scatter). Seeds are grown over neighbours
    that stay on the plane. Returns [((0, n, c, 0), full-res idx into X)], n seeds."""
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(X))
    pc.normals = o3d.utility.Vector3dVector(NX)
    pc = pc.voxel_down_sample(voxel)
    D = np.asarray(pc.points)
    if len(D) < scales[-1]:
        return [], 0
    tree = cKDTree(D)
    n_s, s_s = [], []
    nb12 = np.zeros((len(D), 12), int)
    for s in scales:
        nn = np.zeros((len(D), 3))
        ss = np.zeros(len(D))
        for a in range(0, len(D), chunk):
            nb = tree.query(D[a:a + chunk], k=s, workers=-1)[1]
            if s == scales[0]:
                nb12[a:a + chunk] = nb[:, 1:13]
            nn[a:a + chunk], ss[a:a + chunk] = _pca(D, nb)
        n_s.append(nn)
        s_s.append(ss)
    noise = np.median(s_s[0])
    agree = (np.abs((n_s[0] * n_s[2]).sum(1)) > 0.97) & (np.abs((n_s[1] * n_s[2]).sum(1)) > 0.99)
    flat = agree & (s_s[2] < 1.5 * noise + 0.01) & (s_s[1] < 1.3 * noise + 0.01)
    seeds = np.flatnonzero(flat)
    seeds = seeds[np.argsort(s_s[2][seeds])]
    lab = -np.ones(len(D), int)
    regions = []
    nrm = n_s[1]
    for sd in seeds:
        if lab[sd] >= 0:
            continue
        n, c = n_s[2][sd], D[sd]
        members = [sd]
        lab[sd] = len(regions)
        front = [sd]
        S1, S2, cnt, nxt = D[sd].copy(), np.outer(D[sd], D[sd]), 1, 64
        while len(front):
            cand = np.unique(nb12[front].ravel())
            cand = cand[lab[cand] < 0]
            if not len(cand):
                break
            ok = (np.abs((D[cand] - c) @ n) < 0.25) & (np.abs(nrm[cand] @ n) > 0.95) & flat[cand] | \
                 (np.abs((D[cand] - c) @ n) < 0.15) & (np.abs(nrm[cand] @ n) > 0.98)
            front = cand[ok]
            lab[front] = len(regions)
            members.extend(front.tolist())
            S1 += D[front].sum(0)
            S2 += D[front].T @ D[front]
            cnt += len(front)
            if cnt >= nxt:                                     # refit as the region doubles
                c = S1 / cnt
                n = np.linalg.eigh(S2 / cnt - np.outer(c, c))[1][:, 0]
                nxt *= 2
        if cnt < min_region:
            lab[members] = -2                                  # too small: don't let it block others, don't reseed
            continue
        regions.append((n, S1 / cnt))
    near = lab[tree.query(X, workers=-1)[1]]
    o = np.argsort(near, kind="stable")
    st = np.searchsorted(near[o], np.arange(len(regions) + 1))
    return [((0, regions[r][0], regions[r][1], 0.0), o[st[r]:st[r + 1]]) for r in range(len(regions))], len(seeds)


def _project(sh, X):
    kind, a, p0, R = sh[:4]
    Q = X - p0
    if kind == 0:
        return X - np.outer(Q @ a, a)
    t = Q @ a
    rad = Q - np.outer(t, a)
    return p0 + np.outer(t, a) + rad / np.linalg.norm(rad, axis=1, keepdims=True) * R


# ------------------------------------------------------------------ step 2: regularise
def regularise(acc, P, gate, tol_deg=2.0, log=print):
    """near-parallel -> parallel, near-perpendicular -> perpendicular, cylinder axes snapped to those directions.
    A shape keeps the new direction only if it still passes the check."""
    ct = np.cos(np.radians(tol_deg))
    st = np.sin(np.radians(tol_deg))
    order = np.argsort([-len(i) for _, i, _ in acc])
    dirs, wts = [], []                       # direction clusters (unit vectors, sign-free)
    assign = {}
    for k in order:
        v = acc[k][0][1]
        for j, d in enumerate(dirs):
            if abs(v @ d) > ct:
                assign[k] = j
                s = np.sign(v @ d)
                dirs[j] = d * wts[j] + s * v * len(acc[k][1])
                wts[j] += len(acc[k][1])
                dirs[j] /= np.linalg.norm(dirs[j])
                break
        else:
            assign[k] = len(dirs)
            dirs.append(v.copy())
            wts.append(len(acc[k][1]))
    # perpendicularity: each cluster (heaviest first) is made exactly perpendicular to heavier clusters it is
    # within tol of being perpendicular to
    co = np.argsort(wts)[::-1]
    fixed = []
    for j in co:
        d = dirs[j]
        perp = [dirs[i] for i in fixed if abs(d @ dirs[i]) < st]
        if len(perp) >= 2:
            c = np.cross(perp[0], perp[1])
            if np.linalg.norm(c) > 0.5:
                d = c / np.linalg.norm(c) * np.sign(c @ d)
        elif len(perp) == 1:
            d = d - (d @ perp[0]) * perp[0]
            d /= np.linalg.norm(d)
        dirs[j] = d
        fixed.append(j)
    out, changed, kept = [], 0, 0
    for k, (sh, idx, mf) in enumerate(acc):
        d = dirs[assign[k]] * np.sign(dirs[assign[k]] @ sh[1])
        X = P[idx]
        if sh[0] == 0:
            new = (0, d, X.mean(0), 0.0)
        else:
            p0, R = _circle_fixed_axis(X, d)
            new = _open_cut((1, d, p0, R), X)
        mf2, m = misfit(new, X)
        ang = np.degrees(np.arccos(min(1, abs(d @ sh[1]))))
        if ang < 1e-4:
            out.append((sh, idx, mf))
        elif mf2[0] < GATE_RMS and gate(mf2) and mf2[1] <= mf[1] + 0.01:
            out.append((new, idx, mf2))
            changed += 1
        else:
            out.append((sh, idx, mf))
            kept += 1
    log(f"  regularise: {len(dirs)} direction groups; {changed} shapes snapped, {kept} kept their own direction")
    return out


# ------------------------------------------------------------------ step 3: patches + edges
def _raster(sh, X, Pnear=None):
    """patch footprint: cells with points on the shape, small gaps closed, enclosed holes filled -- but never a
    cell where the scanner saw the surface somewhere else (a rib, lettering, a boss, a hole it saw into):
    only empty gaps (stickers, unscanned spots) are filled."""
    uv = surf_coords(sh, X)[0]
    o = uv.min(0) - EDGE_MM - 2 * CELL
    ij = ((uv - o) / CELL).astype(int)
    shp = ij.max(0) + 1 + int((EDGE_MM + 2 * CELL) / CELL)
    occ = np.zeros(shp, bool)
    occ[ij[:, 0], ij[:, 1]] = True
    cnt_in = np.zeros(shp, np.int32)
    np.add.at(cnt_in, (ij[:, 0], ij[:, 1]), 1)
    blocked = np.zeros(shp, bool)
    if Pnear is not None and len(Pnear):
        uvn, offn, _ = surf_coords(sh, Pnear)
        m = (np.abs(offn) > 0.4) & (np.abs(offn) < 8.0)
        jn = ((uvn[m] - o) / CELL).astype(int)
        ok = (jn >= 0).all(1) & (jn < shp).all(1)
        cnt_off = np.zeros(shp, np.int32)
        np.add.at(cnt_off, (jn[ok, 0], jn[ok, 1]), 1)
        blocked = (cnt_off >= 2) & (cnt_off >= cnt_in)
    occ = ndi.binary_closing(occ, np.ones((3, 3)), iterations=2)
    holes, nh = ndi.label(ndi.binary_fill_holes(occ) & ~occ)
    filled = 0.0
    if nh:
        area = ndi.sum(np.ones_like(holes), holes, range(1, nh + 1)) * CELL ** 2
        small = np.isin(holes, 1 + np.flatnonzero(area < HOLE_MM2))
        occ |= small
    occ &= ~blocked
    if nh:
        filled = (small & occ).sum() * CELL ** 2
    occ = ndi.binary_opening(occ, np.ones((5, 5)))          # strokes/whiskers thinner than ~1.2 mm go
    lab, nl = ndi.label(occ)                                 # solid regions only: no far-away islands that
    if nl > 1:                                               # merely lie in the same plane
        area = ndi.sum(np.ones_like(lab), lab, range(1, nl + 1)) * CELL ** 2
        keep = 1 + np.flatnonzero((area >= 50.0) & (area >= 0.05 * area.max()))
        occ = np.isin(lab, keep)
    return occ, o, filled


def edges(acc, rasters, P, log=print, min_angle=20.0):
    """extend neighbouring flats to their exact intersection line. Returns list of edge segments."""
    planes = [k for k, (sh, _, _) in enumerate(acc) if sh[0] == 0]
    if len(planes) < 2:
        return []
    # which flats are neighbours: inlier points within EDGE_MM of each other
    samp = {k: P[acc[k][1][:: max(1, len(acc[k][1]) // 4000)]] for k in planes}
    trees = {k: cKDTree(samp[k]) for k in planes}
    lo = {k: samp[k].min(0) - EDGE_MM for k in planes}
    hi = {k: samp[k].max(0) + EDGE_MM for k in planes}
    segs = []
    for i in planes:
        for j in planes:
            if j <= i or (lo[i] > hi[j]).any() or (lo[j] > hi[i]).any():
                continue
            na, nb = acc[i][0][1], acc[j][0][1]
            if abs(na @ nb) > np.cos(np.radians(min_angle)):
                continue
            close = trees[j].query(samp[i], distance_upper_bound=EDGE_MM)[0] < EDGE_MM
            if close.sum() < 20:
                continue
            # line of intersection
            dvec = np.cross(na, nb)
            dvec /= np.linalg.norm(dvec)
            A = np.vstack([na, nb, dvec])
            b = np.array([na @ acc[i][0][2], nb @ acc[j][0][2], dvec @ samp[i][close].mean(0)])
            L0 = np.linalg.solve(A, b)
            # the stretch of the line both flats run along
            ti = (samp[i][close] - L0) @ dvec
            closej = trees[i].query(samp[j], distance_upper_bound=EDGE_MM)[0] < EDGE_MM
            tj = (samp[j][closej] - L0) @ dvec
            t0, t1 = max(np.percentile(ti, 1), np.percentile(tj, 1)), min(np.percentile(ti, 99), np.percentile(tj, 99))
            if t1 - t0 < 3:
                continue
            ok = True
            for k, other_n in ((i, nb), (j, na)):
                sh = acc[k][0]
                occ, o, _ = rasters[k]
                # in-plane direction away from the edge, towards this flat's own points
                m = np.cross(dvec, sh[1])
                side = np.sign(np.median((samp[k] - L0) @ m))
                if side == 0:
                    ok = False
                    break
                gi, gj = np.indices(occ.shape)
                inv = surf_coords(sh, samp[k][:1])[2]
                cen = inv(o + (np.c_[gi.ravel(), gj.ravel()] + 0.5) * CELL)
                s = (cen - L0) @ m * side                    # >0: this flat's side of the edge
                t = (cen - L0) @ dvec
                along = (t > t0) & (t < t1)
                grow = (s > 0) & (s < EDGE_MM) & along
                grow = grow.reshape(occ.shape) & ndi.binary_dilation(occ, iterations=int(EDGE_MM / CELL))
                cut = ((s <= 0) & (s > -EDGE_MM) & along).reshape(occ.shape)
                rasters[k] = ((occ | grow) & ~cut, o, rasters[k][2])
            if ok:
                segs.append((L0 + t0 * dvec, L0 + t1 * dvec, i, j))
    log(f"  edges: {len(segs)} sharp edges between neighbouring flats")
    return segs


def mesh_patch(sh, occ, o, X0, segs_for):
    gi, gj = np.nonzero(occ)
    vid = -np.ones((occ.shape[0] + 1, occ.shape[1] + 1), int)
    corners = np.unique(np.r_[np.c_[gi, gj], np.c_[gi + 1, gj], np.c_[gi, gj + 1], np.c_[gi + 1, gj + 1]], axis=0)
    vid[corners[:, 0], corners[:, 1]] = np.arange(len(corners))
    inv = surf_coords(sh, X0)[2]
    V = inv(o + corners * CELL)
    # corners within a cell of an edge line are put exactly on it -> straight, sharp edge
    for a, b in segs_for:
        d = (b - a) / np.linalg.norm(b - a)
        t = np.clip((V - a) @ d, 0, np.linalg.norm(b - a))
        foot = a + np.outer(t, d)
        near = np.linalg.norm(V - foot, axis=1) < 0.75 * CELL * np.sqrt(2)
        V[near] = foot[near]
    a_, b_, c_, d_ = vid[gi, gj], vid[gi + 1, gj], vid[gi + 1, gj + 1], vid[gi, gj + 1]
    return V, np.r_[np.c_[a_, b_, c_], np.c_[a_, c_, d_]]


# ------------------------------------------------------------------ the rest: fine mesh in tiles
def rest_mesh(P, N, on, cell=0.3, tile=120.0, log=print):
    """Poisson mesh of the points no shape explains, tile by tile (bounded memory), with light smoothing.
    Surface next to an exact patch is left to the patch."""
    off = ~on
    lo, hi = P.min(0), P.max(0)
    nt = np.ceil((hi - lo) / tile).astype(int)
    grid = GridIndex(P, cell=tile / 4)
    Vs, Fs, nv = [], [], 0
    t0 = time.time()
    done = 0
    for i in range(nt[0]):
        for j in range(nt[1]):
            for k in range(nt[2]):
                a = lo + np.array([i, j, k]) * tile
                b = a + tile
                idx = grid.box(a - 3, b + 3)
                if len(idx) == 0:
                    continue
                X = P[idx]
                inb = ((X >= a - 3) & (X <= b + 3)).all(1)
                idx = idx[inb]
                r = idx[off[idx]]
                if len(r) < 500:
                    continue
                pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P[r]))
                pc.normals = o3d.utility.Vector3dVector(N[r])
                ext = (P[r].max(0) - P[r].min(0)).max()
                depth = int(np.clip(np.ceil(np.log2(ext * 1.1 / cell)), 5, 11))
                m, _ = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(pc, depth=depth, scale=1.1)
                V = np.asarray(m.vertices)
                d_rest = cKDTree(P[r]).query(V, workers=-1)[0]
                bad = (d_rest > 1.0) | ~((V >= a - 0.5) & (V < b + 0.5)).all(1)   # small overlap: no seams
                onp = idx[on[idx]]
                if len(onp):
                    bad |= cKDTree(P[onp]).query(V, workers=-1)[0] < d_rest
                m.remove_vertices_by_mask(bad)
                m.remove_unreferenced_vertices()
                if len(m.triangles) == 0:
                    continue
                m = m.filter_smooth_taubin(number_of_iterations=5)
                Vs.append(np.asarray(m.vertices))
                Fs.append(np.asarray(m.triangles) + nv)
                nv += len(m.vertices)
                done += 1
    log(f"  rest mesh: {done} tiles, {sum(len(f) for f in Fs) / 1e6:.1f} M triangles, {time.time() - t0:.0f}s")
    M = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(np.vstack(Vs)), o3d.utility.Vector3iVector(np.vstack(Fs)))
    M.compute_vertex_normals()
    return M


def _mesh_arrays(path):
    m = o3d.io.read_triangle_mesh(str(path))
    V, F = np.asarray(m.vertices, np.float32), np.asarray(m.triangles, np.int32)
    del m
    return V, F


def write_ply(path, V, F):
    """binary PLY from float32 vertices / int32 faces, written in pieces (no second copy of a big mesh)"""
    with open(path, "wb") as f:
        f.write((f"ply\nformat binary_little_endian 1.0\nelement vertex {len(V)}\n"
                 "property float x\nproperty float y\nproperty float z\n"
                 f"element face {len(F)}\nproperty list uchar int vertex_indices\nend_header\n").encode())
        f.write(np.ascontiguousarray(V, "<f4").tobytes())
        rec = np.dtype([("n", "u1"), ("i", "<i4", 3)])
        for a in range(0, len(F), 5_000_000):
            r = np.empty(min(5_000_000, len(F) - a), rec)
            r["n"] = 3
            r["i"] = F[a:a + len(r)]
            f.write(r.tobytes())


def build_model(run_dir, recon="recon", cell=0.3, log=print, remesh=None):
    """exact patches + fine mesh of the rest -> model.ply (and the rest alone as rest.ply).
    Memory: the scan cloud is freed before the merge; the merge works on plain float32/int32 arrays."""
    run_dir = Path(run_dir)
    rd = run_dir / recon
    out = rd / "autosurf"
    if remesh is None:
        remesh = not (out / "rest.ply").exists()
    if remesh:
        pc = o3d.io.read_point_cloud(str(rd / "cloud.ply"))
        P, N = np.asarray(pc.points), np.asarray(pc.normals)
        on = np.load(out / "on_shape.npy")
        R = rest_mesh(P, N, on, cell=cell, log=log)
        del pc, P, N, on
        o3d.io.write_triangle_mesh(str(out / "rest.ply"), R)
        del R
    Vp, Fp = _mesh_arrays(out / "patches.ply")
    Vr, Fr = _mesh_arrays(out / "rest.ply")
    write_ply(out / "model.ply", np.concatenate([Vp, Vr]), np.concatenate([Fp, Fr + len(Vp)]))
    msg = f"model: {len(Fp) / 1e6:.1f} M triangles exact + {len(Fr) / 1e6:.1f} M mesh -> {out / 'model.ply'}"
    if (run_dir / "part.ply").exists():
        part = o3d.io.read_triangle_mesh(str(run_dir / "part.ply"))
        rc = o3d.t.geometry.RaycastingScene()
        rc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(part))
        for name, V in (("exact", Vp), ("mesh", Vr)):
            V = V[:: max(1, len(V) // 2_000_000)]
            e = np.abs(rc.compute_distance(o3d.core.Tensor(V)).numpy())
            msg += f"\n  {name} vs true model: mean {e.mean():.3f} mm, p95 {np.percentile(e, 95):.3f}"
    with open(out / "report.txt", "a") as f:
        f.write(msg + "\n")
    log(msg)


# ------------------------------------------------------------------ main
def run(run_dir, recon="recon", box=None, split=True, regular=True, do_edges=True, sys_gate=0.05, grow=True, log=print):
    run_dir = Path(run_dir)
    rd = run_dir / recon
    pd = rd / "prims"
    out = rd / "autosurf" if box is None else rd / "autosurf_box"
    out.mkdir(exist_ok=True)
    t0 = time.time()
    Z = np.load(pd / "shapes.npz")
    thin = np.asarray(o3d.io.read_point_cloud(str(pd / "cloud_1.5mm.ply")).points)
    pc = o3d.io.read_point_cloud(str(rd / "cloud.ply"))
    if box is not None:
        pc = pc.crop(o3d.geometry.AxisAlignedBoundingBox(np.array(box[:3]) - 1, np.array(box[3:]) + 1))
    P, N = np.asarray(pc.points), np.asarray(pc.normals)
    log(f"  {len(P) / 1e6:.1f} M points  ({time.time() - t0:.0f}s)")
    nl = Z["label"][cKDTree(thin).query(P, workers=-1)[1]]
    o_ = np.argsort(nl, kind="stable")
    sl = nl[o_]
    starts = np.searchsorted(sl, np.arange(len(Z["kind"]) + 1))
    coarse = [((int(Z["kind"][s]), Z["vec"][s], Z["point"][s], float(Z["radius"][s])), o_[starts[s]:starts[s + 1]])
              for s in range(len(Z["kind"])) if starts[s + 1] - starts[s] >= 2000]
    truth = None
    if (run_dir / "part.ply").exists():
        part = o3d.io.read_triangle_mesh(str(run_dir / "part.ply"))
        rc = o3d.t.geometry.RaycastingScene()
        rc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(part))
        truth = lambda X: np.abs(rc.compute_distance(o3d.core.Tensor(np.asarray(X, np.float32))).numpy())
    gate = lambda mf: mf[1] < sys_gate
    acc, cand = find_shapes(P, N, coarse, gate, split=split, grow=grow, log=log, truth=truth)
    if regular:
        acc = regularise(acc, P, gate, log=log)
    gridr = GridIndex(P)
    rasters = []
    for sh, idx, _ in acc:
        X = P[idx]
        rasters.append(_raster(sh, X, P[gridr.box(X.min(0) - 1, X.max(0) + 1)]))
    del gridr
    filled = sum(r[2] for r in rasters)
    segs = edges(acc, rasters, P, log=log) if do_edges else []
    Vs, Fs, kinds, off = [], [], [], 0
    for k, (sh, idx, _) in enumerate(acc):
        occ, o, _ = rasters[k]
        V, F = mesh_patch(sh, occ, o, P[idx[:1]], [(a, b) for a, b, i, j in segs if k in (i, j)])
        Vs.append(V)
        Fs.append(F + off)
        kinds.append(np.full(len(V), k))
        off += len(V)
    if not acc:                                   # nothing passed: empty patches, the whole scan goes to the mesh
        log("  no shape passed the flatness check (surface not flat/cylindrical at the 0.05 mm level)")
        Vs, Fs, kinds = [np.zeros((0, 3))], [np.zeros((0, 3), int)], [np.zeros(0, int)]
    M = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(np.vstack(Vs)), o3d.utility.Vector3iVector(np.vstack(Fs)))
    M.compute_vertex_normals()
    if len(M.vertices):
        o3d.io.write_triangle_mesh(str(out / "patches.ply"), M)
    else:
        write_ply(out / "patches.ply", np.zeros((0, 3), np.float32), np.zeros((0, 3), np.int32))
    np.save(out / "patch_shape.npy", np.concatenate(kinds))
    on = np.zeros(len(P), bool)
    for _, idx, _ in acc:
        on[idx] = True
    np.save(out / "on_shape.npy", on)
    shapes = [dict(kind="plane" if sh[0] == 0 else "cylinder", vec=sh[1].tolist(), point=sh[2].tolist(),
                   radius=float(sh[3]), points=int(len(idx)), rms=mf[0], sys4=mf[1]) for sh, idx, mf in acc]
    (out / "shapes.json").write_text(json.dumps(dict(shapes=shapes, edges=[[a.tolist(), b.tolist(), i, j] for a, b, i, j in segs],
                                                     candidates=cand), indent=0))
    rep = [f"autosurf {run_dir.name}{' box ' + str(box) if box else ''}: {len(acc)} shapes "
           f"({sum(s['kind'] == 'plane' for s in shapes)} flats, {sum(s['kind'] == 'cylinder' for s in shapes)} cylinders), "
           f"{len(segs)} sharp edges, {on.mean() * 100:.0f}% of scan points on a shape, {filled:.0f} mm2 of holes filled, "
           f"{time.time() - t0:.0f}s"]
    if truth is not None and len(M.vertices):
        e = truth(np.asarray(M.vertices))
        rep.append(f"exact surfaces vs true model: mean {e.mean():.3f} mm, p95 {np.percentile(e, 95):.3f} mm")
    (out / "report.txt").write_text("\n".join(rep) + "\n")
    for r in rep:
        log(r)
    return out, acc, segs, P, on


def main(argv=None):
    ap = argparse.ArgumentParser(prog="sim autosurf")
    ap.add_argument("run")
    ap.add_argument("--recon", default="recon")
    ap.add_argument("--box", help="x0,y0,z0,x1,y1,z1 (mm): only this region")
    ap.add_argument("--no-split", action="store_true")
    ap.add_argument("--no-grow", action="store_true", help="skip pass 3 (multi-scale flat seeds + region growing)")
    ap.add_argument("--no-regular", action="store_true")
    ap.add_argument("--no-edges", action="store_true")
    ap.add_argument("--mesh", action="store_true", help="also mesh the rest and write model.ply (whole scan only)")
    ap.add_argument("--mesh-only", action="store_true", help="only (re)build model.ply from an earlier autosurf run")
    ap.add_argument("--cell", type=float, default=0.3, help="rest mesh cell size, mm")
    ap.add_argument("--remesh", action="store_true", help="--mesh-only: rebuild rest.ply even if it exists")
    a = ap.parse_args(argv)
    if a.mesh_only:
        return build_model(a.run, a.recon, a.cell, remesh=a.remesh)
    box = [float(v) for v in a.box.split(",")] if a.box else None
    run(a.run, a.recon, box, split=not a.no_split, regular=not a.no_regular, do_edges=not a.no_edges, grow=not a.no_grow)
    if a.mesh and box is None:
        build_model(a.run, a.recon, a.cell, remesh=True)


if __name__ == "__main__":
    main()
