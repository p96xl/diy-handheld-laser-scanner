"""Shape detection while the data is hot: planes and cylinders, found per frame from the raw laser lines.

Hot stage (per frame, scanner's own frame, before any pose is involved):
  each laser line is a string of 3D points in image order. Split it at gaps and jumps, then into pieces
  that are straight (laser plane cut a flat face -> a perfectly straight 3D segment) or arcs (cut a
  cylinder/sphere -> an ellipse/circle in the laser plane). "Straight" is judged against the noise of
  that very string (from its second differences), so it adapts to any rig.
  Both lines of the X straight and crossing on the same face = a plane from ONE frame.
World stage (after tracking): per-frame candidates are moved into the part frame with the tracked pose,
  merged, and refit on all supporting points; each gets a score (flatness/roundness vs noise, how many
  frames saw it, from how many directions, how big). Output is a keep/go list (primitives.json).
"""
import json
from pathlib import Path

import numpy as np


# ---------------------------------------------------------------- hot stage
def _noise(X):
    """Per-string noise from second differences (curvature over 2 samples is negligible)."""
    if len(X) < 5:
        return np.inf
    d2 = X[:-2] - 2 * X[1:-1] + X[2:]
    return float(np.median(np.linalg.norm(d2, axis=1)) / (0.6745 * np.sqrt(6)) * 1.15)


def _line_fit(X):
    c = X.mean(0)
    _, s, vt = np.linalg.svd(X - c, full_matrices=False)
    d = vt[0]
    r = (X - c) - np.outer((X - c) @ d, d)
    return c, d, np.linalg.norm(r, axis=1)


def _circle_fit_2d(Q):
    """Algebraic (Kasa) circle fit; returns centre, radius, residuals."""
    A = np.c_[2 * Q, np.ones(len(Q))]
    b = (Q ** 2).sum(1)
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    c = sol[:2]
    r = np.sqrt(max(sol[2] + c @ c, 1e-12))
    return c, r, np.linalg.norm(Q - c, axis=1) - r


def _split_straight(X, tol, min_n):
    """Recursive split until every piece is straight within tol (or too short)."""
    out, stack = [], [(0, len(X))]
    while stack:
        a, b = stack.pop()
        if b - a < min_n:
            continue
        c, d, r = _line_fit(X[a:b])
        if r.max() <= tol:
            out.append((a, b))
            continue
        i = a + int(np.argmax(r))
        i = min(max(i, a + 2), b - 2)
        stack += [(a, i), (i, b)]
    return sorted(out)


def hot_segments(X, uv, line, P, mm_per_px):
    """Straight segments and arcs on each laser line of one camera image. X in the rig frame."""
    S = P.get("shapes", {}) if isinstance(P.get("shapes"), dict) else {}
    min_len = S.get("min_len_mm", 4.0)
    out = []
    if len(X) < 10:
        return out
    for l in np.unique(line):
        idx = np.flatnonzero(line == l)
        if len(idx) < 10:
            continue
        o = idx[np.argsort(uv[idx, 1], kind="stable")]          # image order (one peak per row per line)
        Xl, ul = X[o], uv[o]
        step = np.linalg.norm(np.diff(Xl, axis=0), axis=1)
        dup = np.linalg.norm(np.diff(ul, axis=0), axis=1)
        brk = np.flatnonzero((dup > 3.0) | (step > max(1.0, 6 * mm_per_px)))
        for a, b in zip(np.r_[0, brk + 1], np.r_[brk + 1, len(Xl)]):
            if b - a < 10:
                continue
            Xs = Xl[a:b]
            sig = _noise(Xs)
            if not np.isfinite(sig):
                continue
            tol = max(3.0 * sig, 0.02)
            used = np.zeros(len(Xs), bool)
            # a whole run that is clearly an arc stays one arc (don't chop a curve into "straight" bits)
            if len(Xs) >= 12:
                a_ = _arc(Xs, sig)
                c0, d0, r0 = _line_fit(Xs)
                if a_ is not None and a_["rms"] < 0.75 * np.sqrt(np.mean(r0 ** 2)):
                    out.append(dict(kind="arc", laser=int(l), sigma=sig, **a_))
                    continue
            for s0, s1 in _split_straight(Xs, tol, 10):
                c, d, r = _line_fit(Xs[s0:s1])
                L = np.ptp((Xs[s0:s1] - c) @ d)
                lrms = np.sqrt(np.mean(r ** 2))
                if lrms > 0.02 and len(r) >= 8:              # straight only if a circle isn't clearly better
                    a_ = _arc(Xs[s0:s1], sig, min_angle=0)
                    if a_ is not None and a_["rms"] < 0.75 * lrms:
                        continue
                if L >= min_len and lrms < 1.6 * sig + 0.005:
                    out.append(dict(kind="line", laser=int(l), pts=Xs[s0:s1].astype(np.float32), c=c, d=d,
                                    rms=float(np.sqrt(np.mean(r ** 2))), sigma=sig, length=float(L)))
                    used[s0:s1] = True
            # arcs: what's left between straight pieces, in the laser plane
            free = np.flatnonzero(~used)
            if len(free) < 12:
                continue
            runs = np.split(free, np.flatnonzero(np.diff(free) > 1) + 1)
            for rr in runs:
                if len(rr) < 12:
                    continue
                a_ = _arc(Xs[rr], sig)
                if a_ is not None:
                    out.append(dict(kind="arc", laser=int(l), sigma=sig, **a_))
    return out


def _arc(Q3, sig, min_angle=25):
    """Circle in the string's own plane (= the laser plane). None unless it fits within the noise."""
    c3 = Q3.mean(0)
    _, _, vt = np.linalg.svd(Q3 - c3, full_matrices=False)
    Q = np.c_[(Q3 - c3) @ vt[0], (Q3 - c3) @ vt[1]]
    cc, R, res = _circle_fit_2d(Q)
    ang = np.ptp(np.unwrap(np.arctan2(*(Q - cc).T[::-1])))
    rms = float(np.sqrt(np.mean(res ** 2)))
    if rms < 1.8 * sig + 0.005 and 0.5 < R < 200 and ang > np.radians(min_angle):
        return dict(pts=Q3.astype(np.float32), centre=c3 + cc[0] * vt[0] + cc[1] * vt[1], radius=float(R),
                    plane_n=vt[2], rms=rms, angle=float(ang))
    return None


def frame_planes(segs, max_sep=40.0):
    """Plane candidates from ONE frame: straight segments from the two different lasers of the X that are
    coplanar (the gap between the two 3D lines is within their noise), near each other, and fit one plane.
    (They needn't touch: the X's crossing region and the dots break the lines up.)"""
    lines = [s for s in segs if s["kind"] == "line"]
    out = []
    for i in range(len(lines)):
        for j in range(i + 1, len(lines)):
            a, b = lines[i], lines[j]
            if a["laser"] == b["laser"]:
                continue
            n = np.cross(a["d"], b["d"])
            sn = np.linalg.norm(n)
            if sn < np.sin(np.radians(20)):
                continue
            n /= sn
            sig = max(a["sigma"], b["sigma"])
            if abs((b["c"] - a["c"]) @ n) > 3 * sig + 0.02:
                continue
            sep = np.min(np.linalg.norm(a["pts"][::4, None] - b["pts"][None, ::4], axis=2))
            if sep > max_sep:
                continue
            pts = np.r_[a["pts"], b["pts"]].astype(np.float64)
            c = pts.mean(0)
            _, _, vt = np.linalg.svd(pts - c, full_matrices=False)
            n = vt[2]
            rms = float(np.sqrt(np.mean(((pts - c) @ n) ** 2)))
            if rms > 1.6 * sig + 0.005:
                continue
            out.append(dict(n=n, c=c, rms=rms, n_pts=len(pts), segs=(i, j)))
    return out


# ---------------------------------------------------------------- world stage
def _xf(T, X):
    return X @ T[:3, :3].T + T[:3, 3]


def build_map(frames, T_est, ok, log=print):
    """frames[k] = list of hot segments (rig frame) for frame k (both cameras). Returns primitives."""
    # 1) plane candidates from single frames, moved into the part frame
    cands = []
    lines_w = []                                             # every straight segment, world frame
    arcs_w = []
    for k, segs in enumerate(frames):
        if not ok[k] or not segs:
            continue
        T = T_est[k]
        view = T[:3, 3]
        for s in segs:
            P = _xf(T, s["pts"].astype(np.float64))
            if s["kind"] == "line":
                lines_w.append((k, P, T[:3, :3] @ s["d"], s["sigma"], view))
            else:
                arcs_w.append((k, P, s["sigma"], view, s["radius"], _xf(T, s["centre"][None])[0]))
        for pc in frame_planes(segs):
            cands.append(dict(k=k, n=T[:3, :3] @ pc["n"], c=_xf(T, pc["c"][None])[0], rms=pc["rms"],
                              n_pts=pc["n_pts"], view=view))
    log(f"  shapes: {sum(len(f) for f in frames if f)} hot segments, {len(cands)} one-frame plane candidates")
    planes = _merge_planes(cands, lines_w)
    why = {}
    cyls = _fit_cylinders(arcs_w, why=why)
    log(f"  shapes: {len(arcs_w)} arcs -> cylinders: {why}")
    prims = [dict(id=i + 1, **p) for i, p in enumerate(sorted(planes, key=lambda p: -p["score"])
                                                         + sorted(cyls, key=lambda p: -p["score"]))]
    return prims


def _merge_planes(cands, lines_w, ang_deg=3.0, off_mm=0.6):
    if not cands:
        return []
    for c in cands:                                          # orient normals towards the scanner
        if (c["view"] - c["c"]) @ c["n"] < 0:
            c["n"] = -c["n"]
    order = np.argsort([-c["n_pts"] / max(c["rms"], 1e-3) for c in cands])
    # greedy clustering, best candidates first; each candidate vs ALL clusters in one numpy step
    # (a Python loop over clusters was O(candidates x clusters): hours with 78k candidates)
    cos_t = np.cos(np.radians(ang_deg))
    CN = np.zeros((len(cands), 3)); CC = np.zeros((len(cands), 3)); m = 0
    clusters = []
    for i in order:
        c = cands[i]
        if m:
            hit = np.flatnonzero((CN[:m] @ c["n"] > cos_t) & (np.abs(np.einsum("ij,ij->i", c["c"] - CC[:m], CN[:m])) < off_mm))
            if len(hit):
                clusters[hit[0]]["members"].append(c)
                continue
        CN[m], CC[m] = c["n"], c["c"]; m += 1
        clusters.append(dict(n=c["n"], c=c["c"], members=[c]))
    # refit each on every straight segment lying in it (direction in-plane, points within tolerance)
    seg_d = np.array([l[2] for l in lines_w]) if lines_w else np.zeros((0, 3))
    seg_c = np.array([l[1].mean(0) for l in lines_w]) if lines_w else np.zeros((0, 3))
    from scipy.spatial import cKDTree
    seg_tree = cKDTree(seg_c) if len(seg_c) else None
    out = []
    for cl in clusters:
        frames_c = {m_["k"] for m_ in cl["members"]}
        if len(frames_c) < 3 or seg_tree is None:
            continue
        n, c = cl["n"], np.mean([m_["c"] for m_ in cl["members"]], 0)
        # segments near the candidates (same face, not a distant coplanar one): one shared tree, ball queries
        mc = np.array([m_["c"] for m_ in cl["members"]])
        if len(mc) > 300:
            mc = mc[np.linspace(0, len(mc) - 1, 300).astype(int)]
        near_idx = np.unique(np.concatenate([np.asarray(b_, int) for b_ in seg_tree.query_ball_point(mc, 25.0)] + [np.zeros(0, int)]))
        sel = near_idx
        for _ in range(3):
            # in-plane, on the plane (only among the nearby segments)
            sel = near_idx[(np.abs(seg_d[near_idx] @ n) < 0.05) & (np.abs((seg_c[near_idx] - c) @ n) < off_mm)]
            if len(sel) < 3:
                break
            P = np.concatenate([lines_w[s][1] for s in sel])
            sig = np.median([lines_w[s][3] for s in sel])
            d = (P - c) @ n
            keep = np.abs(d) < max(3 * sig, 0.05)
            P = P[keep]
            c = P.mean(0)
            _, _, vt = np.linalg.svd(P - c, full_matrices=False)
            n = vt[2] if vt[2] @ n > 0 else -vt[2]
        else:
            pass
        if len(sel) < 3:
            continue
        res = (P - c) @ n
        rms = float(np.sqrt(np.mean(res ** 2)))
        frames_s = {lines_w[s][0] for s in sel}
        views = np.array([lines_w[s][4] - lines_w[s][1].mean(0) for s in sel])
        views /= np.linalg.norm(views, axis=1, keepdims=True)
        u = np.cross(n, [1, 0, 0] if abs(n[0]) < 0.9 else [0, 1, 0])
        u /= np.linalg.norm(u)
        v = np.cross(n, u)
        Q = np.c_[(P - c) @ u, (P - c) @ v]
        area = _hull_area(Q)
        spread = float(np.degrees(np.arccos(np.clip(np.linalg.norm(views.mean(0)), -1, 1))))
        # flat = fit spread equals the noise (ratio ~1); a gently curved face fits worse than its noise
        ratio = rms / max(sig, 1e-4)
        score = (min(1, len(frames_s) / 30) * min(1, area / 100) * float(np.exp(-3 * max(0.0, ratio - 1.05)))
                 * (0.6 + 0.4 * min(1, spread / 20)))
        out.append(dict(type="plane", normal=n.tolist(), point=c.tolist(), rms_mm=rms, noise_mm=float(sig),
                        frames=len(frames_s), points=int(len(P)), area_mm2=float(area), view_spread_deg=spread,
                        score=float(score), status="candidate", _pts=P))
    return out


def _hull_area(Q):
    if len(Q) < 3:
        return 0.0
    from scipy.spatial import ConvexHull
    try:
        return float(ConvexHull(Q).volume)
    except Exception:
        return 0.0


def _fit_cylinders(arcs_w, why=None):
    """Arcs of one cylinder share its radius and their circle centres lie on its axis. Group arcs by
    radius, cluster their centres, then fit: axis from the surface normals (all perpendicular to it),
    radius/centre from a RANSAC circle in the axial projection."""
    why = {} if why is None else why
    bump = lambda k: why.__setitem__(k, why.get(k, 0) + 1)
    if len(arcs_w) < 5:
        return []
    import open3d as o3d
    from scipy.spatial import cKDTree
    R_all = np.array([a[4] for a in arcs_w])
    C_all = np.array([a[5] for a in arcs_w])
    taken = np.zeros(len(arcs_w), bool)
    out = []
    for r0 in np.exp(np.arange(np.log(0.8), np.log(300), np.log(1.25))):
        band = np.flatnonzero(~taken & (R_all >= r0) & (R_all < r0 * 1.25 * 1.12))   # slight overlap
        if len(band) < 5:
            continue
        # DBSCAN on a grid of the centres (eps/2 cells, with counts) then back to every arc: on a big part the
        # large-radius bands have 100k+ centres and eps of tens of mm -> every point has 1000s of neighbours
        eps = max(1.0, 0.3 * r0)
        key = np.floor(C_all[band] / (eps / 2)).astype(np.int64)
        uk, inv, cnt = np.unique(key, axis=0, return_inverse=True, return_counts=True)
        inv = inv.ravel()
        cen = np.zeros((len(uk), 3))
        np.add.at(cen, inv, C_all[band])
        cen /= cnt[:, None]
        pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(cen))
        lab_c = np.array(pc.cluster_dbscan(eps=eps, min_points=1))
        lab = lab_c[inv]
        sizes = np.bincount(lab[lab >= 0]) if (lab >= 0).any() else np.zeros(0, int)
        lab = np.where((lab >= 0) & (sizes[np.maximum(lab, 0)] >= 4) if len(sizes) else lab >= 0, lab, -1)
        for g in set(lab) - {-1}:
            idx = band[lab == g]
            mem = [arcs_w[i] for i in idx]
            frames_s = {m[0] for m in mem}
            if len(frames_s) < 4:
                bump("few frames")
                continue
            P = np.concatenate([m[1] for m in mem])
            sig = float(np.median([m[2] for m in mem]))
            tree = cKDTree(P)
            _, nb = tree.query(P, min(16, len(P)))
            Q = P[nb] - P[nb].mean(1, keepdims=True)
            _, V = np.linalg.eigh(np.einsum("nki,nkj->nij", Q, Q))
            N = V[:, :, 0]
            _, W = np.linalg.eigh(N.T @ N)
            axis = W[:, 0]
            u = np.cross(axis, [1, 0, 0] if abs(axis[0]) < 0.9 else [0, 1, 0])
            u /= np.linalg.norm(u)
            v = np.cross(axis, u)
            Q2 = np.c_[P @ u, P @ v]
            rng = np.random.default_rng(0)
            best = None
            for _ in range(200):
                s3 = rng.choice(len(Q2), 3, replace=False)
                cc, R, _ = _circle_fit_2d(Q2[s3])
                inl = np.abs(np.linalg.norm(Q2 - cc, axis=1) - R) < max(3 * sig, 0.05)
                if best is None or inl.sum() > best[2].sum():
                    best = (cc, R, inl)
            cc, R, inl = best
            if inl.mean() < 0.6 or not (0.5 < R < 500) or abs(R - np.median(R_all[idx])) > 0.35 * R:
                bump("bad fit")
                continue
            cc, R, res = _circle_fit_2d(Q2[inl])
            rms = float(np.sqrt(np.mean(res ** 2)))
            t = P[inl] @ axis
            ang = np.ptp(np.unwrap(np.sort(np.arctan2(*(Q2[inl] - cc).T[::-1]))))
            centre = cc[0] * u + cc[1] * v + axis * t.mean()
            score = (min(1, len(frames_s) / 20) * float(np.exp(-3 * max(0.0, rms / max(sig, 1e-4) - 1.1)))
                     * min(1, ang / np.pi) * min(1, np.ptp(t) / max(R, 1)))
            taken[idx] = True
            bump("ok")
            out.append(dict(type="cylinder", axis=axis.tolist(), point=centre.tolist(), radius_mm=float(R),
                            length_mm=float(np.ptp(t)), arc_deg=float(np.degrees(ang)), rms_mm=rms, noise_mm=sig,
                            frames=len(frames_s), points=int(inl.sum()), score=float(score), status="candidate",
                            _pts=P[inl]))
    return out


def label_table(prims, g_normal, g_pts):
    """The table is found by ground removal; the plane lying on those points is the table, not the part."""
    from scipy.spatial import cKDTree
    tree = cKDTree(g_pts[:: max(1, len(g_pts) // 200000)])
    for p in prims:
        if p["type"] != "plane" or abs(np.array(p["normal"]) @ g_normal) < 0.995:
            continue
        d, _ = tree.query(p["_pts"][:: max(1, len(p["_pts"]) // 2000)])
        if np.median(d) < 1.0:
            p["role"], p["status"] = "table", "go"


# ---------------------------------------------------------------- truth (simulator only) + io
def score_truth(prims, part_mesh):
    """How right is each shape? Compare with the STL under its points."""
    import open3d as o3d
    rc = o3d.t.geometry.RaycastingScene()
    rc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(part_mesh))
    for p in prims:
        if p.get("role") == "table":
            continue
        P = p["_pts"][:: max(1, len(p["_pts"]) // 3000)]
        q = rc.compute_closest_points(o3d.core.Tensor(P.astype(np.float32)))
        cp, tn = q["points"].numpy().astype(np.float64), q["primitive_normals"].numpy().astype(np.float64)
        if p["type"] == "plane":
            n, c = np.array(p["normal"]), np.array(p["point"])
            off = (cp - c) @ n                                # true surface vs fitted plane
            tn = tn * np.sign(tn @ n)[:, None]
            p["truth_offset_mm"] = float(np.median(np.abs(off)))
            p["truth_angle_deg"] = float(np.degrees(np.arccos(np.clip(np.linalg.norm(np.median(tn, 0) / np.linalg.norm(np.median(tn, 0)) @ n), -1, 1))))
            p["truth_flat_mm"] = float(np.percentile(np.abs(off - np.median(off)), 95))   # is it really flat?
        else:
            a, c, R = np.array(p["axis"]), np.array(p["point"]), p["radius_mm"]
            w = cp - c
            rad = np.linalg.norm(w - np.outer(w @ a, a), axis=1)
            p["truth_radius_err_mm"] = float(np.median(rad) - R)
            p["truth_fit_mm"] = float(np.percentile(np.abs(rad - R), 95))
    return prims


def save(prims, out_dir):
    out_dir = Path(out_dir)
    np.savez_compressed(out_dir / "primitives_pts.npz", **{str(p["id"]): p["_pts"].astype(np.float32) for p in prims})
    clean = [{k: v for k, v in p.items() if not k.startswith("_")} for p in prims]
    (out_dir / "primitives.json").write_text(json.dumps(clean, indent=1))


def load(out_dir):
    out_dir = Path(out_dir)
    prims = json.loads((out_dir / "primitives.json").read_text())
    z = np.load(out_dir / "primitives_pts.npz")
    for p in prims:
        p["_pts"] = z[str(p["id"])]
    return prims


def table(prims):
    L = [" id  type      score  status     frames  points   size                 fit rms / noise   truth (sim)"]
    for p in prims:
        if p["type"] == "plane":
            size = f"{p['area_mm2']:8.0f} mm2"
            tr = (f"off {p['truth_offset_mm']:.3f} mm, {p['truth_angle_deg']:.2f} deg, flat {p['truth_flat_mm']:.2f}"
                  if "truth_offset_mm" in p else "")
        else:
            size = f"r {p['radius_mm']:6.2f} x {p['length_mm']:5.1f}"
            tr = (f"r err {p['truth_radius_err_mm']:+.3f} mm, fit {p['truth_fit_mm']:.2f}" if "truth_radius_err_mm" in p else "")
        L.append(f"{p['id']:3d}  {p['type'] if p.get('role') != 'table' else 'TABLE':<8s} {p['score']:6.2f}  {p['status']:<9s} {p['frames']:6d} {p['points']:7d}   "
                 f"{size:<20s} {p['rms_mm']:.3f} / {p['noise_mm']:.3f}     {tr}")
    return "\n".join(L)


# ---------------------------------------------------------------- keep / go, snap, picture
_PALETTE = np.array([[0.90, 0.30, 0.25], [0.20, 0.55, 0.90], [0.30, 0.75, 0.35], [0.95, 0.65, 0.15],
                     [0.65, 0.35, 0.85], [0.15, 0.75, 0.75], [0.90, 0.45, 0.70], [0.55, 0.55, 0.20]])


def _members(prims, P, tol=0.6):
    """Index of the primitive each cloud point belongs to (-1 = none): near its support points."""
    from scipy.spatial import cKDTree
    lab = np.full(len(P), -1)
    best = np.full(len(P), np.inf)
    for i, p in enumerate(prims):
        d, _ = cKDTree(p["_pts"]).query(P, distance_upper_bound=tol)
        m = d < best
        lab[m], best[m] = i, d[m]
    return lab


def _project(p, X):
    if p["type"] == "plane":
        n, c = np.array(p["normal"]), np.array(p["point"])
        return X - np.outer((X - c) @ n, n)
    a, c, R = np.array(p["axis"]), np.array(p["point"]), p["radius_mm"]
    w = X - c
    ax = np.outer(w @ a, a)
    rad = w - ax
    return c + ax + rad / np.maximum(np.linalg.norm(rad, axis=1, keepdims=True), 1e-9) * R


def main(argv=None):
    import argparse
    import open3d as o3d
    ap = argparse.ArgumentParser(prog="sim shapes", description="hot-detected planes / cylinders: list, keep or go, snap")
    ap.add_argument("run")
    ap.add_argument("--name", default="recon")
    ap.add_argument("--keep", default="", help="ids to keep, e.g. 1,2,5")
    ap.add_argument("--drop", default="", help="ids to drop")
    ap.add_argument("--auto", type=float, nargs="?", const=0.7, default=None,
                    help="keep every candidate scoring >= this (default 0.7), drop the rest")
    ap.add_argument("--snap", action="store_true", help="write cloud_snapped.ply: points on kept shapes moved onto them")
    ap.add_argument("--png", action="store_true", help="picture: kept = strong colour, candidates = pale")
    ap.add_argument("--all", action="store_true", help="list every shape (default: best 25 planes, 15 cylinders)")
    a = ap.parse_args(argv)
    d = Path(a.run) / a.name
    prims = load(d)
    ids = lambda s: {int(x) for x in s.split(",") if x.strip()}
    for p in prims:
        if a.auto is not None and p.get("role") != "table":
            p["status"] = "keep" if p["score"] >= a.auto else "go"
        if p["id"] in ids(a.keep):
            p["status"] = "keep"
        if p["id"] in ids(a.drop):
            p["status"] = "go"
    save(prims, d)
    show = prims if a.all else ([p for p in prims if p["type"] == "plane"][:25] + [p for p in prims if p["type"] == "cylinder"][:15])
    print(table(show))
    n_keep = sum(p["status"] == "keep" for p in prims)
    print(f"{len(prims)} shapes, {n_keep} kept  ({d / 'primitives.json'})")
    if not (a.snap or a.png):
        return
    pc = o3d.io.read_point_cloud(str(d / "cloud.ply"))
    P = np.asarray(pc.points)
    lab = _members(prims, P)
    if a.snap:
        Q = P.copy()
        moved = np.zeros(len(P), bool)
        for i, p in enumerate(prims):
            if p["status"] != "keep":
                continue
            m = lab == i
            X = P[m]
            Y = _project(p, X)
            ok = np.linalg.norm(Y - X, axis=1) < 3 * p["noise_mm"] + 0.05      # only points that are on it
            idx = np.flatnonzero(m)[ok]
            Q[idx], moved[idx] = Y[ok], True
        q = o3d.geometry.PointCloud(pc)
        q.points = o3d.utility.Vector3dVector(Q)
        o3d.io.write_point_cloud(str(d / "cloud_snapped.ply"), q)
        msg = f"snapped {moved.sum()} of {len(P)} points onto {n_keep} kept shapes -> {d / 'cloud_snapped.ply'}"
        part = Path(a.run) / "part.ply"
        if part.exists() and moved.any():                     # simulator: did it get closer to the truth?
            rc = o3d.t.geometry.RaycastingScene()
            rc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(o3d.io.read_triangle_mesh(str(part))))
            e0 = np.abs(rc.compute_distance(o3d.core.Tensor(P[moved].astype(np.float32))).numpy())
            e1 = np.abs(rc.compute_distance(o3d.core.Tensor(Q[moved].astype(np.float32))).numpy())
            msg += (f"\n  those points vs STL: mean {e0.mean():.3f} -> {e1.mean():.3f} mm, "
                    f"p95 {np.percentile(e0, 95):.3f} -> {np.percentile(e1, 95):.3f} mm")
        print(msg)
    if a.png:
        from .scanview import load_scan, render_views
        sc = load_scan(d)
        lab = _members(prims, np.asarray(sc.points))
        col = np.full((len(lab), 3), 0.8)
        for i, p in enumerate(prims):
            m = lab == i
            if p.get("role") == "table" or p["status"] == "go":
                col[m] = 0.55
                continue
            c = _PALETTE[i % len(_PALETTE)]
            col[m] = c if p["status"] == "keep" else 0.55 * c + 0.45
        from .scanview import _part_size
        print(render_views(sc, d / "shapes.png", colors=col,
                           title=f"{Path(a.run).name}: shapes (strong = kept, pale = candidate){_part_size(Path(a.run))}"))
