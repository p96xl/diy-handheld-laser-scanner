"""Dot-map cleanup for the real scanner: merge duplicate dots + bundle adjustment (poses and dots together).

Why: the tracker places each frame relative to the map so far and never looks back, so small errors add up
(drift). Coming back to an area, the old dots are predicted a few mm off, don't match, and get added again
-> duplicate dots + the surface laid down twice (ghosting). 2026-12-13 car scan: 264 "dots" for ~50 real
ones, nearest-neighbour gaps mostly 3-10 mm.

merge_duplicates: two map dots closer than MERGE_MM that were NEVER seen in the same frame are the same
                  physical dot (two copies can't both be in one image; two real dots next to each other are).
bundle_adjust:    all frame poses + all dot positions so every dot observation (2D, both cameras) agrees;
                  sparse least squares (Huber), first frame fixed (it defines the world).
solve_pose:       one frame against a fixed map (re-placing the frames that weren't in the adjustment).
"""
import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix
from scipy.spatial import cKDTree
import cv2

MERGE_MM = 12.0


def _rv(R):
    return cv2.Rodrigues(R)[0].ravel()


def _R(rv):
    return cv2.Rodrigues(np.asarray(rv, float).reshape(3, 1))[0]


def project_world(rc, X, T, cams, delta=None):
    """World points X (N,3), rig poses T (N,4,4) (rig->world), camera per row -> pixels (N,2).
    delta: per-row camera-B tilt (rad) as tracked while scanning."""
    Xr = np.einsum("nji,nj->ni", T[:, :3, :3], X - T[:, :3, 3])      # R^T (X - t)
    out = np.full((len(X), 2), np.nan)
    for cam in ("A", "B"):
        k = cams == cam
        if k.any():
            out[k] = rc.project(Xr[k], cam, None if delta is None or cam == "A" else delta[k])
    return out


def merge_duplicates(pos, obs_fid, obs_did, merge_mm=MERGE_MM):
    """Map dots (dict id -> xyz) + observations (frame id, dot id) -> {old id: new id} for dots to fold.
    Never merges two dots that appear in the same frame."""
    ids = np.array(sorted(pos))
    if len(ids) < 2:
        return {}
    P = np.array([pos[i] for i in ids])
    frames = {}
    for f, d in zip(obs_fid, obs_did):
        frames.setdefault(int(d), set()).add(int(f))
    nobs = {i: len(frames.get(int(i), ())) for i in ids}
    parent = {int(i): int(i) for i in ids}

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    pairs = cKDTree(P).query_pairs(merge_mm, output_type="ndarray")
    if len(pairs) == 0:
        return {}
    dist = np.linalg.norm(P[pairs[:, 0]] - P[pairs[:, 1]], axis=1)
    members = {int(i): {int(i)} for i in ids}
    for a, b in pairs[np.argsort(dist)]:
        ra, rb = root(int(ids[a])), root(int(ids[b]))
        if ra == rb:
            continue
        fa = set().union(*(frames.get(m, set()) for m in members[ra]))
        fb = set().union(*(frames.get(m, set()) for m in members[rb]))
        if fa & fb:                                  # seen together -> two real dots
            continue
        keep, drop = (ra, rb) if nobs[ra] >= nobs[rb] else (rb, ra)
        parent[drop] = keep
        members[keep] |= members.pop(drop)
        nobs[keep] += nobs[drop]
    return {i: root(i) for i in parent if root(i) != i}


def bundle_adjust(rc, poses, dots, obs, fixed, max_nfev=30, huber_px=1.0, log=None):
    """poses: {fid: T}, dots: {did: xyz}, obs: arrays fid, cam ('A'/'B'), did, xy (N,2).
    Returns new poses, new dots, per-observation residual (px)."""
    fids = [f for f in sorted(poses) if f != fixed]
    fidx = {f: i for i, f in enumerate(fids)}
    dids = sorted(dots)
    didx = {d: i for i, d in enumerate(dids)}
    keep = np.array([(f in fidx or f == fixed) and d in didx for f, d in zip(obs["fid"], obs["did"])])
    of, oc, od, oxy = obs["fid"][keep], obs["cam"][keep], obs["did"][keep], obs["xy"][keep]
    odl = obs["delta"][keep] if "delta" in obs else None
    nP, nD, nO = len(fids), len(dids), len(of)
    T0 = {f: poses[f] for f in poses}
    x0 = np.concatenate([np.zeros(6 * nP), np.array([dots[d] for d in dids]).ravel()])
    pi = np.array([fidx.get(int(f), -1) for f in of])
    di = np.array([didx[int(d)] for d in od])
    Tbase = np.array([T0[int(f)] for f in of])

    from scipy.spatial.transform import Rotation
    Rb, tb = Tbase[:, :3, :3], Tbase[:, :3, 3]

    def poses_of(x):
        Ts = Tbase.copy()
        m = pi >= 0
        if m.any():
            p = x[:6 * nP].reshape(-1, 6)
            Rd = Rotation.from_rotvec(p[:, :3]).as_matrix()          # per pose, then per observation
            Ts[m, :3, :3] = Rb[m] @ Rd[pi[m]]
            Ts[m, :3, 3] = tb[m] + np.einsum("nij,nj->ni", Rb[m], p[pi[m], 3:])
        return Ts

    def res(x):
        X = x[6 * nP:].reshape(-1, 3)[di]
        px = project_world(rc, X, poses_of(x), oc, odl)
        return np.nan_to_num(px - oxy, nan=30.0).ravel()

    S = lil_matrix((2 * nO, 6 * nP + 3 * nD), dtype=np.uint8)
    rows = np.arange(nO)
    for k in range(6):
        m = pi >= 0
        S[2 * rows[m], 6 * pi[m] + k] = 1
        S[2 * rows[m] + 1, 6 * pi[m] + k] = 1
    for k in range(3):
        S[2 * rows, 6 * nP + 3 * di + k] = 1
        S[2 * rows + 1, 6 * nP + 3 * di + k] = 1
    sol = least_squares(res, x0, jac_sparsity=S, loss="huber", f_scale=huber_px, max_nfev=max_nfev,
                        x_scale="jac", method="trf", tr_solver="lsmr")
    x = sol.x
    newP = dict(T0)
    for f in fids:
        p = x[6 * fidx[f]:6 * fidx[f] + 6]
        d = np.eye(4)
        d[:3, :3], d[:3, 3] = _R(p[:3]), p[3:]
        newP[f] = T0[f] @ d
    newD = {d: x[6 * nP + 3 * i:6 * nP + 3 * i + 3] for i, d in enumerate(dids)}
    r = np.linalg.norm(sol.fun.reshape(-1, 2), axis=1)
    if log:
        r0 = np.linalg.norm(res(x0).reshape(-1, 2), axis=1)
        log(f"  BA: {nP + 1} poses, {nD} dots, {nO} obs: residual median {np.median(r0):.2f} -> {np.median(r):.2f} px, "
            f"p95 {np.percentile(r0, 95):.2f} -> {np.percentile(r, 95):.2f} px ({sol.nfev} evals)")
    full = np.full(len(keep), np.nan)
    full[keep] = r
    return newP, newD, full


def solve_pose(rc, T0, cams, X, xy, huber_px=1.0):
    """One frame: rig pose from fixed world dots X seen at pixels xy by cameras cams."""
    def res(p):
        d = np.eye(4)
        d[:3, :3], d[:3, 3] = _R(p[:3]), p[3:]
        T = T0 @ d
        px = project_world(rc, X, np.broadcast_to(T, (len(X), 4, 4)), cams)
        return np.nan_to_num(px - xy, nan=30.0).ravel()
    sol = least_squares(res, np.zeros(6), loss="huber", f_scale=huber_px, x_scale=[1e-3] * 3 + [1.0] * 3)
    d = np.eye(4)
    d[:3, :3], d[:3, 3] = _R(sol.x[:3]), sol.x[3:]
    r = np.linalg.norm(sol.fun.reshape(-1, 2), axis=1)
    return T0 @ d, float(np.sqrt(np.mean(r ** 2)))
