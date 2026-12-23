"""Reference reconstruction pipeline: the same code is meant to run on real frames.

per frame:  detect dots -> track rig pose (PnP on dot map)
            extract laser peaks -> ray/plane triangulation -> stereo check picks the plane
            -> transform to world
then:       compare against the ground-truth mesh.
"""
import json
import multiprocessing as mp
import os
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cv2
import numpy as np
import yaml
from scipy.optimize import least_squares
from scipy.spatial import cKDTree

from . import config as cfgmod
from .geometry import Rig, inv_T, make_T, orthonormalize, rodrigues, rot_angle_deg, xform
from .scene import Scene


# ================================================================ image processing
def detect_dots(img, P):
    """Bright compact blobs -> intensity-weighted centroids (M,2) + mask of their pixels."""
    binary = (img >= P["dot_thresh"]).astype(np.uint8)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(binary, connectivity=8)
    a0, a1 = P["dot_area_px"]
    cents, keep = [], np.zeros(n, bool)
    I = img.astype(np.float32)
    for i in range(1, n):
        x, y, w, h, area = stats[i]
        if not (a0 <= area <= a1):
            continue
        if area / (w * h) < 0.5 or not (0.3 < w / h < 3.3):
            continue
        # touching the border -> centroid biased
        if x == 0 or y == 0 or x + w >= img.shape[1] or y + h >= img.shape[0]:
            continue
        sub = (lab[y:y + h, x:x + w] == i) * I[y:y + h, x:x + w]
        tot = sub.sum()
        yy, xx = np.mgrid[y:y + h, x:x + w]
        cents.append([(sub * xx).sum() / tot, (sub * yy).sum() / tot])
        keep[i] = True
    mask = keep[lab].astype(np.uint8)
    d = P["dot_mask_dilate_px"]
    if d > 0:
        mask = cv2.dilate(mask, np.ones((2 * d + 1, 2 * d + 1), np.uint8))
    return np.array(cents).reshape(-1, 2), mask.astype(bool)


def extract_peaks(img, P, exclude=None):
    """Laser line centres, one per line per image row. Returns (N,2) sub-pixel [x, y]."""
    I = img.astype(np.float32)
    s = P["smooth_sigma_px"]
    if s > 0:
        k = cv2.getGaussianKernel(int(2 * np.ceil(3 * s) + 1), s).astype(np.float32)
        I = cv2.sepFilter2D(I, -1, k, np.array([[1.0]], np.float32))
    L, C, R = I[:, :-2], I[:, 1:-1], I[:, 2:]
    m = (C > L) & (C >= R) & (C > P["peak_thresh"])
    ys, xs = np.nonzero(m)
    xs = xs + 1
    if exclude is not None and len(xs):
        ok = ~exclude[ys, xs]
        ys, xs = ys[ok], xs[ok]
    W = I.shape[1]
    hw = P["com_half_width_px"]
    ok = (xs >= hw) & (xs < W - hw)
    ys, xs = ys[ok], xs[ok]
    if len(xs) == 0:
        return np.zeros((0, 2))
    # width test: pixels above half max inside the window
    offs = np.arange(-hw, hw + 1)
    win = I[ys[:, None], xs[:, None] + offs]
    peak = win[:, hw]
    width = (win > 0.5 * peak[:, None]).sum(1)
    ok = width <= P["max_peak_width_px"]
    ys, xs, win = ys[ok], xs[ok], win[ok]
    if P["peak_method"] == "com":
        w = np.clip(win - 0.5 * win[:, hw:hw + 1], 0, None)
        dx = (w * offs).sum(1) / np.maximum(w.sum(1), 1e-6)
    else:  # gauss: parabola through log intensities
        l, c, r = (np.log(np.maximum(win[:, hw + j], 1.0)) for j in (-1, 0, 1))
        den = l - 2 * c + r
        with np.errstate(divide="ignore", invalid="ignore"):
            dx = np.where(den < 0, 0.5 * (l - r) / den, 0.0)
        dx = np.clip(dx, -1, 1)
    pts = np.stack([xs + dx, ys.astype(np.float64)], 1)
    # drop the crossing region of the X: two peaks close together in one row
    if P["crossing_reject_px"] > 0 and len(pts) > 1:
        order = np.lexsort((pts[:, 0], pts[:, 1]))
        pts = pts[order]
        same = (np.diff(pts[:, 1]) == 0) & (np.diff(pts[:, 0]) < P["crossing_reject_px"])
        bad = np.zeros(len(pts), bool)
        bad[:-1] |= same
        bad[1:] |= same
        pts = pts[~bad]
    return pts


def peak_distance_map(pts, shape):
    """Image where each pixel = distance (px) to the nearest laser peak."""
    img = np.ones(shape, np.uint8)
    if len(pts):
        q = np.round(pts).astype(int)
        ok = (q[:, 0] >= 0) & (q[:, 0] < shape[1]) & (q[:, 1] >= 0) & (q[:, 1] < shape[0])
        img[q[ok, 1], q[ok, 0]] = 0
    return cv2.distanceTransform(img, cv2.DIST_L2, 3)


# ================================================================ pose tracking
class Tracker:
    def __init__(self, rig, dot_map, dot_normals, P):
        self.rig, self.map, self.normals, self.P = rig, dot_map, dot_normals, P

    def _project(self, T_world_rig, cam):
        T_cw = inv_T(T_world_rig @ cam.T_rig_cam)
        pc = xform(T_cw, self.map)
        px, front = cam.project_cam(pc)
        c_world = xform(T_world_rig @ cam.T_rig_cam, np.zeros((1, 3)))[0]
        facing = np.einsum("ij,ij->i", self.normals, c_world - self.map) > 0
        return px, front & facing & cam.in_image(px, 3)

    @staticmethod
    def _vote_shift(px, o, radius, cell=3.0):
        """Image shift that lines up the most predicted dots with observed ones (Hough-style vote
        over all observed-minus-predicted offsets). Re-acquires a pattern the prediction missed."""
        D = (o[:, None, :] - px[None, :, :]).reshape(-1, 2)
        D = D[np.einsum("ij,ij->i", D, D) < radius * radius]
        if len(D) == 0:
            return np.zeros(2), 0
        nb = cKDTree(D).query_ball_point(D, cell)
        i = int(np.argmax([len(x) for x in nb]))
        return D[nb[i]].mean(0), len(nb[i])

    def _match(self, T, obs, gate, search_px=0.0):
        matches = []  # (cam_idx, map_idx, obs_xy)
        for ci, (cam, o) in enumerate(zip(self.rig.cams, obs)):
            if len(o) == 0:
                continue
            px, vis = self._project(T, cam)
            vi = np.flatnonzero(vis)
            if len(vi) == 0:
                continue
            px = px.copy()
            if search_px > 0:
                shift, votes = self._vote_shift(px[vi], o, search_px)
                if votes >= 3:
                    px += shift
            tree = cKDTree(px[vi])
            d, j = tree.query(o, distance_upper_bound=gate)
            ok = np.isfinite(d)
            # one-to-one: keep the closest observation per map dot
            best = {}
            for oi in np.flatnonzero(ok):
                mi = vi[j[oi]]
                if mi not in best or d[oi] < best[mi][0]:
                    best[mi] = (d[oi], oi)
            matches += [(ci, mi, o[oi]) for mi, (_, oi) in best.items()]
        return matches

    def _match_residuals(self, T, matches):
        """Reprojection error (px) of each match at pose T."""
        proj = {ci: self._project(T, cam)[0] for ci, cam in enumerate(self.rig.cams)}
        return np.array([np.linalg.norm(proj[ci][mi] - xy) for ci, mi, xy in matches])

    def _refine(self, T0, matches, iters=30, f_scale=1.0):
        """Huber-weighted Gauss-Newton on the rig pose, analytic Jacobian (cv2 gives d pixel / d point).
        Same cost as _refine_scipy (the reference) at a fraction of the projections."""
        cams = self.rig.cams
        by_cam = {}
        for ci, mi, xy in matches:
            by_cam.setdefault(ci, ([], []))
            by_cam[ci][0].append(mi)
            by_cam[ci][1].append(xy)
        by_cam = [(cams[ci], inv_T(cams[ci].T_rig_cam), self.map[np.array(m)], np.array(x, np.float64))
                  for ci, (m, x) in by_cam.items()]
        zero = np.zeros(3)
        T = T0.copy()

        def lin(T):
            Ti = inv_T(T)
            rs, Js = [], []
            for cam, T_cr, pw, xy in by_cam:
                q = pw @ Ti[:3, :3].T + Ti[:3, 3]                 # map points in the rig frame
                pc = q @ T_cr[:3, :3].T + T_cr[:3, 3]             # ... in the camera frame
                px, J = cv2.projectPoints(pc.reshape(-1, 1, 3), zero, zero, cam.K, cam.dist)
                r = (px.reshape(-1, 2) - xy).ravel()
                Jp = J[:, 3:6]                                    # d pixel / d camera-frame point
                R = T_cr[:3, :3]
                # rig pose T -> T @ exp(w, v): q -> q - w x q - v  =>  dq/dw = [q]x, dq/dv = -I
                qx = np.zeros((len(q), 3, 3))
                qx[:, 0, 1], qx[:, 0, 2], qx[:, 1, 2] = -q[:, 2], q[:, 1], -q[:, 0]
                qx[:, 1, 0], qx[:, 2, 0], qx[:, 2, 1] = q[:, 2], -q[:, 1], q[:, 0]
                dpc = np.concatenate([R @ qx, np.broadcast_to(-R, (len(q), 3, 3))], 2)   # (n,3,6)
                Js.append((Jp.reshape(-1, 2, 3) @ dpc).reshape(-1, 6))
                rs.append(r)
            return np.concatenate(rs), np.concatenate(Js)

        r, J = lin(T)
        for _ in range(iters):
            a = np.abs(r) / f_scale
            w = np.where(a <= 1, 1.0, 1.0 / np.maximum(a, 1e-12))      # Huber IRLS weights
            A = J.T @ (J * w[:, None])
            g = J.T @ (w * r)
            try:
                dx = -np.linalg.solve(A + 1e-9 * np.eye(6), g)
            except np.linalg.LinAlgError:
                break
            T = orthonormalize(T @ make_T(rodrigues(dx[:3]), dx[3:]))
            r, J = lin(T)
            if np.linalg.norm(dx[:3]) < 1e-9 and np.linalg.norm(dx[3:]) < 1e-7:
                break
        return T, float(np.sqrt(np.mean(r ** 2)))

    def _refine_scipy(self, T0, matches):
        cams = self.rig.cams
        by_cam = {}
        for ci, mi, xy in matches:
            by_cam.setdefault(ci, ([], []))
            by_cam[ci][0].append(mi)
            by_cam[ci][1].append(xy)
        by_cam = {ci: (self.map[np.array(m)], np.array(x)) for ci, (m, x) in by_cam.items()}

        def resid(x):
            T = T0 @ make_T(rodrigues(x[:3]), x[3:])
            out = []
            for ci, (pts, xy) in by_cam.items():
                T_cw = inv_T(T @ cams[ci].T_rig_cam)
                rv = cv2.Rodrigues(T_cw[:3, :3])[0]
                px, _ = cv2.projectPoints(pts, rv, T_cw[:3, 3], cams[ci].K, cams[ci].dist)
                out.append((px.reshape(-1, 2) - xy).ravel())
            return np.concatenate(out)

        sol = least_squares(resid, np.zeros(6), loss="huber", f_scale=1.0, x_scale="jac",
                            ftol=1e-12, xtol=1e-12, gtol=1e-12, max_nfev=200)
        rms = np.sqrt(np.mean(sol.fun ** 2))
        return orthonormalize(T0 @ make_T(rodrigues(sol.x[:3]), sol.x[3:])), rms

    def stereo_dots(self, obs, max_gap=0.8):
        """Dots seen by both cameras -> 3D points in the rig frame (closest approach of the two rays)."""
        c0, c1 = self.rig.cams
        if len(obs[0]) == 0 or len(obs[1]) == 0:
            return np.zeros((0, 3))
        r0 = c0.undistort_to_rays(obs[0]) @ c0.T_rig_cam[:3, :3].T
        r1 = c1.undistort_to_rays(obs[1]) @ c1.T_rig_cam[:3, :3].T
        r0 /= np.linalg.norm(r0, axis=1, keepdims=True)
        r1 /= np.linalg.norm(r1, axis=1, keepdims=True)
        o0, o1 = c0.center_rig, c1.center_rig
        w = o0 - o1
        a = np.einsum("ij,kj->ik", r0, r1)                   # all pairs
        d0, d1 = r0 @ w, r1 @ w
        den = 1 - a ** 2
        with np.errstate(divide="ignore", invalid="ignore"):
            s = (a * d1[None, :] - d0[:, None]) / den
            t = (d1[None, :] - a * d0[:, None]) / den
        p0 = o0 + s[..., None] * r0[:, None, :]
        p1 = o1 + t[..., None] * r1[None, :, :]
        gap = np.linalg.norm(p0 - p1, axis=2)
        z0, z1 = self.P["depth_range_mm"]
        mid = (p0 + p1) / 2
        gap[~((s > 0) & (t > 0) & (mid[..., 2] > z0) & (mid[..., 2] < z1))] = np.inf
        out, used0, used1 = [], set(), set()
        for k in np.argsort(gap, axis=None):                 # greedy one-to-one by gap
            i, j = np.unravel_index(k, gap.shape)
            if gap[i, j] > max_gap:
                break
            if i in used0 or j in used1:
                continue
            used0.add(i); used1.add(j)
            out.append(mid[i, j])
        return np.array(out).reshape(-1, 3)

    def relocalize(self, obs):
        """Lost: find the stereo-triangulated dot constellation anywhere in the dot map."""
        from .merge import match_dots
        pts = self.stereo_dots(obs)
        if len(pts) < 4:
            return None
        T, n = match_dots(pts, self.map, tol=0.6, inlier_mm=1.0, iters=400)
        if T is None or n < max(4, int(0.6 * len(pts))):
            return None
        return T                                              # rig -> world

    def solve(self, T_pred, obs):
        T = T_pred = orthonormalize(T_pred)
        info = dict(matches=0, rms=np.nan, ok=False)
        # coarse-to-fine: wide gate to lock on, then tight gates drop wrong pairings
        # (e.g. a map dot hidden behind the part matched to a visible neighbour)
        g0 = self.P["match_gate_px"]
        # enough matches = min_dots AND a fair share of what the cameras see: a few matches out of
        # many dots is how a wrong lock looks (low residual, pose tens of mm off)
        frac = self.P.get("min_inlier_frac", 0.0)
        need = max(self.P["min_dots"], int(np.ceil(frac * sum(len(o) for o in obs))))
        for stage, gate in enumerate((g0, min(g0, 5.0), min(g0, 2.5))):
            m = self._match(T, obs, gate)
            if stage == 0 and len(m) < need and self.P.get("reacquire_px", 0) > 0:
                m2 = self._match(T, obs, gate, search_px=self.P["reacquire_px"])  # prediction missed: search
                m = m2 if len(m2) > len(m) else m
            info["matches"] = len(m)
            if len(m) < self.P["min_dots"]:
                return T_pred, info
            T, info["rms"] = self._refine(T, m)
        trim = self.P.get("dot_trim", True)
        if trim and len(m) > self.P["min_dots"]:
            # a few dot centres are off by 1-2 px (partly hidden, oblique, crossed by the laser); Huber only
            # halves their pull, and each frame gets a slightly different skew -> stripes. Drop and re-solve.
            r = self._match_residuals(T, m)
            keep = r <= max(0.6, 3.0 * float(np.median(r)))
            if keep.sum() >= self.P["min_dots"] and not keep.all():
                m = [mm for mm, kk in zip(m, keep) if kk]
                T, info["rms"] = self._refine(T, m)
                info["trimmed"] = int((~keep).sum())
        info["ok"] = bool(info["rms"] < 1.0 and len(m) >= need)
        info["dot_ids"] = sorted({mi for _, mi, _ in m})
        return T, info


# ================================================================ triangulation
def triangulate(peaks, ci, rig, lasers, other_dist, P):
    """Peaks in camera ci -> rig-frame 3D points. Uses the other camera to choose the plane."""
    cam = rig.cams[ci]
    other = rig.cams[1 - ci]
    stats = dict(peaks=len(peaks), accepted=0, ambiguous=0, unverified=0)
    if len(peaks) == 0:
        return np.zeros((0, 3)), stats
    rays = cam.undistort_to_rays(peaks) @ cam.T_rig_cam[:3, :3].T
    o = cam.center_rig
    z0, z1 = P["depth_range_mm"]
    cands, valid = [], []
    for las in lasers:
        X, t = las.intersect(o, rays)
        inf, _ = las.in_fan(X)
        valid.append((t > 0) & inf & (X[:, 2] > z0) & (X[:, 2] < z1))
        cands.append(X)
    cands, valid = np.stack(cands, 1), np.stack(valid, 1)  # (N, nL, 3), (N, nL)
    if P["stereo_check"] and other_dist is not None:
        H, W = other_dist.shape
        good = np.zeros_like(valid)
        for li in range(len(lasers)):
            px, front = other.project_rig(cands[:, li])
            q = np.round(px).astype(int)
            inside = front & (q[:, 0] >= 0) & (q[:, 0] < W) & (q[:, 1] >= 0) & (q[:, 1] < H)
            d = np.full(len(q), np.inf)
            d[inside] = other_dist[q[inside, 1], q[inside, 0]]
            good[:, li] = valid[:, li] & (d <= P["stereo_gate_px"])
        n_good = good.sum(1)
        pick = (n_good == 1)
        stats["ambiguous"] = int((n_good > 1).sum())
        stats["unverified"] = int((n_good == 0).sum())
        li = np.argmax(good, 1)
    else:
        n_valid = valid.sum(1)
        pick = n_valid == 1
        stats["ambiguous"] = int((n_valid > 1).sum())
        li = np.argmax(valid, 1)
    X = cands[np.arange(len(cands)), li][pick]
    uv, ln = peaks[pick], li[pick]
    if P.get("edge_trim_px", 0) > 0 and len(X):
        keep = edge_trim(uv, ln, X, P["edge_trim_px"], P.get("edge_jump_mm_per_px", 1.5),
                         P.get("edge_trim_ends", True))
        stats["edge_trimmed"] = int((~keep).sum())
        X, uv, ln = X[keep], uv[keep], ln[keep]
    stats["accepted"] = len(X)
    stats["_uv"], stats["_line"] = uv, ln          # for hot shape detection (dropped before returning)
    return X, stats


def edge_trim(uv, line, X, r_px, jump_mm_per_px, ends=True):
    """Drop laser-line points next to a depth jump or at a line end.
    Where the line runs over a sharp edge, the peak is smeared across two surfaces and the point
    floats off both: real scanners trim a few pixels around every break in the line."""
    from scipy.spatial import cKDTree
    keep = np.ones(len(X), bool)
    for l in np.unique(line):
        idx = np.flatnonzero(line == l)
        if len(idx) < 3:
            keep[idx] = False
            continue
        u, x = uv[idx], X[idx]
        i, j = cKDTree(u).query_pairs(r_px, output_type="ndarray").T
        du = np.linalg.norm(u[i] - u[j], axis=1)
        jump = np.linalg.norm(x[i] - x[j], axis=1) > jump_mm_per_px * np.maximum(du, 1.0)
        bad = np.zeros(len(idx), bool)
        bad[i[jump]] = bad[j[jump]] = True
        # line ends: neighbours (same surface) all on one side
        ok = ~jump
        ii, jj = np.concatenate([i[ok], j[ok]]), np.concatenate([j[ok], i[ok]])
        off = np.zeros((len(idx), 2))
        np.add.at(off, ii, u[jj] - u[ii])
        cnt = np.bincount(ii, minlength=len(idx))
        mean_off = np.linalg.norm(off, axis=1) / np.maximum(cnt, 1)
        bad |= cnt < 2                                    # isolated
        if ends:
            bad |= (cnt < r_px) | (mean_off > 0.5 * r_px)   # short, or one-sided (a line end)
        keep[idx[bad]] = False
    return keep


# ================================================================ calibration error injection
def perturb_calib(rig, P, seed):
    ce = P["calib_error"]
    rng = np.random.default_rng(seed + 991)
    d = rig.to_dict()
    est = Rig.from_dict(d)
    for cam in est.cams:
        cam.K = cam.K.copy()
        cam.K[0, 0] *= 1 + ce["focal_pct"] / 100 * rng.choice([-1, 1])
        cam.K[1, 1] = cam.K[0, 0]
    if ce["baseline_mm"]:
        est.cams[1].T_rig_cam = est.cams[1].T_rig_cam.copy()
        est.cams[1].T_rig_cam[0, 3] += ce["baseline_mm"]
    est.lasers = [l.perturbed(ce["plane_deg"], ce["plane_mm"], rng) for l in est.lasers]
    return est


# ================================================================ driver
_FW = {}


def _load_cfg(run_dir, sets):
    cfg = cfgmod.deep_merge(yaml.safe_load(cfgmod.DEFAULT.read_text()),
                            yaml.safe_load((Path(run_dir) / "config.yaml").read_text()))
    for s in sets:
        cfgmod.apply_set(cfg, s)
    return resolve_scale(cfg)


# pixel thresholds are tuned for the reference rig (3 um pixels, 3.6 mm lens, 380 mm: 0.317 mm/px,
# 0.5 mm laser line = 1.58 px wide)
_REF_MM_PER_PX = 0.003 * 380 / 3.6
_REF_LINE_PX = 0.5 / _REF_MM_PER_PX
_GEOM_KEYS = ("crossing_reject_px", "dot_mask_dilate_px", "match_gate_px", "reacquire_px", "edge_trim_px")
_LINE_KEYS = ("smooth_sigma_px", "max_peak_width_px", "com_half_width_px")
_PX_MIN = dict(smooth_sigma_px=0.6, max_peak_width_px=4, com_half_width_px=3, crossing_reject_px=6,
               dot_mask_dilate_px=3, match_gate_px=10, reacquire_px=60, stereo_gate_px=2.0)


def resolve_scale(cfg):
    """'auto' settings -> numbers for this rig: depth window around the working distance, and pixel
    thresholds scaled to it. Geometry thresholds (dot sizes, motion between frames) follow px per mm;
    laser-line ones (blur, peak width) follow the line's width in px; the stereo gate (calibration +
    peak precision) only grows with the square root."""
    P, cam, r = cfg["pipeline"], cfg["camera"], cfg["rig"]
    conv = float(r["converge_mm"])
    if P.get("depth_range_mm") in (None, "auto"):
        P["depth_range_mm"] = [0.45 * conv, 1.75 * conv]
    mm_px = cam["pixel_um"] / 1000 * conv / cam["focal_mm"]
    k = P.get("px_scale", "auto")
    k = _REF_MM_PER_PX / mm_px if k in (None, "auto") else float(k)
    kl = (r["laser_fwhm_mm"] / mm_px) / _REF_LINE_PX
    P["px_scale"] = k
    def sc(key, f):
        if not P.get(key):
            return
        v = P[key] * f
        P[key] = max(float(v), _PX_MIN.get(key, 0)) if isinstance(P[key], float) else max(int(round(v)), _PX_MIN.get(key, 0))
    if abs(k - 1) > 0.05:
        for key in _GEOM_KEYS:
            sc(key, k)
        sc("stereo_gate_px", np.sqrt(k))
        a0, a1 = P["dot_area_px"]
        P["dot_area_px"] = [max(4, int(a0 * k * k)), int(a1 * k * k)]
    if abs(kl - 1) > 0.05:
        for key in _LINE_KEYS:
            sc(key, kl)
    return cfg


def _frame_init(run_dir, sets):
    os.environ["OMP_NUM_THREADS"] = "1"
    cv2.setNumThreads(1)
    cfg = _load_cfg(run_dir, sets)
    P = cfg["pipeline"]
    _FW.update(run_dir=Path(run_dir), P=P,
               rig=perturb_calib(Rig.load(Path(run_dir) / "calib_true.json"), P, cfg["seed"]))


def _frame_work(arg):
    """One frame: dots per camera + laser points per camera in the rig frame (+ stats)."""
    k, group = arg
    run_dir, P, rig = _FW["run_dir"], _FW["P"], _FW["rig"]
    imgs = [cv2.imread(str(run_dir / "frames" / f"cam{ci}" / f"{k:06d}.png"), cv2.IMREAD_UNCHANGED)
            for ci in range(2)]
    if P.get("jpeg_quality"):        # camera streams MJPEG (e.g. OV9281 over USB2 at 120 fps is ~q55)
        q = int(P["jpeg_quality"])
        imgs = [cv2.imdecode(cv2.imencode(".jpg", im if im.dtype == np.uint8 else
                                          np.clip(im, 0, 255).astype(np.uint8),
                                          [cv2.IMWRITE_JPEG_QUALITY, q])[1], cv2.IMREAD_UNCHANGED) for im in imgs]
    dots, masks = zip(*(detect_dots(im, P) for im in imgs))
    peaks = [extract_peaks(im, P, exclude=mk) for im, mk in zip(imgs, masks)]
    lasers = [l for l in rig.lasers if group < 0 or l.group == group]
    dmaps = [peak_distance_map(p, im.shape) for p, im in zip(peaks, imgs)]
    out = [triangulate(peaks[ci], ci, rig, lasers, dmaps[1 - ci], P) for ci in range(2)]
    segs = []
    if P.get("shapes", {}).get("enabled", True):
        from .shapes import hot_segments                     # cam0's points are already stereo-confirmed
        X0, st0 = out[0]
        segs = hot_segments(X0, st0.get("_uv", np.zeros((0, 2))), st0.get("_line", np.zeros(0, int)), P, _REF_MM_PER_PX / P.get("px_scale", 1.0))
    for o in out:
        o[1].pop("_uv", None)
        o[1].pop("_line", None)
    return k, (list(dots), [np.asarray(o[0], np.float32) for o in out], [o[1] for o in out], segs)


def _rss():
    """This process's memory now / peak, for the log (big runs: see where it goes)."""
    try:
        st = dict(l.split(":", 1) for l in open("/proc/self/status") if l.startswith(("VmRSS", "VmHWM")))
        return f"RAM {int(st['VmRSS'].split()[0]) / 1e6:.1f} GB, peak {int(st['VmHWM'].split()[0]) / 1e6:.1f} GB"
    except Exception:
        return "RAM ?"


def run_recon(run_dir, sets=(), log=print, out_name="recon"):
    run_dir = Path(run_dir)
    # run's saved config over current defaults (so older runs pick up new pipeline knobs)
    cfg = _load_cfg(run_dir, sets)
    P = cfg["pipeline"]
    rig_true = Rig.load(run_dir / "calib_true.json")
    rig = perturb_calib(rig_true, P, cfg["seed"])
    scene = Scene.load(run_dir)
    gt = np.load(run_dir / "gt.npz")
    T_gt = gt["T_world_rig_cam0"]
    n = len(T_gt)
    rng = np.random.default_rng(cfg["seed"] + 7)
    ce = P["calib_error"]
    dot_map = scene.dots.copy()
    if ce.get("dot_map_scale_pct"):  # e.g. scale-bar error when the dot map is built
        c = dot_map.mean(0)
        dot_map = c + (dot_map - c) * (1 + ce["dot_map_scale_pct"] / 100)
    if ce["dot_map_mm"]:
        dot_map = dot_map + rng.normal(0, ce["dot_map_mm"], dot_map.shape)
    tracker = Tracker(rig, dot_map, scene.dot_normals, P)

    pts_est, pts_gtpose, view_est = [], [], []
    T_est_all, ok_all, pose_info = [], [], []
    tri_stats = dict(peaks=0, accepted=0, ambiguous=0, unverified=0, edge_trimmed=0)
    t0 = time.time()
    # 1) per-frame image work (no pose needed: points come out in the rig frame) on all cores
    groups = [int(g) for g in gt["group"]]
    workers = max(1, min(os.cpu_count() or 4, P.get("workers") or 64))
    per_frame = [None] * n
    # big runs: keep the image results (dots/points/segments per frame) so a re-run skips this step.
    # Only valid for the same image-stage settings; delete the file after changing them.
    cache = run_dir / "_frames_cache.pkl" if P.get("cache_frames", n > 20000) else None
    if cache is not None and cache.exists():
        import pickle
        per_frame = pickle.loads(cache.read_bytes())
        log(f"  images: reused {cache.name} (delete it if image settings changed)  [{_rss()}]")
    else:
        with ProcessPoolExecutor(workers, mp_context=mp.get_context("spawn"), initializer=_frame_init,
                                 initargs=(str(run_dir), sets)) as ex:
            for k, res in ex.map(_frame_work, [(k, groups[k]) for k in range(n)], chunksize=8):
                per_frame[k] = res
        log(f"  images {n} frames  {time.time() - t0:.0f}s ({workers} processes)  [{_rss()}]")
        if cache is not None:
            import pickle
            cache.write_bytes(pickle.dumps(per_frame, protocol=5))
    # 2) pose tracking, frame by frame
    T_prev = T_prev2 = None
    lost_for = 0
    for k in range(n):
        dots, Xs, sts, _ = per_frame[k]
        if k == 0 and P["init_from_gt"]:
            T_pred = T_gt[0]
        elif T_prev2 is not None:
            T_pred = T_prev @ (inv_T(T_prev2) @ T_prev)
        else:
            T_pred = T_prev
        if T_pred is not None:
            T, info = tracker.solve(T_pred, dots)
        else:                                                 # never locked yet: nothing to predict from
            T, info = np.eye(4), dict(matches=0, rms=np.nan, ok=False)
        if not info["ok"] and P.get("relocalize", True) and (lost_for % 3 == 0 or T_pred is None):
            T_rel = tracker.relocalize(dots)                  # lost: global search with the dot map
            if T_rel is not None:
                T2, info2 = tracker.solve(T_rel, dots)
                if info2["ok"]:
                    T, info = T2, info2
                    info["relocalized"] = True
        lost_for = 0 if info["ok"] else lost_for + 1
        T_est_all.append(T)
        ok_all.append(info["ok"])
        pose_info.append(info)
        if info["ok"]:
            T_prev2, T_prev = T_prev, T
        else:
            T_prev2 = None   # lost: predict from the last good pose, no velocity from a bad one
        for X, st in zip(Xs, sts):
            for kk in tri_stats:
                tri_stats[kk] += st.get(kk, 0)
            if len(X) == 0:
                continue
            pts_gtpose.append(xform(T_gt[k], X).astype(np.float32))
            if info["ok"]:
                Xw = xform(T, X)
                pts_est.append(Xw.astype(np.float32))
                v = T[:3, 3] - Xw                                # towards the scanner (for normals)
                view_est.append((v / np.linalg.norm(v, axis=1, keepdims=True)).astype(np.float32))
    log(f"  recon {n}/{n}  {time.time() - t0:.0f}s  [{_rss()}]")
    out = run_dir / out_name
    out.mkdir(exist_ok=True)

    # 3) second pass: each frame re-solved with its dots + its laser points on shapes / the shared surface
    refine_rep = None
    if P.get("refine", {}).get("enabled", False) and any(ok_all):
        from . import shapes as _shapes
        from .refine import refine_poses
        T_arr, ok_arr = np.array(T_est_all), np.array(ok_all)
        anchors = []
        if P["refine"].get("anchors", True) and P.get("shapes", {}).get("enabled", True):
            t_s = time.time()
            prims0 = _shapes.build_map([pf[3] for pf in per_frame], T_arr, ok_arr, log=log)
            log(f"  anchors from shapes: {time.time() - t_s:.0f}s  [{_rss()}]")
            anchors = [p for p in prims0 if p["score"] >= P["refine"].get("anchor_min_score", 0.8)]
        t1 = time.time()
        T_arr, ok_arr, refine_rep = refine_poses(tracker, per_frame, T_arr, ok_arr, anchors, P, log=log)
        refine_rep.update(anchors=len(anchors), seconds=round(time.time() - t1, 1))
        T_est_all, ok_all = list(T_arr), list(ok_arr)
        pts_est, view_est = [], []
        for k in range(n):
            if not ok_all[k]:
                continue
            for X in per_frame[k][1]:
                if len(X):
                    Xw = xform(T_est_all[k], X)
                    pts_est.append(Xw.astype(np.float32))
                    v = T_est_all[k][:3, 3] - Xw
                    view_est.append((v / np.linalg.norm(v, axis=1, keepdims=True)).astype(np.float32))
        log(f"  refine done  [{_rss()}]")

    if P.get("save_frame_pts", False):     # rig-frame laser points + every pose, for offline pose work
        fx = [(k, X) for k in range(n) for X in per_frame[k][1] if len(X)]
        np.savez(out / "frame_pts.npz", X=np.concatenate([X for _, X in fx]).astype(np.float32),
                 fid=np.concatenate([np.full(len(X), k, np.int32) for k, X in fx]),
                 T_est=np.array(T_est_all), ok=np.array(ok_all), T_gt=np.array(T_gt))
    pts_est = np.concatenate(pts_est) if pts_est else np.zeros((0, 3))
    view_est = np.concatenate(view_est) if view_est else np.zeros((0, 3))
    pts_gtpose = np.concatenate(pts_gtpose) if pts_gtpose else np.zeros((0, 3))
    T_est_all = np.array(T_est_all)
    ok_all = np.array(ok_all)
    ground = {}
    g_est = np.zeros((0, 3))
    if P.get("remove_ground", True):
        okT = T_est_all[ok_all] if ok_all.any() else T_est_all
        gk = dict(tol=P.get("ground_tol_mm", 1.0), cluster_eps=P.get("cluster_eps_mm", 2.0),
                  scanner_at=okT[:, :3, 3] if len(okT) else None)
        pts_est, g_est, ground["est"] = remove_ground(pts_est, **gk)
        view_est = view_est[ground["est"].pop("mask")] if "mask" in ground["est"] else view_est
        pts_gtpose, _, ground["gtpose"] = remove_ground(pts_gtpose, **gk)
        ground["gtpose"].pop("mask", None)
        if not ground["est"].get("found") and len(pts_est):          # no table seen: still drop strays
            keep = remove_strays(pts_est, eps=P.get("cluster_eps_mm", 2.0) * 0.75)
            ground["est"]["strays_removed"] = int((~keep).sum())
            pts_est, view_est = pts_est[keep], view_est[keep]
        if not ground["gtpose"].get("found") and len(pts_gtpose):
            pts_gtpose = pts_gtpose[remove_strays(pts_gtpose, eps=P.get("cluster_eps_mm", 2.0) * 0.75)]
        save_cloud(out / "ground.ply", g_est)
    log(f"  ground/strays done  [{_rss()}]")
    rep = evaluate(scene, pts_est, pts_gtpose, T_est_all, T_gt, ok_all, tri_stats, n)
    log(f"  scored  [{_rss()}]")
    rep["ground_removed"] = ground
    rep["relocalized_frames"] = int(sum(1 for i in pose_info if i.get("relocalized")))
    rep["recon_seconds"] = round(time.time() - t0, 1)
    if refine_rep:
        rep["refine"] = refine_rep
    rep["overrides"] = list(sets)
    save_cloud(out / "cloud.ply", pts_est, scene.distance(pts_est) if len(pts_est) else None, view=view_est)
    save_cloud(out / "cloud_gtpose.ply", pts_gtpose, scene.distance(pts_gtpose) if len(pts_gtpose) else None)
    seen = sorted({i for inf, o in zip(pose_info, ok_all) if o for i in inf.get("dot_ids", [])})
    np.savez(out / "dots_seen.npz", ids=np.array(seen, int), centers=dot_map[seen] if seen else np.zeros((0, 3)))
    np.savez(out / "poses.npz", T_est=T_est_all, ok=ok_all,
             matches=np.array([i["matches"] for i in pose_info]), rms=np.array([i["rms"] for i in pose_info]))
    if P.get("shapes", {}).get("enabled", True):
        from . import shapes
        prims = shapes.build_map([pf[3] for pf in per_frame], np.array(T_est_all), np.array(ok_all), log=log)
        gi = ground.get("est", {})
        if gi.get("found") and P.get("remove_ground", True) and len(g_est):
            shapes.label_table(prims, np.array(gi["normal"]), g_est)
        shapes.score_truth(prims, scene.part)
        shapes.save(prims, out)
        rep["shapes"] = dict(planes=sum(p["type"] == "plane" for p in prims),
                             cylinders=sum(p["type"] == "cylinder" for p in prims))
        log(shapes.table(prims[:12] + [p for p in prims if p["type"] == "cylinder"][:8]))
    (out / "report.json").write_text(json.dumps(rep, indent=1))
    txt = format_report(rep)
    (out / "report.txt").write_text(txt)
    log(txt)
    return rep


def _err_stats(d):
    if len(d) == 0:
        return dict(n=0)
    return dict(n=int(len(d)), mean=float(np.mean(d)), rms=float(np.sqrt(np.mean(d ** 2))),
                p50=float(np.percentile(d, 50)), p95=float(np.percentile(d, 95)),
                p99=float(np.percentile(d, 99)), within_0p3=float(np.mean(d <= 0.3)))


def evaluate(scene, pts_est, pts_gtpose, T_est, T_gt, ok, tri, n_frames):
    d_est = scene.distance(pts_est) if len(pts_est) else np.zeros(0)
    d_gt = scene.distance(pts_gtpose) if len(pts_gtpose) else np.zeros(0)
    terr = np.linalg.norm(T_est[:, :3, 3] - T_gt[:, :3, 3], axis=1)
    rerr = np.array([rot_angle_deg(a[:3, :3].T @ b[:3, :3]) for a, b in zip(T_est, T_gt)])
    # coverage of the part's outer surface
    samples = scene.visible_part_samples(15000)
    cov, cov05 = {}, {}
    for name, pts in (("est", pts_est), ("gtpose", pts_gtpose)):
        if len(pts):
            d, _ = cKDTree(pts).query(samples, distance_upper_bound=1.0)
            cov[name] = float(np.mean(np.isfinite(d)))
            cov05[name] = float(np.mean(d < 0.5))
        else:
            cov[name] = cov05[name] = 0.0
    return dict(
        frames=n_frames,
        tracking_ok=float(np.mean(ok)) if len(ok) else 0.0,
        pose_trans_mm=dict(mean=float(terr[ok].mean()) if ok.any() else None,
                           p95=float(np.percentile(terr[ok], 95)) if ok.any() else None),
        pose_rot_deg=dict(mean=float(rerr[ok].mean()) if ok.any() else None,
                          p95=float(np.percentile(rerr[ok], 95)) if ok.any() else None),
        peaks_per_frame=tri["peaks"] / max(n_frames, 1),
        accepted_frac=tri["accepted"] / max(tri["peaks"], 1),
        ambiguous_frac=tri["ambiguous"] / max(tri["peaks"], 1),
        unverified_frac=tri["unverified"] / max(tri["peaks"], 1),
        error_mm=_err_stats(d_est),
        error_mm_gtpose=_err_stats(d_gt),
        part_coverage_1mm=cov,
        part_coverage_0p5mm=cov05,
    )


def format_report(r):
    def e(s):
        if not s.get("n"):
            return "no points"
        return (f"n={s['n']:>8}  mean {s['mean']:.3f}  rms {s['rms']:.3f}  p95 {s['p95']:.3f}  "
                f"p99 {s['p99']:.3f}  <=0.3mm {100 * s['within_0p3']:.1f}%")
    pt, pr = r["pose_trans_mm"], r["pose_rot_deg"]
    lines = [
        f"frames {r['frames']} | tracking ok {100 * r['tracking_ok']:.1f}%",
        (f"pose error: {pt['mean']:.3f} mm mean / {pt['p95']:.3f} p95 | {pr['mean']:.4f} deg mean / {pr['p95']:.4f} p95"
         if pt["mean"] is not None else "pose error: n/a"),
        f"laser peaks/frame {r['peaks_per_frame']:.0f} | accepted {100 * r['accepted_frac']:.1f}%  "
        f"ambiguous {100 * r['ambiguous_frac']:.1f}%  no-stereo-match {100 * r['unverified_frac']:.1f}%",
        f"surface error, full pipeline (mm): {e(r['error_mm'])}",
        f"surface error, true poses    (mm): {e(r['error_mm_gtpose'])}",
        f"part coverage (within 1 mm): pipeline {100 * r['part_coverage_1mm']['est']:.1f}%  "
        f"true poses {100 * r['part_coverage_1mm']['gtpose']:.1f}%",
    ]
    if "part_coverage_0p5mm" in r:   # fine detail: is there a point within 0.5 mm of the surface
        lines.append(f"detail coverage (within 0.5 mm): pipeline {100 * r['part_coverage_0p5mm']['est']:.1f}%  "
                     f"true poses {100 * r['part_coverage_0p5mm']['gtpose']:.1f}%")
    return "\n".join(lines)


def remove_strays(pts, eps=1.5, voxel=0.5, min_frac=0.002):
    """Without a table to cut away (the scan barely saw it), still drop specks floating off the part:
    cluster a coarse copy of the cloud, keep clusters of real size, map the verdict back to every point."""
    import open3d as o3d
    if len(pts) < 1000:
        return np.ones(len(pts), bool)
    key = np.floor(pts / voxel).astype(np.int64)
    uk, inv = np.unique(key, axis=0, return_inverse=True)
    inv = inv.ravel()
    cen = np.zeros((len(uk), 3))
    np.add.at(cen, inv, pts)
    cen /= np.bincount(inv, minlength=len(uk))[:, None]
    lab = np.asarray(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(cen)).cluster_dbscan(eps=eps, min_points=3))
    if not (lab >= 0).any():
        return np.ones(len(pts), bool)
    size = np.bincount(lab[lab >= 0])
    good = np.flatnonzero(size >= max(30, min_frac * size.max()))
    return np.isin(lab, good)[inv]


def remove_ground(pts, tol=1.0, min_frac=0.005, seed=0, cluster_eps=2.0, scanner_at=None, same_side=0.98,
                  scanner_side=0.98, band_mm=3.0, band_reach=3.0):
    """Cut the table out of a cloud, as a real pipeline must (it doesn't use the simulator's z = 0).
    The ground is the biggest plane (RANSAC) that
      - the scanner stayed in front of in (almost) every frame (`scanner_at`: (N,3) positions;
        it circles a part's side face, so that fails), and
      - has the part on that same side (a part's own flat top has the part behind it).
    Everything within `tol` mm of the plane or behind it goes; points less than `band_mm` above it go
    unless part geometry is within `band_reach` mm beside/above them; then only the part's connected blob
    is kept (stray points). Returns (part, ground, info)."""
    import open3d as o3d
    pts = np.asarray(pts)                                 # float32 is fine (sub-micron at metre scale); halves RAM
    if len(pts) < 1000:
        return pts, np.zeros((0, 3)), dict(found=False)
    rng = np.random.default_rng(seed)
    sub = pts[rng.choice(len(pts), min(len(pts), 300000), replace=False)]
    o3d.utility.random.seed(seed)
    S = None if scanner_at is None else np.atleast_2d(np.asarray(scanner_at, np.float64))
    tried = []
    if S is not None:
        # RANSAC over planes that pass both ground rules, biggest wins (a size-first search can miss a
        # table that is only a few % of the cloud next to a tall part's big flat faces)
        Ssub = S[rng.choice(len(S), min(len(S), 300), replace=False)]
        chk = sub[rng.choice(len(sub), min(len(sub), 6000), replace=False)]
        best_n, best = 0, None
        # the ground lies under the part as seen from the scanner: draw half the samples from the 10% of
        # points furthest from it (a table that is 2% of the cloud is rarely hit by 3 random points)
        up = np.median(Ssub, 0) - sub.mean(0)
        up /= np.linalg.norm(up)
        h = sub @ up
        low = sub[h <= np.quantile(h, 0.1)]
        for it in range(4000):
            pool = low if it % 2 == 0 and len(low) >= 3 else sub
            a3 = pool[rng.choice(len(pool), 3, replace=False)]
            n_ = np.cross(a3[1] - a3[0], a3[2] - a3[0])
            k = np.linalg.norm(n_)
            if k < 1e-6:
                continue
            n_ /= k
            d_ = -n_ @ a3[0]
            ss = Ssub @ n_ + d_
            if np.median(ss) < 0:
                n_, d_, ss = -n_, -d_, -ss
            if np.mean(ss > 0) < scanner_side:
                continue
            sc = chk @ n_ + d_
            off = sc[np.abs(sc) > 3 * tol]
            if len(off) == 0 or np.mean(off > 0) < same_side:
                continue
            nin = int(np.sum(np.abs(sc) < tol))
            if nin > best_n:
                best_n, best = nin, (n_, d_)
        if best is None or best_n < min_frac * len(chk):
            return pts, np.zeros((0, 3)), dict(found=False, frac=best_n / max(len(chk), 1))
        nrm, d = best
        for _ in range(3):                                   # least-squares refit on the inliers
            inl = sub[np.abs(sub @ nrm + d) < tol]
            c = inl.mean(0)
            n2 = np.linalg.svd(inl - c, full_matrices=False)[2][2]
            nrm = n2 if n2 @ nrm > 0 else -n2
            d = -nrm @ c
        tried.append(dict(frac=round(best_n / len(chk), 3), normal=np.round(nrm, 3).tolist()))
    else:
        pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(np.asarray(sub, np.float64)))
        (a, b, c, d), inl = pc.segment_plane(distance_threshold=tol, ransac_n=3, num_iterations=2000)
        if len(inl) < min_frac * len(sub):
            return pts, np.zeros((0, 3)), dict(found=False, frac=len(inl) / len(sub))
        nrm = np.array([a, b, c]); k = np.linalg.norm(nrm); nrm, d = nrm / k, d / k
        sd0 = sub @ nrm + d
        if np.median(sd0[np.abs(sd0) > 3 * tol]) < 0:
            nrm, d = -nrm, -d
    sd = pts @ nrm + d
    part = sd > tol
    # table smear just above `tol` that touches the part (lying on its side) joins its blob: points in a
    # thin band over the table stay only if higher part geometry is right above / next to them
    a0 = np.array([1.0, 0, 0]) if abs(nrm[0]) < 0.9 else np.array([0, 1.0, 0])
    u = np.cross(nrm, a0); u /= np.linalg.norm(u)
    v = np.cross(nrm, u)
    from scipy.spatial import cKDTree
    uv = np.c_[pts @ u, pts @ v]
    # how thick is the table layer in THIS scan (pose error smears it)? measure it well away from the part
    tall = sd > 10.0
    if tall.any():
        near = np.flatnonzero(np.abs(sd) < 8.0)
        far_d, _ = cKDTree(uv[tall]).query(uv[near], distance_upper_bound=15.0)
        tsd = sd[near[~np.isfinite(far_d)]]
        if len(tsd) > 200:
            sig = 1.4826 * np.median(np.abs(tsd - np.median(tsd)))
            band_mm = max(band_mm, float(np.percentile(np.abs(tsd), 99.5)) + 0.5, 4 * sig)
    band = part & (sd < band_mm)
    high = sd >= band_mm
    if band.any() and high.any():
        dd, _ = cKDTree(uv[high]).query(uv[band], distance_upper_bound=band_reach)
        part[np.flatnonzero(band)[~np.isfinite(dd)]] = False
    idx = np.flatnonzero(part)
    if cluster_eps and len(idx) > 100:
        # cluster a voxel-averaged copy (DBSCAN on every point of a dense scan holds thousands of
        # neighbours per point -> tens of GB), then map the labels back to every point
        vox = cluster_eps / 4
        key = np.floor(pts[idx] / vox).astype(np.int64)
        uk, inv = np.unique(key, axis=0, return_inverse=True)
        inv = inv.ravel()
        cen = np.zeros((len(uk), 3))
        np.add.at(cen, inv, pts[idx])
        cnt = np.bincount(inv, minlength=len(uk))
        cen /= cnt[:, None]
        pk = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(cen))
        lab_v = np.asarray(pk.cluster_dbscan(eps=cluster_eps, min_points=3))
        lab = lab_v[inv]
        if (lab >= 0).any():
            # footprint test in the plane: keep every blob that sits over the main blob's footprint, at
            # any height (a cabin roof seen only from above is its own blob); drop blobs off to the side
            a0 = np.array([1.0, 0, 0]) if abs(nrm[0]) < 0.9 else np.array([0, 1.0, 0])
            u = np.cross(nrm, a0); u /= np.linalg.norm(u)
            v = np.cross(nrm, u)
            uv = np.c_[pts[idx] @ u, pts[idx] @ v]
            big = np.bincount(lab[lab >= 0]).argmax()
            q0 = uv[lab == big]
            lo, hi = q0.min(0) - 3 * cluster_eps, q0.max(0) + 3 * cluster_eps
            keep = np.zeros(len(idx), bool)
            for L in np.unique(lab[lab >= 0]):
                q = uv[lab == L]
                if L == big or (np.all(q.min(0) <= hi) and np.all(q.max(0) >= lo)):
                    keep[lab == L] = True
            part[idx[~keep]] = False
    return pts[part], pts[~part], dict(found=True, mask=part, band_mm=round(band_mm, 2), removed=int((~part).sum()), kept=int(part.sum()),
                                       normal=nrm.tolist(), tol_mm=tol, tried=tried)


def save_cloud(path, pts, err=None, clip=1.0, view=None):
    """Colours = error vs the true part (blue good -> red >= clip mm). If given, `view` (unit vectors
    towards the scanner when each point was taken) is stored in the normals field: a real scanner
    knows it too, and scanview uses it to orient surface normals for meshing."""
    import open3d as o3d
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(np.asarray(pts, np.float64)))
    if view is not None and len(view) == len(pts):
        pc.normals = o3d.utility.Vector3dVector(np.asarray(view, np.float64))
    if err is not None and len(pts):
        x = np.clip(np.asarray(err) / clip, 0, 1)
        col = np.stack([x, 1 - np.abs(2 * x - 1) * 0.6, 1 - x], 1)  # blue (good) -> red (>= clip mm)
        pc.colors = o3d.utility.Vector3dVector(col)
    o3d.io.write_point_cloud(str(path), pc)
