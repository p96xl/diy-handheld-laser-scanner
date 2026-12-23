"""Second pass on the poses: every frame is re-solved with its dots AND its own laser points.

Pass 1 (the tracker) uses only the dots, so each frame's pose carries its own small error and each laser
stroke lands a little off its neighbours -> ridges along the strokes ("zebra"). Here each frame's laser
points must also agree with a reference built from ALL frames:
  - anchors: shapes found hot and confirmed (planes, cylinders, scored >= anchor_min_score) - exact surfaces
  - surface: the pass-1 cloud averaged into small voxels, with normals from a wide neighbourhood
Point-to-surface residuals (mm, Huber) + dot reprojection residuals (px), Gauss-Newton on the 6-DOF pose,
ICP-style (correspondences re-found each round). Two rounds, rebuilding the reference in between.
Frames the tracker lost are retried from their neighbours' poses: kept only if dots or geometry pin them.
"""
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

from .geometry import inv_T, make_T, orthonormalize, rodrigues


def _xf(T, X):
    return X @ T[:3, :3].T + T[:3, 3]


class Reference:
    """Smoothed surface from many frames (voxel means + wide normals) plus exact anchor shapes."""

    def __init__(self, pts, view, voxel=0.25, normal_r=1.2, anchors=(), frame=None, min_frames=3):
        if frame is not None:                               # only surface seen by several frames: one
            key = np.floor(pts / (2 * voxel)).astype(np.int64)    # badly posed frame can't vouch for itself
            key = key[:, 0] * 73856093 ^ key[:, 1] * 19349663 ^ key[:, 2] * 83492791
            pair = np.unique(np.c_[key, frame], axis=0)
            uk, cnt = np.unique(pair[:, 0], return_counts=True)
            good = np.isin(key, uk[cnt >= min_frames])
            pts, view = pts[good], view[good]
        pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts))
        pc.normals = o3d.utility.Vector3dVector(view)
        pc = pc.voxel_down_sample(voxel)
        v = np.asarray(pc.normals).copy()
        pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=normal_r, max_nn=40))
        n = np.asarray(pc.normals)
        n *= np.sign((n * v).sum(1))[:, None]
        self.p, self.n = np.asarray(pc.points), n
        self.tree = cKDTree(self.p)
        # anchors: ONE tree over every anchor's support points, labelled by anchor (a tree per anchor queried
        # in a loop was thousands of queries per solver step on a big scan)
        self.anchors = list(anchors)
        sp, lab = [], []
        for i, a in enumerate(self.anchors):               # region = near the shape's support points
            q = a["_pts"][:: max(1, len(a["_pts"]) // 20000)]
            sp.append(q)
            lab.append(np.full(len(q), i))
        self.a_tree = cKDTree(np.concatenate(sp)) if sp else None
        self.a_lab = np.concatenate(lab) if lab else np.zeros(0, int)
        self.a_par = []
        for a in self.anchors:
            if a["type"] == "plane":
                self.a_par.append((0, np.array(a["normal"]), np.array(a["point"]), 0.0))
            else:
                self.a_par.append((1, np.array(a["axis"]), np.array(a["point"]), float(a["radius_mm"])))

    def residuals(self, P, gate):
        """For world points P: residual (mm) and d r / d point (unit normal), or NaN where no reference."""
        r = np.full(len(P), np.nan)
        g = np.zeros((len(P), 3))
        d, j = self.tree.query(P, distance_upper_bound=1.5)
        ok = np.isfinite(d)
        r[ok] = ((P[ok] - self.p[j[ok]]) * self.n[j[ok]]).sum(1)
        g[ok] = self.n[j[ok]]
        if self.a_tree is not None:                         # exact shapes override the cloud where they apply
            dd, jj = self.a_tree.query(P, distance_upper_bound=1.0)
            hit = np.isfinite(dd)
            lab = np.full(len(P), -1)
            lab[hit] = self.a_lab[jj[hit]]
            for i in np.unique(lab[hit]):
                m = lab == i
                kind, v, c, R = self.a_par[i]
                X = P[m]
                if kind == 0:
                    ra, ga = (X - c) @ v, np.broadcast_to(v, X.shape)
                else:
                    w = X - c
                    rad = w - np.outer(w @ v, v)
                    L = np.maximum(np.linalg.norm(rad, axis=1), 1e-9)
                    ra, ga = L - R, rad / L[:, None]
                r[m], g[m] = ra, ga
        r[np.abs(r) > gate] = np.nan
        return r, g


def refine_pose(tracker, T0, X, obs, ref, sig_pt, sig_px=0.5, iters=8, rounds=3, gate=0.6):
    """Gauss-Newton on the rig pose: dots (px) + laser points on the reference (mm)."""
    T = T0.copy()
    info = dict(n_pts=0, n_dots=0, cond=0.0)
    for _ in range(rounds):
        matches = tracker._match(T, obs, gate=4.0 * tracker.P.get("px_scale", 1.0)) if obs is not None else []
        # dot part: reuse the tracker's linearisation by solving dots-only normal equations inline
        for _ in range(iters):
            A, b = np.zeros((6, 6)), np.zeros(6)
            nd = 0
            if len(matches) >= 3:
                rd, Jd = _dot_lin(tracker, T, matches)
                a = np.abs(rd) / (2 * sig_px)
                w = np.where(a <= 1, 1, 1 / np.maximum(a, 1e-12)) / sig_px ** 2
                A += Jd.T @ (Jd * w[:, None])
                b += Jd.T @ (w * rd)
                nd = len(matches)
            P = _xf(T, X)
            r, g = ref.residuals(P, gate)
            m = np.isfinite(r)
            if m.sum() >= 20:
                m_ = T[:3, :3].T @ g[m].T                    # R^T n, per point (3, k)
                Jp = np.c_[np.cross(X[m], m_.T), m_.T]       # d r / d (w, v)
                a = np.abs(r[m]) / (2 * sig_pt)
                w = np.where(a <= 1, 1, 1 / np.maximum(a, 1e-12)) / sig_pt ** 2
                Ap = Jp.T @ (Jp * w[:, None])
                A += Ap
                b += Jp.T @ (w * r[m])
                info["cond"] = float(np.linalg.eigvalsh(Ap)[0] * sig_pt ** 2 / max(m.sum(), 1))
            if nd < 3 and m.sum() < 20:
                return T, dict(info, ok=False)
            try:
                dx = -np.linalg.solve(A + 1e-6 * np.eye(6), b)
            except np.linalg.LinAlgError:
                return T, dict(info, ok=False)
            T = orthonormalize(T @ make_T(rodrigues(dx[:3]), dx[3:]))
            if np.linalg.norm(dx[:3]) < 1e-7 and np.linalg.norm(dx[3:]) < 1e-5:
                break
        info.update(n_pts=int(m.sum()), n_dots=nd, rms_pt=float(np.sqrt(np.mean(r[m] ** 2))) if m.any() else np.nan)
    return T, dict(info, ok=True)


def _dot_lin(tracker, T, matches):
    """Residuals and Jacobian of the dot reprojections (same as Tracker._refine's inner function)."""
    import cv2
    cams = tracker.rig.cams
    by = {}
    for ci, mi, xy in matches:
        by.setdefault(ci, ([], []))
        by[ci][0].append(mi)
        by[ci][1].append(xy)
    Ti = inv_T(T)
    rs, Js = [], []
    for ci, (mi, xy) in by.items():
        cam = cams[ci]
        T_cr = inv_T(cam.T_rig_cam)
        q = tracker.map[np.array(mi)] @ Ti[:3, :3].T + Ti[:3, 3]
        pc = q @ T_cr[:3, :3].T + T_cr[:3, 3]
        px, J = cv2.projectPoints(pc.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), cam.K, cam.dist)
        rs.append((px.reshape(-1, 2) - np.array(xy)).ravel())
        R = T_cr[:3, :3]
        qx = np.zeros((len(q), 3, 3))
        qx[:, 0, 1], qx[:, 0, 2], qx[:, 1, 2] = -q[:, 2], q[:, 1], -q[:, 0]
        qx[:, 1, 0], qx[:, 2, 0], qx[:, 2, 1] = q[:, 2], -q[:, 1], q[:, 0]
        dpc = np.concatenate([R @ qx, np.broadcast_to(-R, (len(q), 3, 3))], 2)
        Js.append((J[:, 3:6].reshape(-1, 2, 3) @ dpc).reshape(-1, 6))
    return np.concatenate(rs), np.concatenate(Js)


def refine_poses(tracker, per_frame, T_est, ok, anchors, P, log=print, max_pts=400):
    """Second pass over all frames. Returns refined poses, ok flags, stats."""
    R = P.get("refine", {})
    rounds = R.get("rounds", 2)
    T_est, ok = T_est.copy(), ok.copy()
    n = len(T_est)
    rng = np.random.default_rng(0)
    Xf = []
    for k in range(n):
        X = np.concatenate([x for x in per_frame[k][1] if len(x)]) if any(len(x) for x in per_frame[k][1]) else np.zeros((0, 3))
        if len(X) > max_pts:
            X = X[rng.choice(len(X), max_pts, replace=False)]
        Xf.append(X)
    sig_pt = float(R.get("point_sigma_mm", 0) or np.median([s["sigma"] for f in per_frame for s in f[3]] or [0.1]))
    ok0 = ok.copy()
    recovered = rejected = 0
    fit = {}
    for rd in range(rounds):
        idx = np.flatnonzero(ok)
        pts = np.concatenate([_xf(T_est[k], Xf[k]) for k in idx if len(Xf[k])])
        view = np.concatenate([np.repeat((T_est[k][:3, 3])[None], len(Xf[k]), 0) - _xf(T_est[k], Xf[k]) for k in idx if len(Xf[k])])
        fr = np.concatenate([np.full(len(Xf[k]), k) for k in idx if len(Xf[k])])
        ref = Reference(pts, view / np.linalg.norm(view, axis=1, keepdims=True),
                        anchors=anchors if R.get("anchors", True) else (), frame=fr)
        moved = []
        for k in range(n):
            if len(Xf[k]) < 30:
                continue
            if ok[k]:
                T0 = T_est[k]
            else:                                            # lost: start from the nearest good neighbours
                prv = idx[idx < k]
                nxt = idx[idx > k]
                if not len(prv) and not len(nxt):
                    continue
                a = prv[-1] if len(prv) else nxt[0]
                if min(abs(k - a), abs((nxt[0] if len(nxt) else a) - k)) > R.get("max_gap_frames", 15):
                    continue
                T0 = T_est[a]
            T1, inf = refine_pose(tracker, T0, Xf[k], per_frame[k][0], ref, sig_pt, sig_px=R.get("dot_sigma_px", 0.5))
            if ok[k]:
                good = inf["ok"]
                # a tracked frame whose own laser points don't sit on the shared surface has a wrong pose
                # (e.g. a bad relocalisation): drop it rather than smear its strokes into the cloud
                if rd == rounds - 1 and inf["ok"]:
                    fit[k] = (inf.get("rms_pt", np.nan), inf["n_pts"] / max(len(Xf[k]), 1))
            else:   # recovering a lost frame: dots must agree, and the points must sit on the surface
                good = (inf["ok"] and inf["n_dots"] >= R.get("recover_min_dots", 5) and inf["n_pts"] >= 150
                        and inf.get("rms_pt", 9) < 1.5 * sig_pt)
            if not good:
                continue
            if ok[k]:
                moved.append(np.linalg.norm(T1[:3, 3] - T_est[k][:3, 3]))
            elif not ok0[k] or True:
                recovered += int(not ok[k])
                ok[k] = True
            T_est[k] = T1
        log(f"  refine round {rd + 1}: {len(moved)} frames moved {np.median(moved) if moved else 0:.3f} mm median, "
            f"{recovered} lost frames recovered, {rejected} bad frames dropped; anchors {len(anchors) if R.get('anchors', True) else 0}")
    # frames whose points fit the shared surface far worse than the others (or mostly miss it) have a
    # wrong pose: drop them. Judged against the spread over all frames, not a fixed noise level.
    if fit and R.get("reject_bad", True):
        ks = np.array(list(fit))
        rms = np.array([fit[k][0] for k in ks])
        frac = np.array([fit[k][1] for k in ks])
        med = np.nanmedian(rms)
        mad = 1.4826 * np.nanmedian(np.abs(rms - med))
        fm, fmad = np.median(frac), 1.4826 * np.median(np.abs(frac - np.median(frac)))
        bad = (rms > med + 6 * mad) | (frac < fm - 6 * fmad) | ~np.isfinite(rms)
        ok[ks[bad]] = False
        rejected = int(bad.sum())
        log(f"  refine: dropped {rejected} frames with a bad fit (rms > {med + 6 * mad:.3f} mm or "
            f"< {max(fm - 6 * fmad, 0):.0%} of points on the surface)")
    return T_est, ok, dict(recovered=recovered, rejected=rejected, sigma_pt=sig_pt)
