#!/usr/bin/env python3
"""Real-rig scanner: track the rig from the retro dots, stack the laser profiles into one cloud.

    ./.venv/bin/python tools/dottrack.py                  live: move the rig around the object, q to finish
    ./.venv/bin/python tools/dottrack.py --record         also save the raw frames (for re-running offline)
    ./.venv/bin/python tools/dottrack.py --from runs/real/<rec dir>   re-run on a recording (realscan/dottrack --record)

Per synced frame pair (Nano trigger, lasers alternating, LED rings flashing with every exposure):
  1. dots: bright compact blobs in both raw images -> centres rectified (no image crop) -> paired by row
     (|dy| <= DOT_DY, unambiguous) -> 3D in the rig frame (= rectified camera A frame, via Q)
  2. pose: those 3D dots matched to the dot map (nearest neighbour around the last pose; full constellation
     search when lost) -> robust rigid fit -> rig->world
  3. map: new dots are added as candidates; a dot is trusted once seen CONFIRM_N times within MAP_TOL mm.
     Headlight glints etc. move with the viewpoint and never confirm. The first frame defines the world frame.
  4. laser: peaks on the rectified images (dots masked out) -> row matching -> 3D -> world -> one cloud
Output: runs/real/scan_<time>/ cloud.ply (+ cloud.npy), dots.ply, poses.csv, summary.txt, preview.png

Accuracy is limited by the rig (2026-12-13: printed mount flexes ~0.2 deg -> mm-level). Move slowly: ~50 Hz
frames, exposure 0.9 ms, so blur isn't the limit, the overlap of dots between frames is (keep >= 4 in view).
Keys (live): q finish + save | space save snapshot of the cloud so far | r reset (new map)

--web: the 3D viewer from `sim live` (three.js, scansim/live_static) on http://<this PC>:8765 - phone, iPad or
laptop on the LAN / Tailscale. Shows the cloud building up (voxels coloured by how often seen: red once ->
green enough), the dots, the rig, TRACKING LOST, working distance + speed gauges. Works live and with --from.
"""
import argparse
import csv
import sys
import time
import types
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))
import realscan as RS                                    # noqa: E402
from scansim.merge import kabsch, match_dots             # noqa: E402
import dotba                                             # noqa: E402

DOT_SEG = 110            # px value: blob segmentation (LED-lit car body tops out ~100)
DOT_PEAK = 160           # a retro dot's brightest pixel (measured 168-255 at 0.9 ms)
DOT_AREA = (8, 800)
RING = (3, 12)           # px: annulus around the blob that must stay dark (the dots' black ring). A laser
RING_MAX = 3             # line running through, or a cluster of headlight glints, puts bright pixels there
DOT_DY = 2.5             # px, rectified row tolerance for a stereo dot pair (calibration is ~1 px off now)
Z_RANGE = (200, 900)     # mm
NN_GATE = 6.0            # mm, frame dot -> map dot at the predicted pose
FIT_TOL = 2.0            # mm, inlier residual of the rigid fit
MAP_TOL = 3.0            # mm, same dot when re-observed
CONFIRM_N = 3            # observations before a map dot is trusted
MIN_DOTS = 4             # matched stereo dots needed for a pose from 3D alone (relocalisation)
MIN_OBS = 5              # 2D observations (camera A + B together) for a pose from reprojection
MIN_OBS_DOTS = 3         # ... on at least this many different map dots
MAX_PX = 1.5             # px rms reprojection for an accepted 2D pose
INIT_DOTS = 3            # stereo dots to start a map
# dots seen by ONE camera join the map too: once the pose is known each such dot is a ray in the world; when a
# later ray (other frame or other camera) passes within RAY_GAP of an earlier one at >= RAY_ANGLE apart, the
# crossing point is a new map dot. (2026-12-13: the first recording kept only the 3 dots both cameras saw at
# the start -> lost for good once one left the view.)
RAY_GAP = 0.8            # mm
RAY_ANGLE = 3.0          # deg (~20 mm of rig motion at 400 mm)
RAY_KEEP = 120           # frames a ray waits for a partner
CONFIRM_2D = 5           # ... and such a dot is trusted after this many reprojection matches
SEARCH_PX = 120          # when the predicted dots miss: search this far for the image shift lining up most dots
LASER_THRESH = 100       # LED-lit body is ~50-80 grey: 40 picks up texture
LASER_THRESH_DARK = 40   # interleaved laser frames have the rings off: the body is ~black, 40 is safe
# INTERLEAVE (firmware i1): even trigger pulses = LED rings only (dots), odd = lasers only. Dot frames give the
# pose; a laser frame's pose is interpolated between the dot frames on either side (20 ms apart at 50 Hz), and
# re-interpolated after every map correction. No ring glare in the laser, no laser in the dot finder.
INTERP_MAX_GAP = 4       # frames: dot frames further apart than this -> the laser frames between are dropped
# camera B TILT tracking: 2026-12-14 scan, the rectified rows of B drifted -8.5..+3.5 px against A during the scan
# (camera B / its lens rocking ~0.3 deg when the rig is handled; lenses held with blu-tack) -> stereo dot pairs and
# laser rows stopped matching (45% tracked). Every dot frame measures the row offset from the dots both cameras
# see and keeps a tilt estimate (rotation of B about the rectified x axis); it's applied to B everywhere: dot
# pairing, the 2D pose fit, the bundle adjustment, ray growth, laser row matching. Sideways (yaw) motion doesn't
# show in the rows -> not corrected (depth error): the real fix is a rigid mount.
TILT_GAIN = 0.5          # fraction of each frame's measured offset applied
TILT_MAX = np.radians(1.5)
JUMP_MM = 12.0           # max rig move per frame since the last good pose (hand-held at 50 Hz: ~2 mm median);
JUMP_DEG = 4.0           # a bigger jump is a wrong pose fix (they made long streaks of spray, 2026-12-13)
CLEAN_R, CLEAN_K = 2.0, 6    # final cloud: keep points with >= K neighbours within R mm
# laser-plane check: each laser is a fixed sheet of light in the rig frame, so a real laser point lies on one of
# two planes. LED-ring highlights on glossy parts (each camera has its own ring -> different highlights in A
# and B) and laser glints get paired and triangulate tens of mm off (the "shotgun" spray under/over the hood,
# 2026-12-14: only ~45% of points were within 1 mm of a plane). The planes are fitted per scan (RANSAC) from
# the first frames, then every frame keeps only the points on its plane (earlier frames re-filtered).
PLANE_TOL = 1.0          # mm
PLANE_FIT_PTS = 40000    # rig-frame laser points collected before fitting
PLANE_MIN_ANGLE = 15.0   # deg between the two fitted planes (else the fit found the same laser twice)
# drift cleanup (tools/dotba.py): duplicate dots merged + bundle adjustment of poses and dots.
OPT_EVERY = 150          # tracked frames between background optimisations while scanning (~3 s)
OPT_KF = 5               # ... using every OPT_KF-th tracked frame (keyframes)
OPT_NFEV = 15            # ... and this many solver evaluations (keeps it to a few seconds)


def detect_dots(g):
    """Retro dots -> (N,2) intensity-weighted centres + mask of their pixels (to keep them out of the laser)."""
    n, lab, st, _ = cv2.connectedComponentsWithStats((g > DOT_SEG).astype(np.uint8), connectivity=8)
    cents, mask = [], np.zeros(g.shape, bool)
    Hh, Ww = g.shape
    for i in range(1, n):
        x, y, w, h, area = st[i]
        if not (DOT_AREA[0] <= area <= DOT_AREA[1]) or area / (w * h) < 0.45 or not (0.33 < w / h < 3.0):
            continue
        if x < RING[1] or y < RING[1] or x + w + RING[1] > Ww or y + h + RING[1] > Hh:
            continue
        x0, y0, x1, y1 = x - RING[1], y - RING[1], x + w + RING[1], y + h + RING[1]
        win = g[y0:y1, x0:x1]
        me = (lab[y0:y1, x0:x1] == i).astype(np.uint8)
        if win[me > 0].max() < DOT_PEAK:
            continue
        inner = cv2.dilate(me, np.ones((2 * RING[0] + 1, 2 * RING[0] + 1), np.uint8))
        if ((win > DOT_SEG) & (inner == 0)).sum() > RING_MAX:
            continue
        wgt = np.where(me > 0, win.astype(np.float32) - DOT_SEG, 0)
        yy, xx = np.mgrid[y0:y1, x0:x1]
        cents.append(((wgt * xx).sum() / wgt.sum(), (wgt * yy).sum() / wgt.sum()))
        mask[y0:y1, x0:x1] |= inner > 0
    return np.array(cents).reshape(-1, 2), mask


class Rect:
    """Calibration + rectification (same as realscan.Stereo, plus point rectification)."""

    def __init__(self, path=RS.CALIB):
        fs = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
        g = lambda k: fs.getNode(k).mat()
        self.K = {"A": g("K_A"), "B": g("K_B")}
        self.D = {"A": g("D_A"), "B": g("D_B")}
        R1, R2, P1, P2, self.Q, _, _ = cv2.stereoRectify(self.K["A"], self.D["A"], self.K["B"], self.D["B"],
                                                         (RS.W, RS.H), g("R"), g("T"), alpha=0)
        self.R, self.P = {"A": R1, "B": R2}, {"A": P1, "B": P2}
        self.st = RS.Stereo(path)                       # image maps, f, base, sign
        self.R1 = R1
        self.R2 = R2
        self.f, self.base, self.sign = self.st.f, self.st.base, self.st.sign
        self.Rab, self.Tab = g("R"), g("T").reshape(3)

    def tiltM(self, delta):
        """Rotation of camera B by delta (rad, scalar or (N,)) about the rectified x axis, in camera-B coords."""
        d = np.atleast_1d(np.asarray(delta, float))
        c, s_ = np.cos(d), np.sin(d)
        Rx = np.zeros((len(d), 3, 3))
        Rx[:, 0, 0] = 1
        Rx[:, 1, 1], Rx[:, 1, 2], Rx[:, 2, 1], Rx[:, 2, 2] = c, -s_, s_, c
        return self.R2.T @ Rx @ self.R2                 # (N,3,3)

    def project(self, Xr, cam, delta=None):
        """Rig-frame (rectified A) points -> raw pixels in camera cam; nan where behind the camera.
        delta: camera B tilt (rad), scalar or one per point."""
        Xc = Xr @ self.R1                              # rectified A -> camera A
        if cam == "B":
            Xc = Xc @ self.Rab.T + self.Tab
            if delta is not None and np.any(np.asarray(delta) != 0):
                M = self.tiltM(delta)
                Xc = np.einsum("nij,nj->ni", M, Xc) if len(M) > 1 else Xc @ M[0].T
        px, _ = cv2.projectPoints(Xc.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), self.K[cam], self.D[cam])
        px = px.reshape(-1, 2)
        px[Xc[:, 2] <= 1] = np.nan
        return px

    def pts(self, xy, cam, delta=0.0):
        if len(xy) == 0:
            return np.zeros((0, 2))
        Rr = self.R[cam]
        if cam == "B" and delta:
            Rr = self.R2 @ self.tiltM(-delta)[0] @ self.R2.T @ self.R2    # undo the tilt, then rectify
        return cv2.undistortPoints(xy.reshape(-1, 1, 2).astype(np.float64), self.K[cam], self.D[cam],
                                   R=Rr, P=self.P[cam]).reshape(-1, 2)

    def to3d(self, xyd):
        """(N,3) rectified-A x, y, disparity -> 3D (rectified A frame, mm)."""
        if len(xyd) == 0:
            return np.zeros((0, 3))
        X = cv2.perspectiveTransform(xyd.reshape(1, -1, 3).astype(np.float64), self.Q)[0]
        return X * np.sign(np.median(X[:, 2]))


def stereo_dots(ra, rb, rc):
    """Rectified dot centres A, B -> unambiguous row pairs -> 3D. Returns (X, idxA, idxB)."""
    if len(ra) == 0 or len(rb) == 0:
        return np.zeros((0, 3)), [], []
    dmin, dmax = rc.f * rc.base / Z_RANGE[1], rc.f * rc.base / Z_RANGE[0]
    dy = np.abs(ra[:, None, 1] - rb[None, :, 1])
    disp = (ra[:, None, 0] - rb[None, :, 0]) * rc.sign
    ok = (dy <= DOT_DY) & (disp > dmin) & (disp < dmax)
    out, ia, ib = [], [], []
    for i in range(len(ra)):
        js = np.flatnonzero(ok[i])
        if len(js) != 1:                               # none, or ambiguous on this row band
            continue
        j = js[0]
        if ok[:, j].sum() != 1:                        # B dot claimed by two A dots
            continue
        out.append((ra[i, 0], ra[i, 1], ra[i, 0] - rb[j, 0]))
        ia.append(i)
        ib.append(j)
    return rc.to3d(np.array(out)), ia, ib


def interp_pose(T0, T1, a):
    """Pose a of the way from T0 to T1 (rotation along the shortest arc)."""
    rel = np.linalg.inv(T0) @ T1
    rv = cv2.Rodrigues(rel[:3, :3])[0].ravel() * a
    d = np.eye(4)
    d[:3, :3], d[:3, 3] = cv2.Rodrigues(rv.reshape(3, 1))[0], rel[:3, 3] * a
    return T0 @ d


def fit_plane_ransac(P, tol=0.5, iters=500, seed=0):
    rng = np.random.default_rng(seed)
    best, bn = None, 0
    for _ in range(iters):
        s3 = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(s3[1] - s3[0], s3[2] - s3[0])
        if np.linalg.norm(n) < 1e-6:
            continue
        n /= np.linalg.norm(n)
        k = int((np.abs(P @ n - n @ s3[0]) < tol).sum())
        if k > bn:
            bn, best = k, (n, n @ s3[0])
    n, c = best
    Q = P[np.abs(P @ n - c) < tol]
    m = Q.mean(0)
    n = np.linalg.svd(Q - m)[2][2]
    return n, float(n @ m), len(Q)


def fit_laser_planes(P):
    """Rig-frame laser points of many frames -> the two laser planes [(n, c)] with n.x = c, or None."""
    n1, c1, k1 = fit_plane_ransac(P)
    if k1 < 0.15 * len(P):
        return None
    rest = P[np.abs(P @ n1 - c1) > 3.0]
    if len(rest) < 1000:
        return [(n1, c1)]                            # one laser only (m3 / m4)
    n2, c2, k2 = fit_plane_ransac(rest)
    ang = np.degrees(np.arccos(min(1.0, abs(n1 @ n2))))
    if ang < PLANE_MIN_ANGLE or k2 < 0.1 * k1:
        return [(n1, c1)]
    return [(n1, c1), (n2, c2)]


def on_plane(L, planes):
    """One frame's rig-frame laser points -> those on the frame's laser plane (the plane most of them fit)."""
    if planes is None or len(L) == 0:
        return L
    d = np.array([np.abs(L @ n - c) for n, c in planes])
    k = int(np.argmax((d < PLANE_TOL).sum(1)))
    return L[d[k] < PLANE_TOL]


def rigid_fit(src, dst):
    """Robust Kabsch src->dst (rig dots -> map dots). Returns T, inlier mask, rms."""
    m = np.ones(len(src), bool)
    T = np.eye(4)
    for _ in range(4):
        if m.sum() < 3:
            return None, m, np.inf
        R, t = kabsch(src[m], dst[m])
        r = np.linalg.norm(src @ R.T + t - dst, axis=1)
        m_new = r < max(FIT_TOL, 2.5 * np.median(r[m]))
        if (m_new == m).all():
            break
        m = m_new
    T[:3, :3], T[:3, 3] = R, t
    return T, m, float(np.sqrt(np.mean(r[m] ** 2))) if m.any() else np.inf


FAR = 1e7                # a merged-away dot is parked here: never matches anything


class DotMap:
    def __init__(self):
        self.sum = np.zeros((0, 3))
        self.n = np.zeros(0, int)        # 3D (stereo / ray) observations averaged into the position
        self.seen = np.zeros(0, int)     # 2D reprojection matches while tracking
        self.alive = np.zeros(0, bool)   # False: merged into another dot (ids stay stable)

    def add(self, x):
        self.sum = np.vstack([self.sum, x])
        self.n = np.append(self.n, 1)
        self.seen = np.append(self.seen, 0)
        self.alive = np.append(self.alive, True)
        return len(self.n) - 1

    def kill(self, i):
        self.alive[i] = False
        self.sum[i] = FAR * self.n[i]

    def set_pos(self, i, x):
        self.sum[i] = np.asarray(x) * max(self.n[i], 1)

    @property
    def pos(self):
        return self.sum / np.maximum(self.n, 1)[:, None]

    def confirmed(self):
        return np.flatnonzero(((self.n >= CONFIRM_N) | (self.seen >= CONFIRM_2D)) & self.alive)

    def update(self, Xw):
        """World dots of a tracked frame: average into nearby map dots, add the rest as candidates.
        Returns the map id of each point."""
        ids = []
        if len(Xw) == 0:
            return ids
        if len(self.n):
            d, j = cKDTree(self.pos).query(Xw)
        else:
            d, j = np.full(len(Xw), np.inf), np.zeros(len(Xw), int)
        used = set()
        for x, dd, jj in zip(Xw, d, j):
            if dd < MAP_TOL and jj not in used:
                self.sum[jj] += x
                self.n[jj] += 1
                used.add(jj)
                ids.append(int(jj))
            else:
                ids.append(self.add(x))
        return ids


class Scanner:
    def __init__(self, rc):
        self.rc = rc
        self.reset()

    def reset(self):
        self.map = DotMap()
        self.T = None                    # rig -> world of the last good frame
        self.cloud = []
        self.poses = []                  # (frame, ok, n_dots, n_match, rms, T flat)
        self.n_frames = self.n_ok = self.n_jumps = self.last_ok = 0
        self.pend = {"o": np.zeros((0, 3)), "d": np.zeros((0, 3)), "f": np.zeros(0, int),
                     "cam": np.zeros(0, "<U1"), "xy": np.zeros((0, 2))}
        self.T_prev = self.f_prev = None
        self.rec = {}                    # frame -> dict(T, obs [(cam, dot id, xy)], L laser points in the rig frame)
        self.epoch = 0                   # +1 every time the map/poses get corrected (viewer redraws)
        self.frozen = False              # map fixed (two-phase mode): track only, never add/move dots
        self.mapping = False             # phase 1 of two-phase: dots only, no laser
        self.opt_thread = self.opt_result = None
        self.last_opt_n = 0
        self.planes = None               # laser planes in the rig frame (fitted from this scan)
        self.pending = []                # interleave: (frame, rig-frame laser points) waiting for the next pose
        self.prev_dot_ok = None
        self.last_kind = "laser"
        self.m_laser = None              # running mean brightness of laser frames (rings off)
        self.last_info = None
        self.n_laser_dropped = 0
        self.n_dotf = 0                  # frames with the rings lit (all frames when not interleaved)
        self.delta = 0.0                 # camera B tilt estimate (rad), see TILT_GAIN
        self.tilt_log = []
        self.plane_buf = 0
        self.kept = [0, 0]               # laser points kept / triangulated
        self.opt_log = []
        self.last_m = []

    def track2d(self, T0, obs):
        """Pose from the dots each camera sees on its own: project the confirmed map at T0, match within a
        shrinking gate, least-squares on the reprojection error in both cameras."""
        from scipy.optimize import least_squares
        from scansim.geometry import make_T, rodrigues
        # candidates too (matching them is how they confirm); a frozen map is all confirmed already
        conf = self.map.confirmed() if self.frozen else np.flatnonzero(self.map.alive)
        self.last_m = []
        if len(conf) < MIN_OBS_DOTS:
            return None, 0, np.inf
        mp = self.map.pos[conf]
        T = T0
        for stage, gate in enumerate((12.0, 5.0, 3.0)):
            m = []                                     # (cam, map row, obs xy, obs index)
            for cam, o in obs.items():
                if len(o) == 0:
                    continue
                px = self.rc.project((mp - T[:3, 3]) @ T[:3, :3], cam, self.delta if cam == "B" else None)
                ok = np.isfinite(px[:, 0])
                if ok.sum() == 0:
                    continue
                vi = np.flatnonzero(ok)
                pv = px[vi]
                if stage == 0:                         # prediction can be off by a fast move: vote a shift
                    D = (o[:, None, :] - pv[None, :, :]).reshape(-1, 2)
                    D = D[np.einsum("ij,ij->i", D, D) < SEARCH_PX ** 2]
                    if len(D):
                        nb = cKDTree(D).query_ball_point(D, 4.0)
                        votes = np.array([len(x) for x in nb])
                        if votes.max() >= 2:
                            pv = pv + D[nb[int(np.argmax(votes))]].mean(0)
                d, j = cKDTree(pv).query(o, distance_upper_bound=gate)
                best = {}
                for oi in np.flatnonzero(np.isfinite(d)):
                    mi = vi[j[oi]]
                    if mi not in best or d[oi] < best[mi][0]:
                        best[mi] = (d[oi], oi)
                m += [(cam, mi, o[oi], oi) for mi, (_, oi) in best.items()]
            ids = {mi for _, mi, _, _ in m}
            cf = set(self.map.confirmed())
            if len(m) < MIN_OBS or len(ids) < MIN_OBS_DOTS or (len(cf) >= MIN_OBS_DOTS and not ids & cf):
                return None, len(m), np.inf
            cams = np.array([c for c, _, _, _ in m]); idx = np.array([mi for _, mi, _, _ in m])
            xy = np.array([x for _, _, x, _ in m])

            def res(p, T=T):
                Tn = T @ make_T(rodrigues(p[:3]), p[3:])
                out = np.zeros((len(m), 2))
                for cam in ("A", "B"):
                    k = cams == cam
                    if k.any():
                        out[k] = self.rc.project((mp[idx[k]] - Tn[:3, 3]) @ Tn[:3, :3], cam,
                                                 self.delta if cam == "B" else None) - xy[k]
                return np.nan_to_num(out, nan=50.0).ravel()
            sol = least_squares(res, np.zeros(6), loss="huber", f_scale=1.0, x_scale=[1e-3] * 3 + [1.0] * 3)
            T = T @ make_T(rodrigues(sol.x[:3]), sol.x[3:])
        r = sol.fun.reshape(-1, 2)
        rms = float(np.sqrt(np.mean(np.sum(r ** 2, 1))))
        if rms >= MAX_PX:
            return None, len(m), rms
        err = np.linalg.norm(r, axis=1)
        self.last_m = [(c, conf[mi], oi) for (c, mi, _, oi), e in zip(m, err) if e < 1.5]
        return T, len(m), rms

    def rays(self, T, cam, xy):
        """Pixels of camera cam at rig pose T -> world rays (origin, unit direction)."""
        rc = self.rc
        u = cv2.undistortPoints(xy.reshape(-1, 1, 2).astype(np.float64), rc.K[cam], rc.D[cam]).reshape(-1, 2)
        d = np.column_stack([u, np.ones(len(u))])
        o = np.zeros(3)
        if cam == "B":                               # B -> camera A frame (tilt of B undone first)
            if self.delta:
                d = d @ rc.tiltM(self.delta)[0]          # actual B -> nominal B: M^T d
            d = d @ rc.Rab
            o = -rc.Rab.T @ rc.Tab
        d = d @ rc.R1.T                              # camera A -> rig (rectified A)
        o = rc.R1 @ o
        d = d @ T[:3, :3].T
        d /= np.linalg.norm(d, axis=1, keepdims=True)
        return np.broadcast_to(T[:3, :3] @ o + T[:3, 3], d.shape).copy(), d

    def grow(self, T, obs, used, fobs):
        """Unmatched single-camera dots -> rays; pair with earlier rays that cross them -> new map dots.
        fobs: this frame's {(cam, obs index): dot id}, extended with the new dots."""
        new = 0
        for cam, o in obs.items():
            free = [i for i in range(len(o)) if (cam, i) not in used]
            if not free:
                continue
            O, D = self.rays(T, cam, o[free])
            for oi, oo, dd in zip(free, O, D):
                P = self.pend
                if len(P["o"]):
                    w = P["o"] - oo
                    b = P["d"] @ dd
                    den = 1 - b ** 2
                    with np.errstate(divide="ignore", invalid="ignore"):
                        s1 = ((w @ dd) - b * (P["d"] * w).sum(1)) / den       # along the new ray
                        s2 = ((P["d"] * w).sum(1) - b * (w @ dd)) / den * -1  # along the old ray
                    p1 = oo + s1[:, None] * dd
                    p2 = P["o"] + s2[:, None] * P["d"]
                    gap = np.linalg.norm(p1 - p2, axis=1)
                    ang = np.degrees(np.arccos(np.clip(b, -1, 1)))
                    ok = (gap < RAY_GAP) & (ang >= RAY_ANGLE) & (s1 > Z_RANGE[0]) & (s1 < Z_RANGE[1]) & \
                         (s2 > Z_RANGE[0]) & (s2 < Z_RANGE[1])
                    if ok.any():
                        k = np.flatnonzero(ok)
                        k = k[np.argsort(gap[k])]
                        x = (p1[k[0]] + p2[k[0]]) / 2
                        unique = len(k) == 1 or gap[k[1]] > 2 * gap[k[0]] + 0.2 or \
                            np.linalg.norm((p1[k[1]] + p2[k[1]]) / 2 - x) < 1.0
                        near = len(self.map.n) and np.min(np.linalg.norm(self.map.pos - x, axis=1)) < MAP_TOL
                        if unique and not near:
                            did = self.map.add(x)
                            new += 1
                            fobs[(cam, oi)] = did
                            same = k[np.linalg.norm((p1[k] + p2[k]) / 2 - x, axis=1) < 1.0]
                            for q in same:               # the earlier rays were observations of this dot too
                                r = self.rec.get(int(P["f"][q]))
                                if r is not None:
                                    r["obs"].append((str(P["cam"][q]), did, P["xy"][q].copy()))
                            keep = np.ones(len(P["o"]), bool)
                            keep[same] = False
                            for key in P:
                                P[key] = P[key][keep]
                            continue
                for key, v in (("o", oo), ("d", dd), ("xy", o[oi])):
                    P[key] = np.vstack([P[key], v])
                P["f"] = np.append(P["f"], self.n_frames)
                P["cam"] = np.append(P["cam"], cam)
        P = self.pend
        keep = P["f"] > self.n_frames - RAY_KEEP
        for key in P:
            P[key] = P[key][keep]
        return new

    def update_tilt(self, da, db):
        """Measure B's row offset against A from this frame's dots (vote over all plausible pairs) and move the
        tilt estimate towards it."""
        if len(da) < 2 or len(db) < 2:
            return
        rc = self.rc
        ra, rb = rc.pts(da, "A"), rc.pts(db, "B", self.delta)
        dy = rb[None, :, 1] - ra[:, None, 1]
        disp = (ra[:, None, 0] - rb[None, :, 0]) * rc.sign
        c = dy[(disp > rc.f * rc.base / Z_RANGE[1]) & (disp < rc.f * rc.base / Z_RANGE[0]) & (np.abs(dy) < 15)]
        if len(c) < 2:
            return
        h, e = np.histogram(c, bins=np.arange(-15, 15.5, 1.0))
        k = int(np.argmax(h))
        if h[k] < 2 or (len(da) >= 4 and h[k] < 3):
            return
        mid = (e[k] + e[k + 1]) / 2
        off = float(np.mean(c[np.abs(c - mid) <= 1.0]))
        self.delta = float(np.clip(self.delta - TILT_GAIN * off / rc.f, -TILT_MAX, TILT_MAX))
        self.tilt_log.append((self.n_frames, self.delta))

    def predict(self):
        """Constant-velocity guess of the pose for this frame from the last two good poses."""
        if self.T_prev is None or self.f_prev is None or self.last_ok <= self.f_prev:
            return self.T
        from scansim.geometry import make_T, rodrigues
        rel = np.linalg.inv(self.T_prev) @ self.T
        k = min((self.n_frames - self.last_ok) / (self.last_ok - self.f_prev), 5.0)
        rv = cv2.Rodrigues(rel[:3, :3])[0].ravel()
        return self.T @ make_T(rodrigues(rv * k), rel[:3, 3] * k)

    def track(self, X):
        """3D rig-frame dots -> rig->world pose (or None)."""
        conf = self.map.confirmed()
        pool = conf if len(conf) >= MIN_DOTS else np.flatnonzero(self.map.alive)
        if len(pool) < MIN_DOTS or len(X) < MIN_DOTS:
            return None, 0, np.inf
        mp = self.map.pos[pool]
        if self.T is not None:           # nearest neighbour around the last pose
            Xw = X @ self.T[:3, :3].T + self.T[:3, 3]
            d, j = cKDTree(mp).query(Xw)
            m = d < NN_GATE
            if m.sum() >= MIN_DOTS:
                T, inl, rms = rigid_fit(X[m], mp[j[m]])
                if T is not None and inl.sum() >= MIN_DOTS:
                    return T, int(inl.sum()), rms
        # lost (or first frames after a jump): constellation search against the whole map
        T, n = match_dots(X, mp, tol=1.5, inlier_mm=FIT_TOL, iters=300)
        if T is None or n < MIN_DOTS:
            return None, n, np.inf
        Xw = X @ T[:3, :3].T + T[:3, 3]
        d, j = cKDTree(mp).query(Xw)
        m = d < FIT_TOL * 1.5
        T2, inl, rms = rigid_fit(X[m], mp[j[m]])
        return (T2, int(inl.sum()), rms) if T2 is not None and inl.sum() >= MIN_DOTS else (None, n, np.inf)

    interleave = False

    def process(self, ga, gb):
        """One synced raw frame pair -> dict with what happened (for the display)."""
        if not self.interleave:
            return self.process_dots(ga, gb, laser=True)
        da, ma = detect_dots(ga)
        db, mb = detect_dots(gb)
        nd = len(da) + len(db)
        # dot frame if the rings lit dots; otherwise by brightness (2026-12-14: lit frames mean ~5, laser frames
        # ~0.3: the rings light the whole object); before that is known, by the alternation
        m = float(ga[::4, ::4].mean())
        if nd >= 3:
            kind = "dots"
        elif self.m_laser is not None:
            kind = "dots" if m > 3 * self.m_laser + 0.5 else "laser"
        else:
            kind = "laser" if self.last_kind == "dots" else "dots"
        if kind == "laser":
            self.m_laser = m if self.m_laser is None else 0.9 * self.m_laser + 0.1 * m
        self.last_kind = kind
        if kind == "dots":
            info = self.process_dots(ga, gb, laser=False, pre=(da, ma, db, mb))
            if info["ok"]:
                info.update(self.place_pending())
            return info
        self.n_frames += 1
        if not self.mapping:
            L = self.laser_rig(ga, gb, None, None, LASER_THRESH_DARK)
            if len(L):
                self.pending.append((self.n_frames, L))
        info = dict(self.last_info) if self.last_info else dict(dots_a=da, dots_b=db, ia=[], ib=[], n3d=0,
                                                                 ok=False, match=0, rms=np.nan, laser=0, how="")
        info.update(kind="laser", laser=0, laser_w=None)
        return info

    def place_pending(self):
        """A dot frame just got a pose: place the laser frames since the previous good dot frame by
        interpolating between the two poses."""
        f1 = self.n_frames
        f0 = self.prev_dot_ok
        self.prev_dot_ok = f1
        out, Lw_all = 0, []
        keep = []
        for f, L in self.pending:
            if f > f1:
                keep.append((f, L))
                continue
            if f0 is None or f < f0 or f1 - f0 > INTERP_MAX_GAP:
                self.n_laser_dropped += 1
                continue
            a = (f - f0) / (f1 - f0)
            T = interp_pose(self.rec[f0]["T"], self.rec[f1]["T"], a)
            self.rec[f] = dict(T=T, obs=[], L=L.astype(np.float32), interp=(f0, f1, a))
            Lw = (L @ T[:3, :3].T + T[:3, 3]).astype(np.float32)
            self.cloud.append(Lw)
            Lw_all.append(Lw)
            out += len(L)
        self.pending = keep
        return dict(laser=out, laser_w=np.concatenate(Lw_all) if Lw_all else None)

    def laser_rig(self, ga, gb, ma, mb, thresh):
        """Laser points of one frame in the rig frame, on a laser plane (planes fitted on the fly)."""
        rc = self.rc
        if ma is not None:
            ga, gb = ga.copy(), gb.copy()
            ga[ma] = 0
            gb[mb] = 0
        ra, rb = rc.st.rect(ga, "A"), rc.st.rect(gb, "B")
        pa, pb = RS.laser_peaks(ra, thresh), RS.laser_peaks(rb, thresh)
        if self.delta and len(pb):                   # B's rows sit -f*delta off: put them back, keep whole rows
            pb = pb.copy()
            pb[:, 1] = np.round(pb[:, 1] + rc.f * self.delta)
            pb = pb[(pb[:, 1] >= 0) & (pb[:, 1] < RS.H)]
        L = RS.triangulate(RS.match_rows(pa, pb, rc.st, zmin=Z_RANGE[0], zmax=Z_RANGE[1]), rc.st)
        self.kept[1] += len(L)
        if self.planes is None:
            self.plane_buf += len(L)
            if self.plane_buf >= PLANE_FIT_PTS:
                self.fit_planes(extra=L)
        if self.planes is not None:
            L = on_plane(L, self.planes)
            self.kept[0] += len(L)
        return L

    def process_dots(self, ga, gb, laser=True, pre=None):
        """One frame with the LED rings lit: dots -> pose (+ its laser profile when not interleaved)."""
        rc = self.rc
        self.n_frames += 1
        self.n_dotf += 1
        da, ma, db, mb = pre if pre is not None else (*detect_dots(ga), *detect_dots(gb))
        self.update_tilt(da, db)
        X, ia, ib = stereo_dots(rc.pts(da, "A"), rc.pts(db, "B", self.delta), rc)
        info = dict(dots_a=da, dots_b=db, ia=ia, ib=ib, n3d=len(X), ok=False, match=0, rms=np.nan, laser=0,
                    how="")
        if len(self.map.n) == 0:
            if len(X) >= INIT_DOTS:      # first usable frame defines the world
                self.T = np.eye(4)
                ids = self.map.update(X)
                info.update(ok=True, match=len(X), rms=0.0, how="init")
                obs = []
                for k, (i, j) in enumerate(zip(ia, ib)):
                    obs += [("A", ids[k], da[i].copy()), ("B", ids[k], db[j].copy())]
                self.rec[self.n_frames] = dict(T=np.eye(4), L=None, obs=obs, delta=self.delta)
        else:
            T = None
            if self.T is not None:       # normal case: every dot either camera sees, around the predicted pose
                T, nm, rms = self.track2d(self.predict(), {"A": da, "B": db})
                info.update(match=nm, rms=rms, how="2D px")
            if T is None:                # lost / not enough confirmed dots yet: 3D stereo dots vs the map
                T, nm, rms = self.track(X)
                info.update(match=nm, rms=rms, how="3D mm")
                if rms >= FIT_TOL:
                    T = None
            if T is not None and self.T is not None:
                gap = self.n_frames - self.last_ok
                dt = np.linalg.norm(T[:3, 3] - self.T[:3, 3])
                dang = np.degrees(np.arccos(np.clip((np.trace(T[:3, :3].T @ self.T[:3, :3]) - 1) / 2, -1, 1)))
                if dt > JUMP_MM * gap or dang > JUMP_DEG * gap:
                    info["how"] += " JUMP rejected"
                    info["jumps"] = 1
                    self.n_jumps += 1
                    T = None
            if T is not None:
                self.T_prev, self.f_prev = self.T, self.last_ok
                self.T = T
                info["ok"] = True
                fobs = {}                        # (cam, obs index) -> dot id, for the cleanup pass
                if not self.frozen:
                    ids = self.map.update(X @ T[:3, :3].T + T[:3, 3])
                    for k, (i, j) in enumerate(zip(ia, ib)):
                        fobs[("A", i)] = fobs[("B", j)] = ids[k]
                if info["how"].startswith("2D"):
                    for c, gi, oi in self.last_m:
                        fobs.setdefault((c, oi), int(gi))
                    for gi in {gi for _, gi, _ in self.last_m}:
                        self.map.seen[gi] += 1
                if not self.frozen:
                    used = set(fobs) | {("A", i) for i in ia} | {("B", j) for j in ib}
                    info["grown"] = self.grow(T, {"A": da, "B": db}, used, fobs)
                self.rec[self.n_frames] = dict(
                    T=T.copy(), L=None, delta=self.delta,
                    obs=[(c, did, (da if c == "A" else db)[oi].copy()) for (c, oi), did in fobs.items()])
        if info["ok"]:
            self.n_ok += 1
            self.last_ok = self.n_frames
        if info["ok"] and not self.mapping and laser:
            # laser profile of this frame, dots masked out (their bright discs aren't laser)
            L = self.laser_rig(ga, gb, ma, mb, LASER_THRESH)
            if len(L):
                Lw = (L @ self.T[:3, :3].T + self.T[:3, 3]).astype(np.float32)
                self.cloud.append(Lw)
                self.rec[self.n_frames]["L"] = L.astype(np.float32)
                info["laser"] = len(L)
                info["laser_w"] = Lw
        self.poses.append((self.n_frames, int(info["ok"]), len(X), info["match"], info["rms"],
                           *(self.T.ravel() if self.T is not None else np.full(16, np.nan))))
        if self.online and not self.frozen:
            self.maybe_optimize()
        info["kind"] = "dots"
        self.last_info = info
        return info

    def fit_planes(self, log=print, extra=None):
        """Fit the two laser planes from the frames so far, then re-filter those frames."""
        parts = [r["L"] for r in self.rec.values() if r["L"] is not None] + [L for _, L in self.pending]
        if extra is not None:
            parts.append(extra)
        P = np.concatenate(parts).astype(float)
        if len(P) > 200000:
            P = P[np.random.default_rng(0).choice(len(P), 200000, replace=False)]
        pl = fit_laser_planes(P)
        if pl is None:
            self.plane_buf = 0                       # try again after another batch
            return
        self.planes = pl
        k0 = k1 = 0
        for r in self.rec.values():
            if r["L"] is not None:
                k1 += len(r["L"])
                r["L"] = on_plane(r["L"], pl)
                k0 += len(r["L"])
        self.pending = [(f, on_plane(L, pl)) for f, L in self.pending]
        self.kept[0] += k0
        self.cloud = [(r["L"] @ r["T"][:3, :3].T + r["T"][:3, 3]).astype(np.float32)
                      for r in self.rec.values() if r["L"] is not None and len(r["L"])]
        self.epoch += 1                              # viewer redraws without the spray
        ang = f"{np.degrees(np.arccos(abs(pl[0][0] @ pl[1][0]))):.1f} deg apart" if len(pl) == 2 else "one laser"
        log(f"laser planes fitted ({ang}): {k0}/{k1} points so far are on a plane")

    # ------------------------------------------------------------ drift cleanup
    online = True                        # background optimisation while scanning

    def _snapshot(self, fids):
        """Observations of the chosen frames as arrays, plus co-observation sets from ALL frames."""
        F, C, D, XY, DL = [], [], [], [], []
        for f in fids:
            dl = self.rec[f].get("delta", 0.0)
            for c, d, xy in self.rec[f]["obs"]:
                F.append(f); C.append(c); D.append(d); XY.append(xy); DL.append(dl)
        obs = dict(fid=np.array(F, int), cam=np.array(C, "<U1"), did=np.array(D, int),
                   xy=np.array(XY, float).reshape(-1, 2), delta=np.array(DL, float))
        co_f, co_d = [], []
        for f, r in self.rec.items():
            for _, d, _ in r["obs"]:
                co_f.append(f); co_d.append(d)
        poses = {f: self.rec[f]["T"].copy() for f in fids}
        dots = {int(i): self.map.pos[i].copy() for i in np.flatnonzero(self.map.alive)}
        return poses, dots, obs, (np.array(co_f, int), np.array(co_d, int))

    def _opt_core(self, poses, dots, obs, co, max_nfev, rounds=2, log=None):
        """merge duplicates -> bundle adjust (x rounds). Returns new poses, new dots, {merged id: kept id}."""
        remap = {}
        for rnd in range(rounds):
            m = dotba.merge_duplicates(dots, co[0], np.array([remap.get(int(d), int(d)) for d in co[1]]))
            for a, b in m.items():
                remap[a] = b
            for a in list(remap):                       # resolve chains a->b->c
                b = remap[a]
                while b in remap:
                    b = remap[b]
                remap[a] = b
            for a in remap:
                dots.pop(a, None)
            did = np.array([remap.get(int(d), int(d)) for d in obs["did"]])
            ob = dict(obs, did=did)
            cnt = {}
            for f, d in zip(ob["fid"], ob["did"]):
                cnt.setdefault(int(d), set()).add(int(f))
            use = {d: x for d, x in dots.items() if len(cnt.get(d, ())) >= 2}
            if log:
                log(f"  round {rnd + 1}: merged {len(m)} duplicate dots, {len(use)} dots in the adjustment")
            if len(use) < 4:
                break
            poses, newd, r = dotba.bundle_adjust(self.rc, poses, use, ob, fixed=min(poses), max_nfev=max_nfev,
                                                 log=log)
            dots.update(newd)
        return poses, dots, remap

    def _apply(self, res, fids):
        """Put an optimisation result into the live state. Frames/dots newer than the snapshot move with the
        correction of the newest optimised frame."""
        poses, dots, remap = res
        for a, b in remap.items():
            if a < len(self.map.alive) and self.map.alive[a]:
                self.map.n[b] += self.map.n[a]
                self.map.seen[b] += self.map.seen[a]
                self.map.kill(a)
        for r in self.rec.values():
            r["obs"] = [(c, remap.get(d, d), xy) for c, d, xy in r["obs"]]
        known = set(dots)
        f_sorted = sorted(fids)
        corr = {f: poses[f] @ np.linalg.inv(self.rec[f]["T"]) for f in f_sorted}
        C_last = corr[f_sorted[-1]]
        for d, x in dots.items():
            self.map.set_pos(d, x)
        for i in np.flatnonzero(self.map.alive):         # dots added after the snapshot
            if int(i) not in known:
                self.map.set_pos(i, C_last[:3, :3] @ self.map.pos[i] + C_last[:3, 3])
        fs = np.array(f_sorted)
        for f, r in self.rec.items():
            if f in poses:
                r["T"] = poses[f].copy()
            else:                                         # not a keyframe: nearest earlier keyframe's correction
                k = np.searchsorted(fs, f) - 1
                r["T"] = (corr[fs[k]] if k >= 0 else corr[fs[0]]) @ r["T"]
        for r in self.rec.values():                      # interleaved laser frames: re-interpolate
            if "interp" in r:
                f0, f1, a = r["interp"]
                r["T"] = interp_pose(self.rec[f0]["T"], self.rec[f1]["T"], a)
        for name in ("T", "T_prev"):
            if getattr(self, name) is not None:
                setattr(self, name, C_last @ getattr(self, name))
        self.pend = {k: v[:0] for k, v in self.pend.items()}   # rays were in the old frame
        self.epoch += 1

    def maybe_optimize(self):
        import threading
        if self.opt_thread is not None and not self.opt_thread.is_alive():
            if self.opt_result is not None:
                self._apply(self.opt_result, self.opt_fids)
            self.opt_thread = self.opt_result = None
        if self.opt_thread is None and self.n_ok - self.last_opt_n >= OPT_EVERY and len(self.rec) > 20:
            self.last_opt_n = self.n_ok
            fs = sorted(f for f, r in self.rec.items() if r["obs"])
            fids = sorted(set(fs[::OPT_KF]) | {fs[0], fs[-1]})
            snap = self._snapshot(fids)
            self.opt_fids = fids

            def work():
                try:
                    self.opt_result = self._opt_core(*snap, max_nfev=OPT_NFEV, rounds=1)
                except Exception as e:                    # never take the scan down
                    self.opt_log.append(f"background optimisation failed: {e}")
            self.opt_thread = threading.Thread(target=work, daemon=True)
            self.opt_thread.start()

    def optimize_all(self, log=print, max_nfev=40):
        """Final cleanup over every tracked frame (end of a scan / end of the mapping phase)."""
        if self.opt_thread is not None:
            self.opt_thread.join()
            self.opt_thread = self.opt_result = None
        fids = sorted(f for f, r in self.rec.items() if r["obs"])
        if len(fids) < 3:
            return
        t0 = time.time()
        log(f"cleanup: {len(fids)} frames, {int(self.map.alive.sum())} dots")
        res = self._opt_core(*self._snapshot(fids), max_nfev=max_nfev, rounds=2, log=log)
        self._apply(res, fids)
        log(f"cleanup done in {time.time() - t0:.0f} s: {len(self.map.confirmed())} dots")

    def freeze(self, log=print):
        """End of the mapping phase: clean the map once, keep only trusted dots, never change it again."""
        self.optimize_all(log=log)
        for i in np.flatnonzero(self.map.alive):
            if i not in set(self.map.confirmed()):
                self.map.kill(i)
        self.frozen, self.mapping = True, False
        self.pend = {k: v[:0] for k, v in self.pend.items()}
        log(f"map frozen: {len(self.map.confirmed())} dots")

    def cloud_now(self):
        """All laser points placed with the current (corrected) poses."""
        parts = [r["L"] @ r["T"][:3, :3].T + r["T"][:3, 3] for r in self.rec.values() if r["L"] is not None]
        return np.concatenate(parts).astype(np.float32) if parts else np.zeros((0, 3), np.float32)

    def save(self, out, final=True):
        out = Path(out)
        out.mkdir(parents=True, exist_ok=True)
        if self.cloud:
            RS.write_ply(out / "cloud_tracker.ply", np.concatenate(self.cloud))   # as placed while scanning
        if final and self.online and not self.frozen:
            self.optimize_all()
        C = self.cloud_now()
        RS.write_ply(out / "cloud_raw.ply", C)
        n_raw = len(C)
        if len(C):                       # drop isolated points (stray matches, edge spray)
            cnt = cKDTree(C).query_ball_point(C, CLEAN_R, return_length=True)
            C = C[cnt >= CLEAN_K]
        RS.write_ply(out / "cloud.ply", C)
        np.save(out / "cloud.npy", C)
        conf = self.map.confirmed()
        RS.write_ply(out / "dots.ply", self.map.pos[conf].astype(np.float32))
        with open(out / "poses.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["frame", "ok", "dots3d", "matched", "rms_mm"] + [f"T{i}{j}" for i in range(4) for j in range(4)])
            w.writerows(self.poses)
        il = (f" (interleaved: {self.n_dotf} dot frames, {sum(1 for r in self.rec.values() if 'interp' in r)} "
              f"laser frames placed, {self.n_laser_dropped} dropped)") if self.interleave else ""
        txt = (f"frames {self.n_frames}{il}, tracked {self.n_ok} ({100 * self.n_ok / max(self.n_dotf, 1):.0f}%), "
               f"jumps rejected {self.n_jumps}, map dots confirmed {len(conf)} (alive {int(self.map.alive.sum())}), "
               f"cloud {len(C)} points ({n_raw} before outlier removal), surface thickness {thickness(C):.2f} mm, "
               f"laser points on a plane {self.kept[0]}/{self.kept[1]}")
        (out / "summary.txt").write_text(txt + "\n")
        if len(C):
            preview(C, self.map.pos[conf], out / "preview.png")
        return txt


def thickness(C, n=20000, k=30):
    """Ghosting measure: median spread of points across the local surface (mm). One clean surface ~ noise;
    a surface laid down twice a few mm apart is thick."""
    if len(C) < 1000:
        return float("nan")
    S = C[np.random.default_rng(0).choice(len(C), min(n, len(C)), replace=False)]
    _, j = cKDTree(C).query(S, k=k)
    Q = C[j] - C[j].mean(1, keepdims=True)
    ev = np.linalg.eigvalsh(np.einsum("nki,nkj->nij", Q, Q) / k)
    return float(np.median(np.sqrt(ev[:, 0])))


def preview(C, dots, path):
    """Front + top orthographic views of the cloud (colour = depth / height) with the dots."""
    def view(u, v, c, du, dv, lab, W=640, H=480):
        img = np.zeros((H, W, 3), np.uint8)
        lo, hi = np.percentile(u, [0.5, 99.5]); lo2, hi2 = np.percentile(v, [0.5, 99.5])
        s = min((W - 40) / max(hi - lo, 1), (H - 40) / max(hi2 - lo2, 1))
        cl = cv2.applyColorMap(np.uint8(np.clip((c - np.percentile(c, 2)) / (np.ptp(np.percentile(c, [2, 98])) + 1e-6)
                                                * 255, 0, 255))[:, None], cv2.COLORMAP_TURBO)[:, 0]
        x = (20 + (u - lo) * s).astype(int); y = (20 + (v - lo2) * s).astype(int)
        k = (x >= 0) & (x < W) & (y >= 0) & (y < H)
        img[y[k], x[k]] = cl[k]
        for a, b in zip(du, dv):
            px, py = 20 + (a - lo) * s, 20 + (b - lo2) * s
            if np.isfinite(px) and np.isfinite(py) and -50 < px < W + 50 and -50 < py < H + 50:
                cv2.circle(img, (int(px), int(py)), 4, (255, 255, 255), 1)
        cv2.putText(img, lab, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        return img
    if len(C) > 400000:
        C = C[np.random.default_rng(0).choice(len(C), 400000, replace=False)]
    cv2.imwrite(str(path), np.hstack([view(C[:, 0], C[:, 1], C[:, 2], dots[:, 0], dots[:, 1], "front (colour = depth)"),
                                      view(C[:, 0], C[:, 2], C[:, 1], dots[:, 0], dots[:, 2], "top (colour = height)")]))


# world for display: z-up (the viewer's convention). Our world = first rig frame: x right, y DOWN, z forward.
M_DISP = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]], float)


class Web:
    """Feeds scansim.live's browser viewer (same endpoints) from the real scanner."""

    def __init__(self, port=8765, voxel=2.0, dist_target=400.0, speed_ok=120.0):
        import threading
        from http.server import ThreadingHTTPServer
        from scansim.live import Coverage, make_handler
        self.Coverage = Coverage
        self.cov = Coverage(voxel)
        self.epoch = 0
        self.dots = np.zeros((0, 3), np.float32)
        self.bounds = ([-150, 250, -150], [150, 550, 150])      # replaced around the first dots
        self.status = dict(state="starting", frame=0, frames=0, tracking=False, lost_for=0, matches=0,
                           fps_in=0.0, fps_done=0.0, dropped=0, voxels=0, voxel_mm=voxel, pose=np.eye(4).tolist(),
                           ok_frac=0.0, bounds=self.bounds, dist_mm=None, dist_target=dist_target, speed_mm_s=0,
                           speed_ok=speed_ok, done_pct=0.0, epoch=0, corrections=0)
        self.t_rate, self.n_rate, self.lost_for, self.v_s, self.last = time.time(), 0, 0, 0.0, None
        srv = ThreadingHTTPServer(("0.0.0.0", port), make_handler(self))
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        try:
            from stereocal import lan_ip
            host = lan_ip()
        except Exception:
            host = "<this PC>"
        print(f"live 3D view: http://{host}:{port}", flush=True)

    def shapes_all(self):
        return []

    def shapes_json(self):
        return dict(ver=0, cyl=[], planes=0, tiles=0, secs=0)

    def rebuild(self, sc):
        """Map/poses were corrected: re-place every frame's laser points, swap in a fresh voxel set.
        Built in one go (vectorised) with the same counting as live: one "look" per frame per voxel."""
        from scansim.live import LEVELS
        disp = lambda P: P @ M_DISP[:3, :3].T
        cov = self.Coverage(self.cov.v)
        recs = [r for r in sc.rec.values() if r["L"] is not None]
        if recs:
            P = disp(np.concatenate([r["L"] @ r["T"][:3, :3].T + r["T"][:3, 3] for r in recs]))
            F = np.concatenate([np.full(len(r["L"]), i) for i, r in enumerate(recs)])
            key = np.floor(P / cov.v).astype(np.int64)
            k = (key[:, 0] * 73856093) ^ (key[:, 1] * 19349663) ^ (key[:, 2] * 83492791)
            kf = np.unique(np.c_[k, F], axis=0)                      # one look per frame
            _, looks = np.unique(kf[:, 0], return_counts=True)          # sorted by key, like uk2 below
            _, first_pt = np.unique(k, return_index=True)
            order = np.argsort(first_pt)                              # keep the scan order (first seen first)
            uk2, idx = np.unique(k, return_index=True)
            n = len(uk2)
            cov.buf = np.zeros((max(n, 1), 3), np.float32)
            cov.view = np.zeros((max(n, 1), 3), np.float32)
            cov.buf[:n] = ((key[idx] + 0.5) * cov.v)[order]
            looks = looks[order]
            cov.index = {int(kk): i for i, kk in enumerate(uk2[order])}
            cov.n = n
            cov.count = looks.tolist()
            lv = np.sum(looks[:, None] >= np.array(LEVELS)[None, :], 1)
            cov.level_log = [(i, int(l)) for i, l in enumerate(lv) if l >= 2]
            cov.n_good = int((lv >= 2).sum())
        self.cov = cov
        self.epoch = sc.epoch
        self.status.update(epoch=self.epoch, corrections=self.epoch)

    def update(self, sc, info, laser_world, fps_in=50.0, frames_total=None):
        disp = lambda P: P @ M_DISP[:3, :3].T
        st = self.status
        if sc.epoch != self.epoch:
            self.rebuild(sc)
        if sc.n_ok == 1 and info["ok"] and len(sc.map.n):            # frame the view around the first dots
            c = disp(sc.map.pos.mean(0, keepdims=True))[0]
            st["bounds"] = self.bounds = ((c - 200).tolist(), (c + 200).tolist())
        self.lost_for = 0 if info["ok"] else self.lost_for + 1
        if info["ok"] and sc.T is not None:
            T = M_DISP @ sc.T
            if laser_world is not None and len(laser_world):
                self.cov.add(disp(laser_world), T[:3, 3])
                st["dist_mm"] = int(np.median(np.linalg.norm(laser_world - sc.T[:3, 3], axis=1)))
            look = sc.T[:3, 3] + sc.T[:3, 2] * (st["dist_mm"] or 400)
            if self.last is not None:
                df = sc.n_frames - self.last[0]
                if 0 < df < fps_in:
                    v = np.linalg.norm(look - self.last[1]) * fps_in / df
                    self.v_s += min(1.0, df / (0.2 * fps_in)) * (v - self.v_s)
            self.last = (sc.n_frames, look)
            st["pose"] = T.tolist()
        self.n_rate += 1
        if time.time() - self.t_rate > 1:
            st["fps_done"] = round(self.n_rate / (time.time() - self.t_rate), 1)
            self.t_rate, self.n_rate = time.time(), 0
        conf = sc.map.confirmed()
        self.dots = disp(sc.map.pos[conf]).astype(np.float32)
        st.update(state="scanning", frame=sc.n_frames, frames=frames_total or sc.n_frames, tracking=bool(info["ok"]),
                  lost_for=self.lost_for, matches=int(info["match"]), fps_in=fps_in, voxels=self.cov.n,
                  ok_frac=round(sc.n_ok / max(sc.n_dotf, 1), 3), speed_mm_s=round(self.v_s),
                  done_pct=round(100 * self.cov.n_good / max(1, self.cov.n), 1))


def draw(ga, info, sc, rate_txt):
    v = cv2.cvtColor(cv2.resize(ga, (960, 600)), cv2.COLOR_GRAY2BGR)
    s = 960 / RS.W
    for i, (x, y) in enumerate(info["dots_a"]):
        col = (0, 255, 0) if i in info["ia"] else (0, 140, 255)
        cv2.circle(v, (int(x * s), int(y * s)), 8, col, 2)
    ok = info["ok"]
    lines = [(f"TRACKING  {info['match']} obs  fit {info['rms']:.2f} {info['how']}" if ok else
              f"LOST  ({info['n3d']} stereo dots, {info['match']} matched)", (0, 255, 0) if ok else (0, 0, 255)),
             (f"map {len(sc.map.confirmed())} dots ({len(sc.map.n)} cand)   cloud "
              f"{sum(len(c) for c in sc.cloud)} pts   +{info['laser']}/frame", (255, 255, 255)),
             (f"{rate_txt}   tracked {sc.n_ok}/{sc.n_frames}   q finish | space save | r reset", (0, 255, 255))]
    for i, (t, c) in enumerate(lines):
        cv2.putText(v, t, (12, 32 + 30 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.75, c, 2)
    return v


def live(a):
    ra = types.SimpleNamespace(exp=a.exp, rate=a.rate, pulse=0, gate="trigger", lasers="alt", serial=None,
                               no_nano=False, thresh=LASER_THRESH)
    cams, nano, trig = RS.open_rig(ra)
    if not nano or nano.simple or len(cams) < 2:
        sys.exit("needs both cameras + the Nano (firmware/trigger_nano)")
    nano.cmd("l1")
    RS.warm(cams)
    rc = Rect()
    sc = Scanner(rc)
    sc.online = not a.no_ba
    sc.interleave = not a.no_interleave
    nano.cmd(f"i{int(sc.interleave)}")
    if a.map_first:
        sc.mapping = True
        nano.cmd("m0")                   # phase 1: lasers off, LED rings flashing: dots only
        print("PHASE 1: map the dots - move around the object (lasers off), press m when the map is complete")
    web = Web(a.port) if a.web else None
    out = ROOT / "runs" / "real" / f"scan_{time.strftime('%Y%m%d_%H%M%S')}"
    rec = None
    if a.record:
        rec = RS.Recorder(out / "raw")
        rec.start()
        import json
        (out / "raw" / "meta.json").write_text(json.dumps(dict(interleave=sc.interleave, rate=a.rate, exp=a.exp)))
        for c in cams.values():
            c.rec = rec.q
    win = "dottrack  (q finish | space save | r reset)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    last, t_rate, n_rate, rate_txt = None, time.time(), 0, ""
    period = 1000 / a.rate
    while True:
        ia, ib = cams["A"].get(), cams["B"].get()
        if not ia or not ib or (ia[1], ib[1]) == last or abs(ia[0] - ib[0]) > period / 2:
            if cv2.waitKey(2) & 0xFF == ord("q"):
                break
            continue
        last = (ia[1], ib[1])
        ga = cv2.imdecode(np.frombuffer(ia[2], np.uint8), cv2.IMREAD_GRAYSCALE)
        gb = cv2.imdecode(np.frombuffer(ib[2], np.uint8), cv2.IMREAD_GRAYSCALE)
        info = sc.process(ga, gb)
        if web:
            web.update(sc, info, info.get("laser_w"), fps_in=a.rate)
        n_rate += 1
        if time.time() - t_rate > 1:
            rate_txt = f"processing {n_rate / (time.time() - t_rate):.0f} fps"
            t_rate, n_rate = time.time(), 0
        cv2.imshow(win, draw(ga, info, sc, rate_txt))
        k = cv2.waitKey(1) & 0xFF
        if k == ord("q") or cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
            break
        if k == ord(" "):
            print(sc.save(out / f"snap_{time.strftime('%H%M%S')}", final=False))
        if k == ord("r"):
            sc.reset()
            sc.online = not a.no_ba
            print("reset")
        if k == ord("m") and sc.mapping:
            sc.freeze()                  # clean + freeze the dot map, then scan against it
            nano.cmd("m2")
            print("PHASE 2: scanning against the fixed map (lasers on)")
    if rec:
        for c in cams.values():
            c.rec = None
        rec.q.put(None)
        rec.join()
    for c in cams.values():
        c.stop()
    nano.close()
    cv2.destroyAllWindows()
    print(sc.save(out), "->", out)
    if web:
        web.status["state"] = "done"


def offline(a):
    """Re-run on a recording: <dir>/A/*.jpg, <dir>/B/*.jpg + frames.csv (pairs by arrival time)."""
    d = Path(a.from_)
    rows = list(csv.reader(open(d / "frames.csv")))
    t = {"A": [], "B": []}
    for name, seq, ts, fn in rows:
        t[name].append((float(ts), fn))
    tb = np.array([x[0] for x in t["B"]])
    period = 1000 / a.rate
    pairs = []
    for ts, fn in t["A"]:
        j = int(np.argmin(np.abs(tb - ts)))
        if abs(tb[j] - ts) <= period / 2:
            pairs.append((fn, t["B"][j][1]))
    rc = Rect()
    web = Web(a.port) if a.web else None

    def run(sc, label):
        t0 = time.time()
        for fa, fb in pairs:
            info = sc.process(cv2.imread(str(d / "A" / fa), cv2.IMREAD_GRAYSCALE),
                              cv2.imread(str(d / "B" / fb), cv2.IMREAD_GRAYSCALE))
            if web:
                web.update(sc, info, info.get("laser_w"), fps_in=a.rate, frames_total=len(pairs))
            if sc.n_frames % 1000 == 0:
                print(f"  {label}: {sc.n_frames}/{len(pairs)} frames, tracked {sc.n_ok}, jumps {sc.n_jumps}, "
                      f"map {len(sc.map.confirmed())} dots, corrections {sc.epoch}, "
                      f"{sc.n_frames / (time.time() - t0):.0f} fps", flush=True)
        for m in sc.opt_log:
            print(" ", m)

    import json
    meta = json.loads((d / "meta.json").read_text()) if (d / "meta.json").exists() else {}
    il = a.interleave or meta.get("interleave", False)
    if il:
        print("interleaved recording: dot frames + laser frames")
    sc = Scanner(rc)
    sc.online = not a.no_ba
    sc.interleave = il
    if a.two_pass:
        sc.mapping = True                # pass 1: dots only
        run(sc, "pass 1 (map the dots)")
        sc.freeze()
        sc2 = Scanner(rc)
        sc2.map, sc2.frozen, sc2.online, sc2.interleave = sc.map, True, False, il
        run(sc2, "pass 2 (scan against the fixed map)")
        sc = sc2
    else:
        run(sc, "scan")
    tag = "2pass" if a.two_pass else ("noba" if a.no_ba else "ba")
    out = (d.parent / f"{d.name}_scan_{tag}") if d.name == "raw" else d / f"scan_{tag}"
    print(sc.save(out), "->", out)
    if web:
        web.update(sc, dict(ok=False, match=0), None)    # pick up the final cleanup
        web.status["state"] = "done"
        print("viewer stays up: Ctrl-C to quit", flush=True)
        try:
            while True:
                time.sleep(3600)
        except KeyboardInterrupt:
            pass


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--from", dest="from_", help="re-run on a recorded frame folder")
    ap.add_argument("--record", action="store_true", help="also save the raw frames")
    ap.add_argument("--rate", type=int, default=50)
    ap.add_argument("--exp", type=int, default=9, help="0.1 ms units; <= 9 at 50 Hz (laser gate ends ~10 ms)")
    ap.add_argument("--web", action="store_true", help="3D viewer in the browser on --port (phone / iPad)")
    ap.add_argument("--no-ba", action="store_true", help="no drift cleanup (as the first version: ghosting)")
    ap.add_argument("--no-interleave", action="store_true",
                    help="live: LEDs + lasers on every frame (old way). Default: LED frames and laser frames alternate")
    ap.add_argument("--interleave", action="store_true", help="--from: treat the recording as interleaved "
                                                              "(normally read from raw/meta.json)")
    ap.add_argument("--two-pass", action="store_true",
                    help="--from only: pass 1 maps the dots over the whole recording + cleanup + freeze, "
                         "pass 2 scans against that fixed map (what --map-first does live)")
    ap.add_argument("--map-first", action="store_true",
                    help="live: phase 1 = dots only (lasers off), wave around the object, press m -> map cleaned "
                         "+ frozen, lasers on, phase 2 = scan against the fixed map")
    ap.add_argument("--port", type=int, default=8765)
    a = ap.parse_args()
    offline(a) if a.from_ else live(a)


if __name__ == "__main__":
    main()
