"""Live scanning view: frames -> dots + laser points -> pose -> coverage map, streamed to a browser.

    ./sim live runs/pt_dense                 # replay a rendered run at real speed
    ./sim live runs/pt_dense --speed 0.5     # half speed (if this box can't keep up)
    open http://<this-box>:8765  (phone / iPad / laptop on the same network or Tailscale)

The browser shows the surface building up, coloured by how often it has been seen (red = once,
green = enough), the scanner, and a TRACKING LOST banner. Same shape as the real rig will be:
a computer next to the cameras does the per-frame work and sends only points, so Wi-Fi is enough.
Only live work here (dots, laser points, frame-to-frame tracking); the refine pass + meshing stay offline.

Endpoints: /  (viewer)   /status (json)   /shapes (json: cylinders + how far around each was seen)   /voxels?since=N (binary: new voxels)   /levels?since=N (binary)
"""
import argparse
import json
import mimetypes
import os
import struct
import threading
import time
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import multiprocessing as mp
import numpy as np

STATIC = Path(__file__).with_name("live_static")
LEVELS = (1, 3, 6, 12)            # seen this many times -> colour level 1..4


class Coverage:
    """Voxel hash: centre (first point's voxel) + hit count. Logs new voxels and level promotions so a
    browser can fetch just what changed since its last poll."""

    def __init__(self, voxel):
        self.v = voxel
        self.index = {}                       # int64 key -> voxel id
        self.buf = np.zeros((1 << 16, 3), np.float32)   # voxel centres by id (first n rows valid)
        self.view = np.zeros((1 << 16, 3), np.float32)  # unit direction voxel -> scanner when first seen (outside side)
        self.n = 0
        self.count = []
        self.level_log = []                   # (id, level) in order
        self.n_good = 0                       # voxels seen >= LEVELS[1] times ("done")
        self.lock = threading.Lock()

    def add(self, P, cam=None):
        if not len(P):
            return
        key = np.floor(P / self.v).astype(np.int64)
        k = (key[:, 0] * 73856093) ^ (key[:, 1] * 19349663) ^ (key[:, 2] * 83492791)
        uk, first, cnt = np.unique(k, return_index=True, return_counts=True)
        with self.lock:
            for kk, f, c in zip(uk.tolist(), first.tolist(), cnt.tolist()):
                i = self.index.get(kk)
                if i is None:
                    i = self.index[kk] = self.n
                    if i >= len(self.buf):
                        self.buf = np.concatenate([self.buf, np.zeros_like(self.buf)])
                        self.view = np.concatenate([self.view, np.zeros_like(self.view)])
                    self.buf[i] = (key[f] + 0.5) * self.v
                    if cam is not None:
                        d = cam - self.buf[i]
                        self.view[i] = d / (np.linalg.norm(d) + 1e-9)
                    self.n += 1
                    self.count.append(0)
                    old = 0
                else:
                    old = self.count[i]
                new = old + 1                  # one "look" per frame, however many points it had there
                self.count[i] = new
                lv_old = sum(old >= t for t in LEVELS)
                lv_new = sum(new >= t for t in LEVELS)
                if lv_new != lv_old:
                    self.level_log.append((i, lv_new))
                    if lv_new == 2:
                        self.n_good += 1

    def voxels_since(self, n):
        with self.lock:
            return self.buf[n:self.n].copy()

    def snapshot(self):
        with self.lock:
            return self.buf[:self.n].copy(), self.view[:self.n].copy()

    def levels_since(self, n):
        with self.lock:
            return np.array(self.level_log[n:], np.uint32).reshape(-1, 2)


# Pipe-hint filter, tuned on the LS3 replay against the true model: 201 hints, 1% fake (was 434 with 26% fake),
# keeps 61% of real pipes -- a missing hint costs nothing, a wrong one sends you chasing nothing.
PIPE_RMS = 0.6                    # mm; max fit rms (live map points sit on a voxel grid, so real pipes fit ~0.5)
PIPE_FILL = 0.6                   # min share of the claimed tube surface actually covered by points
MIN_PIPE_R = 1.5                  # mm; thinner "pipes" are edges/ridges (voxel ~1 mm)
MAX_PIPE_R = 30.0                 # mm; bigger "cylinders" on an engine are almost always curved castings
TILE = 120.0                      # mm; shapes are re-detected per tile when the tile has grown


def _tile_shapes(args):
    """One tile of the live map -> cylinders (CGAL RANSAC + the prims fits). Runs in a side process."""
    P, V, lo, hi, voxel = args
    import open3d as o3d
    from .prims import detect, classify
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P.astype(np.float64)))
    pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=max(4.0, 4 * voxel), max_nn=30))
    P, N = np.asarray(pc.points), np.asarray(pc.normals).copy()
    N[np.einsum("ij,ij->i", N, V) < 0] *= -1            # normals point to the side the scanner saw (outside)
    lab = detect(P, N, min_points=80, eps=max(0.6, 0.6 * voxel), cluster_eps=2.5 * voxel, log=lambda s: None)
    planes, cyls = classify(P, N, lab)
    out = []
    for c in cyls:
        mid = c["point"] + c["axis"] * c["length"] / 2
        # only this tile's own pieces, and only real pipes: small radius, tight fit, a believable arc. Curved
        # castings (intake runners, covers) also fit a big cylinder over a short arc -> those would be false hints.
        # fill: how densely the points cover the claimed tube surface (voxel grid -> ~1 point per voxel^2).
        # Fakes (a strip or scattered points that happen to fit a curve) are sparse: median 0.41 vs 0.76 real.
        fill = len(c["idx"]) / max(1e-6, np.radians(max(c["arc"], 1)) * c["radius"] * max(c["length"], voxel) / voxel ** 2)
        # pin/pipe vs hole/bore: on a pipe the outward normals point away from the axis, in a hole towards it.
        # 21 of 201 hints on the LS3 were holes (bolt holes, bores, fitting insides) before this check.
        rel = P[c["idx"]] - c["point"]
        rad = rel - np.outer(rel @ c["axis"], c["axis"])
        convex = float(np.mean(np.einsum("ij,ij->i", N[c["idx"]], rad) > 0))
        if (mid >= lo).all() and (mid < hi).all() and c["length"] > 3 * voxel:
            out.append(dict(a=c["axis"].round(4).tolist(), p=c["point"].round(2).tolist(), len=round(c["length"], 1),
                            r=round(c["radius"], 2), arc=round(c["arc"]), n=len(c["idx"]), rms=round(c["rms"], 3),
                            fill=round(fill, 2), convex=round(convex, 2),
                            pipe=bool(MIN_PIPE_R <= c["radius"] <= MAX_PIPE_R and convex >= 0.5 and c["rms"] <= PIPE_RMS and c["arc"] >= 45
                                      and fill >= PIPE_FILL)))
    return out, len(planes)


class Live:
    def __init__(self, run_dir, speed=1.0, voxel=None, workers=None, sets=(), jpeg=None):
        from .recon import _load_cfg, perturb_calib, Tracker
        from .geometry import Rig
        from .scene import Scene
        self.run_dir = Path(run_dir)
        sets = list(sets) + ([f"pipeline.jpeg_quality={jpeg}"] if jpeg else [])
        self.sets = sets
        cfg = _load_cfg(self.run_dir, sets)
        self.P = P = cfg["pipeline"]
        rig = perturb_calib(Rig.load(self.run_dir / "calib_true.json"), P, cfg["seed"])
        scene = Scene.load(self.run_dir)
        self.tracker = Tracker(rig, scene.dots.copy(), scene.dot_normals, P)
        gt = np.load(self.run_dir / "gt.npz")
        self.T_gt0 = gt["T_world_rig_cam0"][0]
        self.groups = [int(g) for g in gt["group"]]
        self.n = len(self.groups)
        self.cam_fps = float(cfg["camera"]["fps"])
        self.fps = self.cam_fps * speed
        cam = cfg["camera"]
        self.converge = float(cfg["rig"]["converge_mm"])
        mm_px = self.converge * cam["pixel_um"] / 1000 / cam["focal_mm"]
        # "good" sweep speed: the look-at point moves <= 6 px of the part per frame. Calibrated on sim paths that
        # scanned well (median 70 mm/s mini rig @120 fps, 175 mm/s standard rig @120 fps)
        self.speed_ok = 6 * mm_px * self.cam_fps
        self.cov = Coverage(voxel or round(max(0.25, 3 * mm_px), 2))
        self.workers = workers or max(1, (os.cpu_count() or 4) - 1)
        self.dots = scene.dots
        lo = np.asarray(scene.part.get_min_bound()); hi = np.asarray(scene.part.get_max_bound())
        self.bounds = (lo.tolist(), hi.tolist())
        self.status = dict(state="starting", frame=0, frames=self.n, tracking=False, lost_for=0,
                           matches=0, fps_in=0.0, fps_done=0.0, dropped=0, voxels=0, voxel_mm=self.cov.v,
                           pose=np.eye(4).tolist(), ok_frac=0.0, bounds=self.bounds,
                           dist_mm=None, dist_target=self.converge, speed_mm_s=0.0,
                           speed_ok=round(self.speed_ok), done_pct=0.0)
        self.stop = threading.Event()
        self.shapes = {}                  # tile -> (cylinders, n planes)
        self.shape_ver = 0
        self.shape_busy = 0.0

    def shape_loop(self, period=2.0, max_tiles=4):
        """Side thread: every `period` s re-detect shapes in the tiles that grew most since their last fit."""
        ex = ProcessPoolExecutor(1, mp_context=mp.get_context("spawn"))
        fitted = {}
        while not self.stop.is_set():
            time.sleep(period)
            X, VW = self.cov.snapshot()
            if len(X) < 500:
                continue
            ti = np.floor(X / TILE).astype(np.int64) + 512                  # tile index, packed into one int
            key = (ti[:, 0] << 20) | (ti[:, 1] << 10) | ti[:, 2]
            order = np.argsort(key, kind="stable")
            uk, start, cnt = np.unique(key[order], return_index=True, return_counts=True)
            slot = dict(zip(uk.tolist(), zip(start.tolist(), cnt.tolist())))
            grow = [(c - fitted.get(k, 0), k, c) for k, (_, c) in slot.items()
                    if c >= 400 and c - fitted.get(k, 0) >= max(300, 0.15 * fitted.get(k, 0))]
            grow.sort(reverse=True)
            t = time.time()
            jobs = []
            for _, k, c in grow[:max_tiles]:
                t3 = np.array([k >> 20, (k >> 10) & 1023, k & 1023]) - 512
                lo = t3 * TILE
                hi = lo + TILE
                near = [slot[kk] for d in np.ndindex(3, 3, 3)                       # this tile + neighbours, for a margin
                        if (kk := int(((t3[0] + d[0] - 1 + 512) << 20) | ((t3[1] + d[1] - 1 + 512) << 10) | (t3[2] + d[2] - 1 + 512))) in slot]
                sel = np.concatenate([order[s0:s0 + n0] for s0, n0 in near])
                sel = sel[((X[sel] >= lo - 8) & (X[sel] < hi + 8)).all(1)]
                jobs.append((k, c, ex.submit(_tile_shapes, (X[sel], VW[sel], lo, hi, self.cov.v))))
            for k, c, f in jobs:
                try:
                    self.shapes[k] = f.result()
                    fitted[k] = c
                except Exception as e:                 # a bad tile must not stop the live view
                    print("shape tile failed:", e, flush=True)
                    fitted[k] = c
            if jobs:
                self.shape_ver += 1
                self.shape_busy = time.time() - t
        ex.shutdown(cancel_futures=True)

    def shapes_all(self):
        return [x for c, _ in list(self.shapes.values()) for x in c]

    def shapes_json(self):
        cyl, npl = [], 0
        for c, n in list(self.shapes.values()):
            cyl += [x for x in c if x.get("pipe", True)]
            npl += n
        return dict(ver=self.shape_ver, cyl=cyl, planes=npl, tiles=len(self.shapes), secs=round(self.shape_busy, 1))

    def run(self):
        from .recon import _frame_init, _frame_work
        from .geometry import inv_T, xform
        P, tr = self.P, self.tracker
        ex = ProcessPoolExecutor(self.workers, mp_context=mp.get_context("spawn"), initializer=_frame_init,
                                 initargs=(str(self.run_dir), self.sets))
        list(ex.map(int, range(self.workers)))             # warm the pool before the clock starts
        q = deque()
        T_prev = T_prev2 = None
        lost_for = n_ok = n_done = dropped = 0
        t0 = time.time()
        k = 0
        rate = deque(maxlen=240)
        last = None                                     # (frame, look-at point on the surface) of the last good pose
        v_s, dist = 0.0, None
        self.status["state"] = "scanning"
        while not self.stop.is_set() and (k < self.n or q):
            # feed frames at camera rate; if the queue backs up, skip frames (a live view must stay live)
            due = int((time.time() - t0) * self.fps)
            while k < min(due + 1, self.n):
                if len(q) > 3 * self.workers:
                    dropped += 1
                else:
                    q.append((k, ex.submit(_frame_work, (k, self.groups[k]))))
                k += 1
            if not q or not q[0][1].done():
                time.sleep(0.002)
                continue
            kk, fut = q.popleft()
            _, (dots, Xs, sts, segs) = fut.result()
            if T_prev is None and n_done == 0 and P.get("init_from_gt", True):
                T_pred = self.T_gt0
            elif T_prev2 is not None:
                T_pred = T_prev @ (inv_T(T_prev2) @ T_prev)
            else:
                T_pred = T_prev
            if T_pred is not None:
                T, info = tr.solve(T_pred, dots)
            else:
                T, info = np.eye(4), dict(matches=0, ok=False)
            if not info["ok"] and (lost_for % 3 == 0 or T_pred is None):
                T_rel = tr.relocalize(dots)
                if T_rel is not None:
                    T2, info2 = tr.solve(T_rel, dots)
                    if info2["ok"]:
                        T, info = T2, info2
            lost_for = 0 if info["ok"] else lost_for + 1
            Xall = [X for X in Xs if len(X)]
            if Xall:                                    # working distance: median laser depth in the rig frame
                dist = float(np.median(np.concatenate(Xall)[:, 2]))
            if info["ok"]:
                # surface speed: how fast the spot the rig looks at (at the working distance) moves
                look = T[:3, 3] + T[:3, 2] * (dist or self.converge)
                if last is not None and 0 < kk - last[0] < self.cam_fps:
                    v = np.linalg.norm(look - last[1]) * self.cam_fps / (kk - last[0])
                    a = min(1.0, (kk - last[0]) / (0.2 * self.cam_fps))   # ~0.2 s smoothing
                    v_s += a * (v - v_s)
                last = (kk, look)
                T_prev2, T_prev = T_prev, T
                n_ok += 1
                pts = [xform(T, X) for X in Xs if len(X)]
                if pts:
                    self.cov.add(np.concatenate(pts), T[:3, 3])
            else:
                T_prev2 = None
            n_done += 1
            rate.append(time.time())
            fd = (len(rate) - 1) / max(rate[-1] - rate[0], 1e-6) if len(rate) > 1 else 0.0
            self.status.update(frame=kk, tracking=bool(info["ok"]), lost_for=lost_for, matches=int(info["matches"]),
                               fps_in=round(self.fps, 1), fps_done=round(fd, 1), dropped=dropped,
                               voxels=self.cov.n, pose=(T if info["ok"] else (T_prev if T_prev is not None else np.eye(4))).tolist(),
                               ok_frac=round(n_ok / n_done, 3), dist_mm=None if dist is None else round(dist),
                               speed_mm_s=round(v_s), done_pct=round(100 * self.cov.n_good / max(1, self.cov.n), 1))
        self.status["state"] = "done"
        ex.shutdown(cancel_futures=True)


def make_handler(live):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, body, ctype, code=200):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            u = urlparse(self.path)
            qs = parse_qs(u.query)
            since = int(qs.get("since", ["0"])[0])
            if u.path == "/status":
                return self._send(json.dumps(live.status).encode(), "application/json")
            if u.path == "/voxels":                 # [u32 count][count * 3 float32]
                v = live.cov.voxels_since(since)
                return self._send(struct.pack("<I", len(v)) + v.tobytes(), "application/octet-stream")
            if u.path == "/levels":                 # [u32 count][count * (u32 id, u32 level)]
                v = live.cov.levels_since(since)
                return self._send(struct.pack("<I", len(v)) + v.tobytes(), "application/octet-stream")
            if u.path == "/shapes_all":
                return self._send(json.dumps(live.shapes_all()).encode(), "application/json")
            if u.path == "/shapes":
                return self._send(json.dumps(live.shapes_json()).encode(), "application/json")
            if u.path == "/dots":
                return self._send(np.asarray(live.dots, np.float32).tobytes(), "application/octet-stream")
            name = "viewer.html" if u.path in ("/", "/index.html") else u.path.lstrip("/")
            f = (STATIC / name).resolve()
            if STATIC.resolve() not in f.parents or not f.is_file():
                return self._send(b"not found", "text/plain", 404)
            ctype = "text/javascript" if f.suffix == ".js" else (mimetypes.guess_type(f.name)[0] or "application/octet-stream")
            return self._send(f.read_bytes(), ctype)
    return H


def main(argv=None):
    ap = argparse.ArgumentParser(prog="sim live", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", help="a run folder that still has its frames/")
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed vs real time")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--voxel", type=float, help="coverage voxel, mm (default 3 px at working distance)")
    ap.add_argument("--workers", type=int)
    ap.add_argument("--jpeg", type=int, help="treat frames as MJPEG at this quality (e.g. 90)")
    ap.add_argument("--set", action="append", default=[], help="pipeline.* overrides")
    ap.add_argument("--no-shapes", action="store_true", help="skip live plane/cylinder detection")
    a = ap.parse_args(argv)
    if not (Path(a.run) / "frames").is_dir():
        raise SystemExit(f"{a.run} has no frames/ (it was run with --drop-frames); render one without it")
    live = Live(a.run, a.speed, a.voxel, a.workers, a.set, a.jpeg)
    srv = ThreadingHTTPServer((a.host, a.port), make_handler(live))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    if not a.no_shapes:
        threading.Thread(target=live.shape_loop, daemon=True).start()
    print(f"live view: http://localhost:{a.port}  ({live.n} frames @ {live.fps:g} fps, voxel {live.cov.v} mm, "
          f"{live.workers} workers)", flush=True)
    try:
        live.run()
        print(f"done: tracking {100 * live.status['ok_frac']:.1f}%, {live.status['dropped']} frames skipped, "
              f"{live.status['voxels']} voxels. Ctrl-C to stop serving.", flush=True)
        while True:
            time.sleep(3600)
    except KeyboardInterrupt:
        live.stop.set()


if __name__ == "__main__":
    main()
