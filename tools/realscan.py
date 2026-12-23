#!/usr/bin/env python3
"""Real-rig capture: Nano trigger + both cameras -> synced frames -> laser lines -> stereo 3D points.

    ./.venv/bin/python tools/realscan.py                 live window (both cams if present)
    ./.venv/bin/python tools/realscan.py --check 5       headless: sync / trigger / laser-gating report
    ./.venv/bin/python tools/realscan.py --record        also save every raw MJPEG frame to runs/real/<time>/
    ./.venv/bin/python tools/realscan.py --focus         focus helper: live sharpness bar per camera
    ./.venv/bin/python tools/realscan.py --hwtest        headless hardware check (each laser / LED ring alone)
    ./.venv/bin/python tools/realscan.py --debug         hardware check + slow (4 Hz) live view of what each frame got

Hardware: firmware/trigger_nano (Timer1 FSIN on D9/D10, laser FETs A0/A2, LED-ring FET A4, gated by the trigger).
Cameras run in FSIN trigger mode (focus_automatic_continuous=1 on this firmware) with manual exposure.
GOTCHA: opening a V4L2 stream resets exposure, so every control is set AFTER the stream is running.
No tracking yet: points are in camera-A rectified coordinates (mm). Dots need the ring lights.

Keys (live): q quit | space save points+images | r record on/off | l laser mode (alt/both/off)
             [ ] exposure -/+ | t trigger on/off (free-run fallback)
"""
import argparse, glob, os, queue, subprocess, sys, threading, time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
BYPATH = "/dev/v4l/by-path/pci-0000:02:00.0-usb-0:{port}:1.0-video-index0"
PORTS = {"A": 3, "B": 7}
CALIB = ROOT / "config" / "calib" / "stereo_latest.yaml"
W, H = 1280, 800
WARMUP = 40                # MJPEG rate control ramps q55 -> q90 over the first ~40 frames
LASER_MODES = {"off": 0, "both": 1, "alt": 2}


# ---------------------------------------------------------------- Nano
class Nano:
    def __init__(self, port=None):
        import serial
        port = port or (sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*")) or [None])[0]
        if port is None:
            raise RuntimeError("no Nano serial port (/dev/ttyUSB* or /dev/ttyACM*)")
        if not os.access(port, os.R_OK | os.W_OK):
            raise RuntimeError(f"no permission on {port}: sudo chmod 666 {port}  (permanent: usermod -aG dialout $USER)")
        self.port = port
        self.s = serial.Serial(port, 115200, timeout=0.5)
        time.sleep(2.0)                      # opening the port resets the Nano (bootloader)
        self.banner = self.s.read_all().decode(errors="replace").strip()

    def cmd(self, c):
        self.s.reset_input_buffer()
        self.s.write((c + "\n").encode())
        return self.s.readline().decode(errors="replace").strip()

    def frames(self):
        st = self.cmd("?")
        try:
            return int(st.rsplit("frames", 1)[1]), st
        except (IndexError, ValueError):
            return None, st

    def close(self):
        try:
            if not getattr(self, "simple", True):
                self.cmd("s")
            self.s.close()
        except Exception:
            pass


# ---------------------------------------------------------------- cameras
def v4l(dev, **ctrls):
    args = ["v4l2-ctl", "-d", dev]
    for k, v in ctrls.items():
        args += ["-c", f"{k}={v}"]
    return subprocess.run(args, capture_output=True, text=True).stderr.strip()


class Cam(threading.Thread):
    """Reads raw MJPEG buffers (no decode in the reader), keeps the newest + optional record queue."""

    def __init__(self, name, exp_units):
        super().__init__(daemon=True)
        self.name, self.dev = name, os.path.realpath(BYPATH.format(port=PORTS[name]))
        self.cap = cv2.VideoCapture(self.dev, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError(f"can't open camera {name} ({self.dev}); is another tool using it?")
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, W)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H)
        self.cap.set(cv2.CAP_PROP_FPS, 120)
        self.cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)          # hand us the JPEG bytes
        self.cap.set(cv2.CAP_PROP_READ_TIMEOUT_MSEC, 300)
        v4l(self.dev, focus_automatic_continuous=0)        # free-run to get the stream going
        for _ in range(5):
            self.cap.read()
        self.exp = exp_units
        self.apply_controls()
        self.lock = threading.Lock()
        self.latest = None                                 # (ts_ms, seq, jpeg bytes)
        self.seq = 0
        self.times = []                                    # buffer timestamps (ms) for rate/sync stats
        self.rec = None                                    # queue for the recorder
        self.run_ = True

    def apply_controls(self):
        v4l(self.dev, auto_exposure=1, exposure_dynamic_framerate=0, exposure_time_absolute=self.exp,
            gain=0, sharpness=0, white_balance_automatic=0, backlight_compensation=0, power_line_frequency=0)

    def trigger(self, on):
        for _ in range(5):                     # read back: right after another process closes the camera
            # the set can silently not take, and after a USB re-enumeration the driver reports the cached value
            # while the camera free-runs -> always write the opposite first so the camera sees a real change
            v4l(self.dev, focus_automatic_continuous=int(not on))
            time.sleep(0.05)
            v4l(self.dev, focus_automatic_continuous=int(on))
            r = subprocess.run(["v4l2-ctl", "-d", self.dev, "-C", "focus_automatic_continuous"],
                               capture_output=True, text=True).stdout
            if r.strip().endswith(str(int(on))):
                return True
            time.sleep(0.2)
        print(f"camera {self.name}: trigger mode {'on' if on else 'off'} did NOT stick ({r.strip()!r})")
        return False

    def run(self):
        while self.run_:
            ok, buf = self.cap.read()
            if not ok or buf is None:
                continue
            # host receive time: V4L2 buffer timestamps here move in 4 ms steps (jiffies), too coarse for sync
            ts = time.monotonic() * 1000
            self.seq += 1
            item = (ts, self.seq, buf.tobytes())
            with self.lock:
                self.latest = item
                self.times.append(ts)
                if len(self.times) > 4000:
                    del self.times[:2000]
            if self.rec is not None:
                self.rec.put((self.name,) + item)

    def get(self):
        with self.lock:
            return self.latest

    def stop(self):
        self.run_ = False
        self.join(1)
        self.cap.release()


class Recorder(threading.Thread):
    def __init__(self, out):
        super().__init__(daemon=True)
        self.out, self.q = Path(out), queue.Queue(maxsize=4000)
        for n in "AB":
            (self.out / n).mkdir(parents=True, exist_ok=True)
        self.idx = open(self.out / "frames.csv", "a")
        self.n = 0

    def run(self):
        while True:
            it = self.q.get()
            if it is None:
                break
            name, ts, seq, b = it
            fn = f"{seq:07d}.jpg"
            (self.out / name / fn).write_bytes(b)
            self.idx.write(f"{name},{seq},{ts:.3f},{fn}\n")
            self.n += 1
        self.idx.close()


# ---------------------------------------------------------------- stereo + laser
class Stereo:
    def __init__(self, path=CALIB):
        fs = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
        g = lambda k: fs.getNode(k).mat()
        KA, DA, KB, DB, R, T = (g(k) for k in "K_A D_A K_B D_B R T".split())
        R1, R2, P1, P2, self.Q, _, _ = cv2.stereoRectify(KA, DA, KB, DB, (W, H), R, T, alpha=0)
        self.mA = cv2.initUndistortRectifyMap(KA, DA, R1, P1, (W, H), cv2.CV_16SC2)
        self.mB = cv2.initUndistortRectifyMap(KB, DB, R2, P2, (W, H), cv2.CV_16SC2)
        self.f, self.base = P1[0, 0], abs(P2[0, 3] / P2[0, 0])
        self.sign = np.sign(P2[0, 3]) * -1                 # disparity sign that gives positive depth

    def rect(self, img, cam):
        m = self.mA if cam == "A" else self.mB
        return cv2.remap(img, m[0], m[1], cv2.INTER_LINEAR)


def laser_peaks(img, thresh, min_sep=12):
    """Per-row sub-pixel laser centres on a short-exposure (laser-only) image -> (N,2) [x, y]."""
    I = cv2.GaussianBlur(img, (5, 1), 0).astype(np.float32)
    mx = cv2.dilate(I, np.ones((1, 9), np.uint8))
    ys, xs = np.nonzero((I >= mx) & (I >= thresh))
    keep = (xs >= 2) & (xs < img.shape[1] - 2)
    ys, xs = ys[keep], xs[keep]
    if len(xs) == 0:
        return np.zeros((0, 2), np.float32)
    win = np.stack([I[ys, xs + d] for d in (-2, -1, 0, 1, 2)], 1)
    win = np.clip(win - win.min(1, keepdims=True), 0, None)
    sub = (win * np.arange(-2, 3)).sum(1) / np.maximum(win.sum(1), 1e-6)
    pts = np.stack([xs + sub, ys], 1).astype(np.float32)
    # a shallow line spans several px of one row and can give 2 maxima there: keep the brightest within min_sep
    val = I[ys, xs]
    o = np.lexsort((pts[:, 0], pts[:, 1]))
    pts, val = pts[o], val[o]
    keep = np.ones(len(pts), bool)
    close = (np.diff(pts[:, 1]) == 0) & (np.diff(pts[:, 0]) < min_sep)
    for i in np.nonzero(close)[0]:             # few; pairwise along the sorted row
        j = i + 1
        if val[j] > val[i]:
            keep[i] = False
        else:
            keep[j] = False
            val[j] = val[i]; pts[j] = pts[i]       # carry the winner forward for a 3-way cluster
    return pts[keep]


def match_rows(pa, pb, st, zmin=150, zmax=1000):
    """Rows with the same number of peaks in both rectified images -> pair them in order."""
    dmin, dmax = st.f * st.base / zmax, st.f * st.base / zmin
    out = []
    ca = np.bincount(pa[:, 1].astype(int), minlength=H) if len(pa) else np.zeros(H, int)
    cb = np.bincount(pb[:, 1].astype(int), minlength=H) if len(pb) else np.zeros(H, int)
    rows = np.nonzero((ca == cb) & (ca > 0) & (ca <= 4))[0]
    if len(rows) == 0:
        return np.zeros((0, 3), np.float32)
    pa = pa[np.lexsort((pa[:, 0], pa[:, 1]))]
    pb = pb[np.lexsort((pb[:, 0], pb[:, 1]))]
    sa = np.searchsorted(pa[:, 1], rows)
    sb = np.searchsorted(pb[:, 1], rows)
    for r, ia, ib in zip(rows, sa, sb):
        n = ca[r]
        xa, xb = pa[ia:ia + n, 0], pb[ib:ib + n, 0]
        d = (xa - xb) * st.sign
        ok = (d > dmin) & (d < dmax)
        for x, dd in zip(xa[ok], (xa - xb)[ok]):
            out.append((x, r, dd))
    return np.array(out, np.float32).reshape(-1, 3)


def triangulate(m, st):
    if len(m) == 0:
        return np.zeros((0, 3), np.float32)
    X = cv2.perspectiveTransform(m[None], st.Q)[0]
    X *= np.sign(np.median(X[:, 2])) if len(X) else 1
    return X[np.isfinite(X).all(1)]


def write_ply(path, X):
    with open(path, "wb") as f:
        f.write(f"ply\nformat binary_little_endian 1.0\nelement vertex {len(X)}\n"
                "property float x\nproperty float y\nproperty float z\nend_header\n".encode())
        f.write(np.asarray(X, "<f4").tobytes())


def pair_up(ta, tb, period_ms):
    """Nearest-timestamp pairing of two sorted timestamp lists -> list of offsets (ms) for matched pairs."""
    ta, tb = np.asarray(ta), np.asarray(tb)
    if len(ta) == 0 or len(tb) == 0:
        return np.zeros(0)
    j = np.clip(np.searchsorted(tb, ta), 1, len(tb) - 1)
    near = np.where(np.abs(tb[j - 1] - ta) < np.abs(tb[j] - ta), j - 1, j)
    off = tb[near] - ta
    return off[np.abs(off) < period_ms / 2]


# ---------------------------------------------------------------- main
def open_rig(a):
    cams = {}
    for n in "AB":
        if not os.path.exists(BYPATH.format(port=PORTS[n])):
            print(f"camera {n}: not plugged in (usb port {PORTS[n]})")
            continue
        try:
            cams[n] = Cam(n, a.exp)
            print(f"camera {n}: {cams[n].dev}")
        except RuntimeError as e:
            print(e)
    if not cams:
        sys.exit("no cameras")
    nano = None
    if not a.no_nano:
        try:
            nano = Nano(a.serial)
            print(f"Nano on {nano.port}: {nano.banner or '(no banner)'}")
            if "scanner sync" in nano.banner:          # firmware/trigger_nano: full control
                nano.simple = False
                nano.cmd("s")
                nano.cmd(f"r{a.rate}")
                nano.cmd(f"w{a.pulse}")
                nano.cmd(f"x{0 if a.gate == 'strobe' else 1}")
                print(nano.cmd(f"m{LASER_MODES[a.lasers]}"))
            else:                                      # older fixed-rate sketch: triggers on its own
                import re
                nano.simple = True
                m = re.search(r"(\d+)\s*Hz", nano.banner)
                a.rate = int(m.group(1)) if m else a.rate
                print(f"  older firmware: fixed {a.rate} Hz trigger, no laser control "
                      f"(flash firmware/trigger_nano for 120 Hz + laser gating)")
        except Exception as e:
            print(f"Nano: {e}\n-> free-running, lasers as wired")
            nano = None
    trig = nano is not None
    for c in cams.values():
        c.trigger(trig)
        c.start()
    if nano and not nano.simple:
        nano.cmd("g")
    return cams, nano, trig


def warm(cams):
    t0 = time.time()
    while time.time() - t0 < 3 and min(c.seq for c in cams.values()) < WARMUP:
        time.sleep(0.02)


def check(a):
    cams, nano, trig = open_rig(a)
    warm(cams)
    if min(c.seq for c in cams.values()) == 0:
        print("NO FRAMES in trigger mode: is the Nano's D9 wired to FSIN+ (and GND to FSIN-)?")
    for c in cams.values():
        with c.lock:
            c.times.clear()
    n0 = nano.frames()[0] if nano and not nano.simple else None
    s0 = {k: c.seq for k, c in cams.items()}
    # sample decoded frames for laser content while running
    samples = {k: [] for k in cams}
    t_end = time.time() + a.check
    last = {k: 0 for k in cams}
    while time.time() < t_end:
        for k, c in cams.items():
            it = c.get()
            if it and it[1] != last[k]:
                last[k] = it[1]
                g = cv2.imdecode(np.frombuffer(it[2], np.uint8), cv2.IMREAD_GRAYSCALE)
                p = laser_peaks(g, a.thresh)
                slope = np.nan
                if len(p) > 50:
                    vx, vy = cv2.fitLine(p, cv2.DIST_HUBER, 0, 0.01, 0.01)[:2].ravel()
                    slope = np.degrees(np.arctan2(vy, vx)) % 180
                samples[k].append((it[1], len(p), float(g.mean()), slope))
        time.sleep(0.003)
    n1 = nano.frames()[0] if nano and not nano.simple else None
    period = 1000 / a.rate
    print(f"\n== {a.check:.0f} s, {'TRIGGERED by Nano @ %d Hz' % a.rate if trig else 'FREE-RUN'}, "
          f"exposure {a.exp / 10:.1f} ms, lasers {a.lasers if nano and not nano.simple else 'as wired'}")
    if n0 is not None and n1 is not None:
        print(f"Nano strobe edges counted: {n1 - n0}  (expected ~{a.rate * a.check:.0f})")
    for k, c in cams.items():
        ts = np.array(c.times)
        dt = np.diff(ts) if len(ts) > 1 else np.zeros(1)
        print(f"cam {k}: {c.seq - s0[k]} frames = {(c.seq - s0[k]) / a.check:.1f} fps; "
              f"interval median {np.median(dt):.2f} ms, p99 {np.percentile(dt, 99):.2f}, "
              f"gaps >1.5 periods: {(dt > 1.5 * period).sum()}")
        sm = np.array([(s[1], s[2]) for s in samples[k]]) if samples[k] else np.zeros((1, 2))
        print(f"       laser peaks/frame median {np.median(sm[:, 0]):.0f}, image mean {np.median(sm[:, 1]):.1f}"
              f" (sampled {len(samples[k])} frames)")
        if nano and not nano.simple and a.lasers == "alt" and len(samples[k]) > 10:
            sl = [(s[0] % 2, s[3]) for s in samples[k] if np.isfinite(s[3])]
            ev = [s for p, s in sl if p == 0]
            od = [s for p, s in sl if p == 1]
            if ev and od:
                print(f"       alternate check: even frames line angle {np.median(ev):.0f} deg, "
                      f"odd {np.median(od):.0f} deg (should differ: one laser each)")
    if len(cams) == 2:
        off = pair_up(sorted(cams["A"].times), sorted(cams["B"].times), period)
        if len(off):
            print(f"A/B pairing: {len(off)} pairs, B-A offset median {np.median(off):+.2f} ms, "
                  f"spread (p5..p95) {np.percentile(off, 5):+.2f}..{np.percentile(off, 95):+.2f} ms "
                  f"{(near := np.mean(np.abs(off - np.median(off)) < 1.0)) * 100:.0f}% within 1 ms of median "
                  + ("(synced)" if near > 0.8 else
                     "(arrival jitter only: triggered, equal frame counts -> exposures are synced)"
                     if trig and abs(cams["A"].seq - cams["B"].seq) <= 2 else "(NOT synced)"))
    for c in cams.values():
        c.stop()
    if nano:
        nano.close()


def live(a):
    cams, nano, trig = open_rig(a)
    st = Stereo() if len(cams) == 2 else None
    rec, rec_dir = None, None
    period = 1000 / a.rate
    mode_cycle = ["alt", "both", "off"]
    lm = a.lasers
    cv2.namedWindow("realscan", cv2.WINDOW_NORMAL)
    last_pair, fps_t, nproc, fps = None, time.time(), 0, 0.0
    X = np.zeros((0, 3), np.float32)

    def start_rec():
        d = ROOT / "runs" / "real" / time.strftime("%Y%m%d_%H%M%S")
        r = Recorder(d)
        r.start()
        for c in cams.values():
            c.rec = r.q
        return r, d

    if a.record:
        rec, rec_dir = start_rec()
    while True:
        its = {k: c.get() for k, c in cams.items()}
        if any(v is None for v in its.values()):
            if cv2.waitKey(30) & 0xFF == ord("q"):
                break
            continue
        key_ts = tuple(v[1] for v in its.values())
        imgs, peaks = {}, {}
        sync_off = None
        if key_ts != last_pair:
            last_pair = key_ts
            for k, it in its.items():
                g = cv2.imdecode(np.frombuffer(it[2], np.uint8), cv2.IMREAD_GRAYSCALE)
                imgs[k] = st.rect(g, k) if st else g
                peaks[k] = laser_peaks(imgs[k], a.thresh)
            if st:
                sync_off = its["B"][0] - its["A"][0]
                M = match_rows(peaks["A"], peaks["B"], st) if abs(sync_off) < period / 2 \
                    else np.zeros((0, 3), np.float32)
                X = triangulate(M, st)
            nproc += 1
            # ---- draw
            tiles = []
            for k in sorted(imgs):
                v = cv2.cvtColor(imgs[k], cv2.COLOR_GRAY2BGR)
                for x, y in peaks[k][::2]:
                    v[int(y), min(int(x), W - 1)] = (0, 255, 0)
                if k == "A" and len(X):
                    z = X[:, 2]
                    lo, hi = np.percentile(z, [2, 98])
                    col = cv2.applyColorMap(np.uint8(np.clip((z - lo) / max(hi - lo, 1) * 255, 0, 255))[:, None],
                                            cv2.COLORMAP_TURBO)[:, 0]
                    for (x, y, _), c in zip(M, col):
                        cv2.circle(v, (int(x), int(y)), 2, tuple(int(q) for q in c), -1)
                cv2.putText(v, k, (12, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 200, 255), 2)
                tiles.append(v)
            view = np.hstack(tiles)
            if time.time() - fps_t > 1:
                fps, nproc, fps_t = nproc / (time.time() - fps_t), 0, time.time()
            rates = []
            for k, c in cams.items():
                with c.lock:
                    t = c.times[-60:]
                rates.append(f"{k} {1000 / np.median(np.diff(t)):.0f}fps" if len(t) > 2 else f"{k} -")
            lines = [f"{'TRIG %dHz' % a.rate if trig else 'FREE-RUN'}  {'  '.join(rates)}  view {fps:.0f}fps  "
                     f"exp {cams[next(iter(cams))].exp / 10:.1f}ms  lasers {lm if nano and not nano.simple else 'wired'}",
                     f"peaks " + " ".join(f"{k}:{len(p)}" for k, p in peaks.items())
                     + (f"   B-A {sync_off:+.2f}ms" if sync_off is not None else "")
                     + (f"   3D pts {len(X)}  depth {np.median(X[:, 2]):.0f}mm "
                        f"({X[:, 2].min():.0f}..{X[:, 2].max():.0f})" if len(X) else ("   3D: need both cams" if not st else "   3D: no matches"))]
            if rec:
                lines.append(f"REC {rec_dir.name}  {rec.n} frames  queue {rec.q.qsize()}")
            for i, s in enumerate(lines):
                cv2.putText(view, s, (12, H - 20 - 34 * (len(lines) - 1 - i)), cv2.FONT_HERSHEY_SIMPLEX, 0.9,
                            (0, 0, 255) if s.startswith("REC") else (255, 255, 255), 2)
            cv2.imshow("realscan", view)
        k = cv2.waitKey(1) & 0xFF
        if k == ord("q") or cv2.getWindowProperty("realscan", cv2.WND_PROP_VISIBLE) < 1:
            break
        if k == ord(" "):
            d = ROOT / "runs" / "real" / "snaps"
            d.mkdir(parents=True, exist_ok=True)
            stamp = time.strftime("%Y%m%d_%H%M%S")
            for kk, it in its.items():
                (d / f"{stamp}_{kk}.jpg").write_bytes(it[2])
            if len(X):
                write_ply(d / f"{stamp}.ply", X)
            print(f"saved {d}/{stamp}_* ({len(X)} points)")
        if k == ord("r"):
            if rec:
                for c in cams.values():
                    c.rec = None
                rec.q.put(None)
                rec.join()
                print(f"recorded {rec.n} frames -> {rec_dir}")
                rec = None
            else:
                rec, rec_dir = start_rec()
        if k == ord("l") and nano and not nano.simple:
            lm = mode_cycle[(mode_cycle.index(lm) + 1) % 3]
            nano.cmd(f"m{LASER_MODES[lm]}")
        if k in (ord("["), ord("]")):
            for c in cams.values():
                c.exp = int(np.clip(c.exp + (-1 if k == ord("[") else 1) * max(1, c.exp // 5), 1, 80))
                c.apply_controls()
        if k == ord("t") and nano:
            trig = not trig
            for c in cams.values():
                c.trigger(trig)
    if rec:
        for c in cams.values():
            c.rec = None
        rec.q.put(None)
        rec.join()
        print(f"recorded {rec.n} frames -> {rec_dir}")
    for c in cams.values():
        c.stop()
    if nano:
        nano.close()
    cv2.destroyAllWindows()


# ---------------------------------------------------------------- focus / hardware check / debug
def decode(it):
    return cv2.imdecode(np.frombuffer(it[2], np.uint8), cv2.IMREAD_GRAYSCALE)


def sharpness(g, cx, cy, half=110):
    """Variance of the Laplacian in a square around (cx, cy): higher = sharper (only compare on one scene)."""
    x0, y0 = int(np.clip(cx - half, 0, W - 2 * half)), int(np.clip(cy - half, 0, H - 2 * half))
    roi = g[y0:y0 + 2 * half, x0:x0 + 2 * half]
    return float(cv2.Laplacian(roi, cv2.CV_32F, ksize=3).var()), (x0, y0, 2 * half)


def focus(a):
    """Free-running cameras, lasers off, LEDs steady on: live sharpness per camera with best-so-far hold."""
    cams, nano, _ = open_rig(a)
    for c in cams.values():
        c.trigger(False)                     # free-run: smooth live view, no Nano timing involved
    led_on = True
    if nano and not nano.simple:
        nano.cmd("s"); nano.cmd("m0"); nano.cmd("l2")
    roi = {k: (W // 2, H // 2) for k in cams}
    ema, best, last = {k: None for k in cams}, {k: 0.0 for k in cams}, {k: 0 for k in cams}
    tile_w = 640                              # downscaled full view; the ROI is shown 1:1 next to it

    def on_mouse(ev, x, y, flags, _):
        if ev == cv2.EVENT_LBUTTONDOWN:
            ks = sorted(cams)
            row = min(y // 400, len(ks) - 1)
            if x < tile_w:
                k = ks[row]
                roi[k] = (int(x * W / tile_w), int((y - row * 400) * H / 400))
                best[k], ema[k] = 0.0, None

    cv2.namedWindow("focus", cv2.WINDOW_NORMAL)
    cv2.setMouseCallback("focus", on_mouse)
    rows = {}
    while True:
        for k, c in cams.items():
            it = c.get()
            if not it or it[1] == last[k]:
                continue
            last[k] = it[1]
            g = decode(it)
            sc, (x0, y0, sz) = sharpness(g, *roi[k])
            ema[k] = sc if ema[k] is None else 0.7 * ema[k] + 0.3 * sc
            best[k] = max(best[k], ema[k])
            v = cv2.cvtColor(cv2.resize(g, (tile_w, 400)), cv2.COLOR_GRAY2BGR)
            f = tile_w / W
            cv2.rectangle(v, (int(x0 * f), int(y0 * f)), (int((x0 + sz) * f), int((y0 + sz) * f)), (0, 200, 255), 2)
            crop = cv2.cvtColor(cv2.resize(g[y0:y0 + sz, x0:x0 + sz], (400, 400), interpolation=cv2.INTER_NEAREST),
                                cv2.COLOR_GRAY2BGR)
            pct = ema[k] / best[k] if best[k] > 0 else 0
            col = (0, 255, 0) if pct > 0.97 else (0, 200, 255) if pct > 0.85 else (0, 0, 255)
            cv2.rectangle(v, (10, 360), (10 + int((tile_w - 20) * pct), 390), col, -1)
            cv2.rectangle(v, (10, 360), (tile_w - 10, 390), (255, 255, 255), 1)
            cv2.putText(v, f"{k}  sharp {ema[k]:7.1f}  best {best[k]:7.1f}  ({pct * 100:3.0f}%)", (12, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2)
            cv2.putText(v, f"exp {c.exp / 10:.1f}ms  mean {g.mean():.0f}  max {g.max()}", (12, 75),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            rows[k] = np.hstack([v, crop])
        if len(rows) == len(cams):
            view = np.vstack([rows[k] for k in sorted(rows)])
            band = np.zeros((34, view.shape[1], 3), np.uint8)
            cv2.putText(band, "turn the lens to max the bar (peak = 100%) | click: move box | b reset best | "
                        "[ ] exposure | l LEDs | q quit", (12, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1)
            view = np.vstack([view, band])
            cv2.imshow("focus", view)
        key = cv2.waitKey(5) & 0xFF
        if key == ord("q") or cv2.getWindowProperty("focus", cv2.WND_PROP_VISIBLE) < 1:
            break
        if key == ord("b"):
            for k in cams:
                best[k], ema[k] = 0.0, None
        if key in (ord("["), ord("]")):
            for c in cams.values():
                c.exp = int(np.clip(c.exp + (-1 if key == ord("[") else 1) * max(1, c.exp // 5), 1, 300))
                c.apply_controls()
            for k in cams:
                best[k], ema[k] = 0.0, None
        if key == ord("l") and nano and not nano.simple:
            led_on = not led_on
            nano.cmd("l2" if led_on else "l0")
    for k in sorted(best):
        print(f"cam {k}: best sharpness {best[k]:.1f} (box at {roi[k]})")
    for c in cams.values():
        c.stop()
    if nano:
        nano.cmd("l1")
        nano.close()
    cv2.destroyAllWindows()


def nano_trigs(nano):
    st = nano.cmd("?")
    try:
        return int(st.split("trigs", 1)[1].split(",")[0])
    except (IndexError, ValueError):
        return None


def grab(cams, n, timeout=3.0):
    """n NEW decoded frames per camera (frames already in the pipeline are skipped by the caller's settle wait)."""
    out = {k: [] for k in cams}
    last = {k: c.seq for k, c in cams.items()}
    t_end = time.time() + timeout
    while time.time() < t_end and min(len(v) for v in out.values()) < n:
        for k, c in cams.items():
            it = c.get()
            if it and it[1] > last[k] and len(out[k]) < n:
                last[k] = it[1]
                out[k].append(decode(it))
        time.sleep(0.002)
    return out


def line_of(d, thresh, min_peaks=80):
    """Laser line on a difference image -> (n peaks, angle deg 0..180 or nan, peaks)."""
    p = laser_peaks(d, thresh)
    ang = np.nan
    if len(p) >= min_peaks:
        vx, vy = cv2.fitLine(p, cv2.DIST_HUBER, 0, 0.01, 0.01)[:2].ravel()
        ang = float(np.degrees(np.arctan2(vy, vx)) % 180)
    return len(p), ang, p


def angdiff(a, b):
    d = abs(a - b) % 180
    return min(d, 180 - d)


def hwtest(cams, nano, a, quiet=False):
    """Switch every channel on alone, look for it in both cameras -> PASS/FAIL table + reference levels."""
    say = (lambda *x: None) if quiet else print
    if not nano or nano.simple:
        say("hardware check needs the Nano with firmware/trigger_nano")
        return None
    nano.cmd(f"r{a.rate}")
    steps = [("off", "m0", "l0"), ("laserA", "m3", "l0"), ("laserB", "m4", "l0"), ("leds", "m0", "l1")]
    med = {}
    t0 = nano_trigs(nano)
    s0 = {k: c.seq for k, c in cams.items()}
    for name, m, l in steps:
        nano.cmd(m); nano.cmd(l)
        time.sleep(max(0.3, 6 / a.rate))                  # let frames exposed under the old state drain
        fr = grab(cams, 5, timeout=max(2.0, 12 / a.rate))
        med[name] = {k: np.median(np.stack(v), 0).astype(np.uint8) if v else None for k, v in fr.items()}
    t1 = nano_trigs(nano)
    ref, rows, ok_all = {}, [], True
    for k in sorted(cams):
        off = med["off"][k]
        if off is None:
            rows.append((k, "camera", False, "NO FRAMES (FSIN wire? trigger mode?)"))
            ok_all = False
            continue
        r = {"off_mean": float(off.mean()), "off": off}
        for ch in ("laserA", "laserB"):
            dif = cv2.subtract(med[ch][k], off)
            n, ang, _ = line_of(dif, a.thresh)
            r[ch] = ang
            ok = np.isfinite(ang)
            lit = float((cv2.GaussianBlur(dif, (9, 9), 0) > 8).mean() * 100)
            rows.append((k, ch, ok, f"line {n} pts @ {ang:.0f} deg" if ok else
                         f"light seen ({lit:.1f}% of image) but no sharp line: focus? --thresh?" if lit > 0.5
                         else f"no line, no light ({n} pts): FET/wiring/aim?"))
        if np.isfinite(r["laserA"]) and np.isfinite(r["laserB"]) and angdiff(r["laserA"], r["laserB"]) < 10:
            rows.append((k, "A vs B", False, "both lasers look the same: swapped/shorted gate wires?"))
        led = med["leds"][k]
        gain = float(led.mean()) - r["off_mean"]
        r["led_gain"] = gain
        nb = cv2.connectedComponentsWithStats(((led > 150) & (off < 100)).astype(np.uint8))[2]
        dots = int((nb[1:, cv2.CC_STAT_AREA] >= 3).sum())
        rows.append((k, "leds", gain > 1.5, f"brightness +{gain:.1f}, lit dots {dots}"))
        ref[k] = r
    nfr = {k: c.seq - s0[k] for k, c in cams.items()}
    trig_n = None if t0 is None or t1 is None else t1 - t0
    sync_ok = len(set(nfr.values())) == 1 or max(nfr.values()) - min(nfr.values()) <= 2
    names = {"camera": "camera", "laserA": "laser A (A0)", "laserB": "laser B (A2)", "A vs B": "A vs B",
             "leds": "LED rings (A4)"}
    say(f"\n== hardware check @ {a.rate} Hz, exposure {a.exp / 10:.1f} ms")
    say(f"  {'trigger':16s} {'OK  ' if sync_ok else 'FAIL'} frames " +
        "  ".join(f"{k}:{v}" for k, v in sorted(nfr.items())) + (f"  (Nano pulses {trig_n})" if trig_n else ""))
    ok_all &= sync_ok
    for k, ch, ok, txt in rows:
        say(f"  {names[ch]:16s} {'OK  ' if ok else 'FAIL'} cam {k}: {txt}")
        ok_all &= ok
    say("  => ALL OK" if ok_all else "  => something failed (see above)")
    return ref


def debug(a):
    """Hardware check, then a slow live view of what every frame actually got (lasers / LEDs)."""
    cams, nano, trig = open_rig(a)
    if not nano or nano.simple:
        sys.exit("debug mode needs the Nano with firmware/trigger_nano")
    warm(cams)
    ref = hwtest(cams, nano, a) or {}
    rates = [4, 5, 8, 10, 15, 20, 30, 50]
    rate = min(rates, key=lambda r: abs(r - a.debug_rate))
    lmodes = [("alt", 2), ("both", 1), ("A only", 3), ("B only", 4), ("off", 0)]
    emodes = [("flash", 1), ("on", 2), ("off", 0)]
    li, ei = 0, 0
    nano.cmd(f"r{rate}"); nano.cmd("m2"); nano.cmd("l1")
    hist = {k: [] for k in cams}
    last = {k: 0 for k in cams}
    tiles = {}
    cv2.namedWindow("debug", cv2.WINDOW_NORMAL)
    LCOL = {"A": (60, 60, 255), "B": (255, 140, 40), "A+B": (255, 60, 255), "?": (0, 200, 255), "-": (40, 40, 40)}
    while True:
        for k, c in cams.items():
            it = c.get()
            if not it or it[1] == last[k]:
                continue
            last[k] = it[1]
            g = decode(it)
            r = ref.get(k)
            d = cv2.subtract(g, r["off"]) if r else g
            n, ang, p = line_of(d, a.thresh)
            lab = "-"
            if n >= 80:
                lab = "?"
                if r and np.isfinite(ang):
                    da = angdiff(ang, r["laserA"]) if np.isfinite(r["laserA"]) else 99
                    db = angdiff(ang, r["laserB"]) if np.isfinite(r["laserB"]) else 99
                    lab = "A" if da < 12 and da < db else "B" if db < 12 else "A+B"
            led = bool(r) and (g.mean() - r["off_mean"]) > max(1.0, r["led_gain"] / 2)
            hist[k] = (hist[k] + [(lab, led)])[-32:]
            v = cv2.cvtColor(cv2.resize(g, (640, 400)), cv2.COLOR_GRAY2BGR)
            for x, y in p[::3]:
                cv2.circle(v, (int(x / 2), int(y / 2)), 1, LCOL[lab], -1)
            cv2.putText(v, f"cam {k}  frame {it[1]}", (12, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
            with c.lock:
                tt = c.times[-8:]
            if len(tt) > 4 and 1000 / np.median(np.diff(tt)) > rate * 1.5:
                cv2.putText(v, f"NOT TRIGGERED ({1000 / np.median(np.diff(tt)):.0f} fps)", (12, 100),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
            cv2.putText(v, f"laser {lab}", (12, 66), cv2.FONT_HERSHEY_SIMPLEX, 0.9, LCOL[lab] if lab != "-" else (150, 150, 150), 2)
            cv2.putText(v, "LED ON" if led else "LED off", (200, 66), cv2.FONT_HERSHEY_SIMPLEX, 0.9,
                        (0, 255, 255) if led else (150, 150, 150), 2)
            strip = np.zeros((44, 640, 3), np.uint8)
            for i, (lb, le) in enumerate(hist[k]):
                x = 4 + i * 20
                cv2.rectangle(strip, (x, 4), (x + 16, 24), LCOL[lb], -1)
                cv2.rectangle(strip, (x, 28), (x + 16, 40), (0, 220, 255) if le else (40, 40, 40), -1)
            tiles[k] = np.vstack([v, strip])
        if len(tiles) == len(cams):
            view = np.hstack([tiles[k] for k in sorted(tiles)])
            bar = np.zeros((70, view.shape[1], 3), np.uint8)
            cv2.putText(bar, f"{rate} Hz   lasers {lmodes[li][0]}   LEDs {emodes[ei][0]}   "
                        f"strip: top = laser seen (red A, blue B, pink both), bottom = LED seen",
                        (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
            cv2.putText(bar, "m lasers | e LEDs | - + rate | h rerun hardware check | q quit",
                        (10, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 1)
            cv2.imshow("debug", np.vstack([view, bar]))
        key = cv2.waitKey(5) & 0xFF
        if key == ord("q") or cv2.getWindowProperty("debug", cv2.WND_PROP_VISIBLE) < 1:
            break
        if key == ord("m"):
            li = (li + 1) % len(lmodes); nano.cmd(f"m{lmodes[li][1]}")
        if key == ord("e"):
            ei = (ei + 1) % len(emodes); nano.cmd(f"l{emodes[ei][1]}")
        if key in (ord("-"), ord("+"), ord("=")):
            i = rates.index(rate) + (-1 if key == ord("-") else 1)
            rate = rates[int(np.clip(i, 0, len(rates) - 1))]
            nano.cmd(f"r{rate}")
        if key == ord("h"):
            ref = hwtest(cams, nano, a) or ref
            nano.cmd(f"r{rate}"); nano.cmd(f"m{lmodes[li][1]}"); nano.cmd(f"l{emodes[ei][1]}")
            hist = {k: [] for k in cams}
    for c in cams.values():
        c.stop()
    nano.cmd("l1")
    nano.close()
    cv2.destroyAllWindows()


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--check", type=float, metavar="SEC", help="headless sync/trigger/laser report")
    ap.add_argument("--rate", type=int, default=50, help="trigger rate Hz (default 50; U20CAM trigger mode tops out at ~52)")
    ap.add_argument("--exp", type=int, default=None, help="exposure in 0.1 ms units (default 10 = 1 ms; --focus 40)")
    ap.add_argument("--pulse", type=int, default=0, help="trigger pulse width us (0 = 50%% duty)")
    ap.add_argument("--lasers", choices=list(LASER_MODES), default="alt")
    ap.add_argument("--gate", choices=["trigger", "strobe"], default="trigger",
                    help="laser timing: Nano trigger signal (no wire needed) or camera STROBE on D2")
    ap.add_argument("--thresh", type=float, default=40, help="laser peak threshold (0-255)")
    ap.add_argument("--record", action="store_true", help="start recording raw frames immediately")
    ap.add_argument("--serial", help="Nano serial port (default: first ttyUSB/ttyACM)")
    ap.add_argument("--no-nano", action="store_true", help="don't touch the Nano: cameras free-run")
    ap.add_argument("--focus", action="store_true", help="focus helper: live sharpness per camera (free-run, LEDs on)")
    ap.add_argument("--hwtest", action="store_true", help="headless hardware check: each laser + LED ring alone")
    ap.add_argument("--debug", action="store_true", help="hardware check, then slow live view of lasers/LEDs per frame")
    ap.add_argument("--debug-rate", type=int, default=4, help="trigger rate for --debug (4..50 Hz, default 4: visible flicker)")
    a = ap.parse_args()
    if a.exp is None:
        a.exp = 40 if a.focus else 10
    if a.focus:
        focus(a)
    elif a.debug:
        debug(a)
    elif a.hwtest:
        cams, nano, _ = open_rig(a)
        warm(cams)
        hwtest(cams, nano, a)
        for c in cams.values():
            c.stop()
        if nano:
            nano.cmd("m2"); nano.cmd("l1")
            nano.close()
    elif a.check:
        check(a)
    else:
        live(a)


if __name__ == "__main__":
    main()
