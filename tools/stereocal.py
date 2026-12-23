"""Stereo calibration of the two scanner cameras, using an iPad (or any screen) showing a ChArUco board.

    .venv/bin/python tools/stereocal.py                      # live: both cameras + board page on :8766
    .venv/bin/python tools/stereocal.py --from tools/camprobe_out/calib/<session>   # re-run the maths on saved captures

1. On the iPad open the board page the tool prints (http://<this PC>:8766/). Brightness up, auto-lock off.
   Tap the screen once -> fullscreen. Tap "ruler" to check the size against the 1" cutting mat
   (4" bar must be exactly 4 mat squares; if not, open /?ppi=<value> with the right pixels-per-inch).
2. SYNCED (default, Nano triggers both cameras): prop the iPad and move the RIG by hand like a scan (or move
   the iPad) - both cameras expose at the same instant, so motion only has to be slow enough not to blur
   (< 1.5 px per 150 ms). --free (no Nano, unsynced): prop the iPad and keep everything still 0.5 s per capture.
   Cover the whole image of both cameras (the red cells), tilt 20-45 deg left/right/up/down (flat-on views
   are capped at 8: they calibrate badly), mostly 300-600 mm. 30-40 captures. Waits 2 min first (w = skip).
3. Press c to calibrate (also runs when you quit with q if nothing was calibrated yet).
   Result: config/calib/stereo_latest.yaml (+ a dated copy), report + rectified.png in the session folder.

Keys: space = capture now | u = undo last | c = calibrate | w = skip warm-up | q / Esc / window X = quit
Cameras are found by USB port (both report serial SN0001): A = port 3, B = port 7 (override --cam-a/--cam-b).
"""
import argparse
import json
import os
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "tools" / "camprobe_out" / "calib"
CALIB_DIR = ROOT / "config" / "calib"
BYPATH = "/dev/v4l/by-path/pci-0000:02:00.0-usb-0:{port}:1.0-video-index0"

SQX, SQY = 9, 6          # squares; 8x5 = 40 inner corners. Big squares: board is ~50-60 cm away
MARKER = 0.7             # marker size / square size
DICT = cv2.aruco.DICT_4X4_50
MIN_CORNERS = 12         # per camera per view
MIN_COMMON = 10          # per stereo pair
STILL_PX = 0.3           # max corner drift (px, median over corners) inside the window to count as still
STILL_S = 0.5            # the board must sit this still for this long in BOTH cameras (they aren't synced)
# SYNCED (Nano trigger): both cameras expose at the same instant, so the rig/board may move -> hand-held
# calibration, like a real scan. Only motion blur matters: < STILL_PX_SYNC over 3 frames (150 ms) is
# < ~0.2 px of smear in a 5 ms exposure. The single newest synced pair is saved (no averaging of moving frames).
STILL_PX_SYNC = 1.5
STILL_S_SYNC = 0.15
MONO_MAX_ERR = 0.25      # px; views worse than this (and 2x the median) are dropped: blur, bent board, moved
STEREO_MAX_ERR = 0.5     # px; pairs worse than this (and 2.5x the median) are dropped: board moved between cams
NOVEL = 0.15             # pose-feature distance for an auto capture
FLAT_DEG = 15            # board tilt (vs the line of sight) below this counts as flat-on
FLAT_MAX = 8             # flat-on views pin down focal length + distortion badly (2026-12-13: 47/76 flat views
                         # -> stereo 0.75 px; the 42 tilted ones alone 0.20 px): auto-capture at most this many
TILT_WANT = 25           # tilted (>= 20 deg) captures to aim for
WARMUP_S = 120           # no auto captures until the cameras have streamed this long: camera A's image drifts
                         # ~0.5 px vs B in the first ~90 s after streaming starts, then holds (rigtest 2026-12-13)


def make_board(square=1.0):
    d = cv2.aruco.getPredefinedDictionary(DICT)
    return cv2.aruco.CharucoBoard((SQX, SQY), square, square * MARKER, d)


BOARD = make_board()
DETECTOR = cv2.aruco.CharucoDetector(BOARD)


def detect(gray):
    cc, ci, _, _ = DETECTOR.detectBoard(gray)
    if ci is None or len(ci) < 4:
        return None
    return cc.reshape(-1, 2).astype(np.float32), ci.ravel().astype(int)


# ---------------------------------------------------------------- board page for the iPad
STATE = {"board": None}
LAST_BOARD = OUT / "last_board.json"     # the iPad only reports its size when the page loads: remember it
PAGE = """<!doctype html><html><head><meta name=viewport content="width=device-width,initial-scale=1,user-scalable=no">
<meta name=apple-mobile-web-app-capable content=yes><title>ChArUco board</title><style>
html,body{margin:0;background:#fff;overflow:hidden;height:100%;font:16px -apple-system,sans-serif}
#b{position:fixed;left:0;top:0;image-rendering:pixelated}
#ui{position:fixed;left:8px;bottom:8px;display:flex;gap:8px;transition:opacity .4s}
button{font-size:16px;padding:8px 14px;border-radius:8px;border:1px solid #888;background:#eee}
#r{display:none;position:fixed;inset:0;background:#fff;padding:20px}
.bar{background:#000;height:14px;margin:6px 0 22px}
#info{position:fixed;right:8px;bottom:8px;color:#888;font-size:13px}
</style></head><body>
<img id=b><div id=ui><button id=rb>ruler</button><button id=fs>fullscreen</button></div><div id=info></div>
<div id=r><p>Lay the iPad on the 1&quot; mat. Bars at __PPI__ ppi (change with /?ppi=...). Tap to go back.</p>
<div>1 inch</div><div class=bar id=b1></div><div>4 inch</div><div class=bar id=b4></div><div>100 mm</div><div class=bar id=b100></div></div>
<script>
const ppi=__PPI__, d=devicePixelRatio, b=document.getElementById('b'), ui=document.getElementById('ui');
let t, h;
function load(){const w=Math.round(innerWidth*d), hh=Math.round(innerHeight*d);
 b.onload=()=>fetch('/info').then(r=>r.json()).then(j=>document.getElementById('info').textContent=j.text);
 b.src=`/board.png?w=${w}&h=${hh}&ppi=${ppi}&dpr=${d}&t=${Date.now()}`; b.style.width=innerWidth+'px'; b.style.height=innerHeight+'px';
 for(const [id,mm] of [['b1',25.4],['b4',101.6],['b100',100]]) document.getElementById(id).style.width=(mm/25.4*ppi/d)+'px';}
function show(){ui.style.opacity=1;clearTimeout(h);h=setTimeout(()=>ui.style.opacity=0,4000)}
addEventListener('resize',()=>{clearTimeout(t);t=setTimeout(load,400)});
document.getElementById('fs').onclick=e=>{e.stopPropagation();const el=document.documentElement;
 (el.requestFullscreen||el.webkitRequestFullscreen).call(el)};
document.getElementById('rb').onclick=e=>{e.stopPropagation();document.getElementById('r').style.display='block'};
document.getElementById('r').onclick=()=>document.getElementById('r').style.display='none';
document.body.onclick=show; load(); show();
</script></body></html>"""


def render_board(w, h):
    sq = int(min(w * 0.96 / SQX, h * 0.96 / SQY))
    img = BOARD.generateImage((sq * SQX, sq * SQY), marginSize=0, borderBits=1)
    canvas = np.full((h, w), 255, np.uint8)
    y0, x0 = (h - img.shape[0]) // 2, (w - img.shape[1]) // 2
    canvas[y0:y0 + img.shape[0], x0:x0 + img.shape[1]] = img
    return canvas, sq


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def send(self, body, ctype):
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        from urllib.parse import parse_qs, urlparse
        u = urlparse(self.path)
        q = {k: v[0] for k, v in parse_qs(u.query).items()}
        if u.path == "/":
            self.send(PAGE.replace("__PPI__", str(float(q.get("ppi", 264)))).encode(), "text/html")
        elif u.path == "/board.png":
            w, h, ppi = int(q["w"]), int(q["h"]), float(q.get("ppi", 264))
            img, sq = render_board(min(w, 4096), min(h, 4096))
            STATE["board"] = {"square_px": sq, "ppi": ppi, "square_mm": sq * 25.4 / ppi, "screen_px": [w, h],
                              "dpr": float(q.get("dpr", 1)), "time": time.strftime("%H:%M:%S")}
            print(f"board page: {w}x{h} px, square {sq} px = {sq * 25.4 / ppi:.3f} mm @ {ppi} ppi")
            OUT.mkdir(parents=True, exist_ok=True)
            LAST_BOARD.write_text(json.dumps(STATE["board"]))
            self.send(cv2.imencode(".png", img)[1].tobytes(), "image/png")
        elif u.path == "/info":
            s = STATE["board"]
            txt = f"{SQX}x{SQY} squares, {s['square_mm']:.2f} mm ({s['square_px']} px @ {s['ppi']:g} ppi)" if s else ""
            self.send(json.dumps({"text": txt}).encode(), "application/json")
        else:
            self.send_error(404)


# ---------------------------------------------------------------- cameras
class Cam(threading.Thread):
    """Free-running camera with its own highlight-based exposure and auto-reconnect.

    The UVC auto exposure on these cameras is unreliable (one camera ignores it, and every stream open or USB
    re-enumeration resets controls), so: manual exposure, adjusted ~3x/s so the brightest 0.5% of the image
    (the screen's white) sits at ~215 of 255 -> both cameras end up equally exposed, nothing clipped.
    If no frame arrives for 1 s (USB drop-out) the camera is reopened and its controls re-applied."""
    LO, HI, TARGET = 175, 246, 215
    SETTLE = 6                              # frames ignored after an exposure change (transient frames)
    EXP_MAX = 320                           # 32 ms: fits 30 fps free-run and the 20 Hz trigger

    def __init__(self, dev, name, trig=False):
        super().__init__(daemon=True)
        self.path, self.name, self.trig = dev, name, trig
        self.t = 0.0                        # host arrival time of the current frame
        self.exp = 100                      # 0.1 ms units
        self.frame, self.seq, self.lock, self.run_ = None, 0, threading.Lock(), True
        self.last_t, self.p_hi, self.reconnects, self.settle = 0.0, 0.0, 0, 0
        self.linked = False
        self.cap = None
        if not self.open():
            raise SystemExit(f"can't open camera {name} ({dev}); is camfocus/realscan still running?")

    def ctl(self, **kw):
        args = ["v4l2-ctl", "-d", self.dev]
        for k, v in kw.items():
            args += ["-c", f"{k}={v}"]
        subprocess.run(args, capture_output=True)

    def open(self):
        if self.cap is not None:
            self.cap.release()
        self.dev = os.path.realpath(self.path)
        self.cap = cv2.VideoCapture(self.dev, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            return False
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 800)
        # triggered: the frame rate setting must be >> the trigger rate (at 30 the camera takes every 2nd pulse)
        self.cap.set(cv2.CAP_PROP_FPS, 120 if self.trig else 30)
        self.cap.set(cv2.CAP_PROP_READ_TIMEOUT_MSEC, 500)
        # FSIN trigger mode on/off (focus_automatic_continuous on this firmware): write the opposite first,
        # the driver can report a cached value after a USB re-enumeration
        self.ctl(focus_automatic_continuous=int(not self.trig))
        self.ctl(focus_automatic_continuous=int(self.trig))
        for _ in range(3):                  # the stream is running now: controls set from here on stick
            self.cap.read()
        # every automatic image adjustment off: white balance (still applies a drifting gain on these mono
        # cameras), backlight compensation, mains anti-flicker. Found 2026-12-13: B's brightness drifted ~15%
        # at a fixed exposure until these were off.
        self.ctl(auto_exposure=1, exposure_dynamic_framerate=0, sharpness=0, gain=0, white_balance_automatic=0,
                 backlight_compensation=0, power_line_frequency=0)
        self.ctl(exposure_time_absolute=self.exp)
        return True

    def level(self, g):
        p = float(np.percentile(g[::4, ::4], 99.5))
        self.p_hi = p
        if self.settle > 0:                 # the frames right after a change aren't representative
            self.settle -= 1
            return
        if self.linked:                     # ExposureLink sets the exposure for both cameras
            return
        if self.LO <= p <= self.HI:
            return
        f = 0.75 if p >= 254 else float(np.clip(self.TARGET / max(p, 1), 0.75, 1.33))
        e = int(np.clip(round(self.exp * f), 1, self.EXP_MAX))
        if e != self.exp:
            self.exp = e
            self.ctl(exposure_time_absolute=e)
            self.settle = self.SETTLE

    def run(self):
        t_lvl, fails = 0.0, 0
        while self.run_:
            ok, f = self.cap.read() if self.cap is not None else (False, None)
            now = time.time()
            if not ok:
                fails += 1
                if now - self.last_t > 1.0 and fails > 2:
                    print(f"camera {self.name}: no frames (USB drop-out?) -> reopening", flush=True)
                    time.sleep(0.5)
                    if self.open():
                        self.reconnects += 1
                    fails = 0
                    self.last_t = now          # don't spin: wait another second before the next try
                continue
            fails = 0
            g = f if f.ndim == 2 else cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
            with self.lock:
                self.frame, self.seq, self.last_t, self.t = g, self.seq + 1, now, now
            if self.settle > 0 or now - t_lvl > 0.2:
                t_lvl = now
                self.level(g)

    def live_(self):
        return time.time() - self.last_t < 0.5

    def get(self):
        with self.lock:
            return self.frame, self.seq


class ExposureLink(threading.Thread):
    """ONE exposure for both cameras (same scene, same light): the brighter camera's highlights (99.5th pct) are
    held at ~215, so neither clips. Waits for both cameras to settle after every change."""

    def __init__(self, cams):
        super().__init__(daemon=True)
        self.cams, self.run_ = cams, True
        for c in cams:
            c.linked = True
        self.set(int(np.mean([c.exp for c in cams])))

    def set(self, e):
        for c in self.cams:
            c.exp = e
            c.ctl(exposure_time_absolute=e)
            c.settle = c.SETTLE

    def run(self):
        c0 = self.cams[0]
        while self.run_:
            time.sleep(0.2)
            if any(c.settle > 0 or not c.live_() for c in self.cams):
                continue
            p = max(c.p_hi for c in self.cams)
            if c0.LO <= p <= c0.HI:
                continue
            f = 0.75 if p >= 254 else float(np.clip(c0.TARGET / max(p, 1), 0.75, 1.33))
            e = int(np.clip(round(c0.exp * f), 1, c0.EXP_MAX))
            if e != c0.exp:
                self.set(e)


def pose_feat(det, W, H):
    """Board position/size/tilt in the image -> small vector; captures should differ in it."""
    c, ids = det
    obj = BOARD.getChessboardCorners()[ids][:, :2]
    Hm, _ = cv2.findHomography(obj, c)
    if Hm is None:
        return None
    quad = cv2.perspectiveTransform(np.float32([[0, 0], [SQX, 0], [SQX, SQY], [0, SQY]]).reshape(-1, 1, 2), Hm).reshape(4, 2)
    ln = lambda a, b: np.linalg.norm(quad[a] - quad[b]) + 1e-6
    top, right, bot, left = ln(0, 1), ln(1, 2), ln(2, 3), ln(3, 0)
    ang = np.arctan2(*(quad[1] - quad[0])[::-1])
    return np.array([quad[:, 0].mean() / W, quad[:, 1].mean() / H, 1.5 * np.log((top + bot + left + right) / 4 / W),
                     3 * np.log(left / right), 3 * np.log(top / bot), 0.3 * np.cos(ang), 0.3 * np.sin(ang)])


def tilt_deg(det, W, H):
    """Board tilt vs the camera's line of sight (deg), from a PnP with a rough pinhole (good to a few deg)."""
    c, ids = det
    K = np.array([[1375.0, 0, W / 2], [0, 1375.0, H / 2], [0, 0, 1]])
    ok, rv, tv = cv2.solvePnP(BOARD.getChessboardCorners()[ids.ravel()].astype(np.float64), c.reshape(-1, 1, 2), K, None)
    if not ok:
        return None
    n = cv2.Rodrigues(rv)[0][:, 2]
    v = tv.ravel() / np.linalg.norm(tv)
    return float(np.degrees(np.arccos(min(1.0, abs(n @ v)))))


SYNC_HZ = 20


def quiet_nano(sync=False):
    """Lasers + LED rings off for the screen board (reflections). Opening the port resets the Nano -> stopped,
    lasers off; send it explicitly anyway. sync: also start the FSIN trigger at SYNC_HZ so both cameras expose
    at the same instant. Returns the open port (keep it open: the trigger runs while it is)."""
    import glob
    for port in sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*")):
        try:
            import serial
            s = serial.Serial(port, 115200, timeout=0.5)
            time.sleep(2.0)
            for c in ("s", "m0", "l0") + ((f"r{SYNC_HZ}", "g") if sync else ()):
                s.write((c + "\n").encode()); time.sleep(0.1)
            print(f"Nano on {port}: lasers + LEDs off" + (f", triggering both cameras at {SYNC_HZ} Hz" if sync else ""))
            return s
        except Exception as e:
            print(f"Nano on {port}: {e} (make sure the lasers are off)")
    return None


@__import__('functools').lru_cache(None)
def lan_ip():
    import socket
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("10.255.255.255", 9))          # no packet is sent: this only picks the LAN interface
            return s.getsockname()[0]
    except OSError:
        return "<this-pc>"


def live(a):
    nano = quiet_nano(sync=not a.free)
    sync = nano is not None and not a.free
    if not a.free and not sync:
        print("no Nano: cameras free-run (unsynced) -> prop the board and keep it still")
    if not STATE["board"] and LAST_BOARD.exists():
        STATE["board"] = json.loads(LAST_BOARD.read_text())
        print(f"board size from last time: {STATE['board']['square_mm']:.3f} mm squares "
              f"(reload the iPad page if you changed screen)")
    cams = [Cam(a.cam_a, "A", trig=sync), Cam(a.cam_b, "B", trig=sync)]
    for c in cams:
        c.start()
    ExposureLink(cams).start()
    srv = ThreadingHTTPServer(("0.0.0.0", a.port), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    sess = OUT / time.strftime("%Y%m%d_%H%M%S")
    sess.mkdir(parents=True, exist_ok=True)
    print(f"board page: http://{lan_ip()}:{a.port}/")
    print(f"captures -> {sess}")
    win = "stereocal  (space capture, u undo, c calibrate, q quit)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, 1600, 580)
    t0 = time.time()
    while any(c.get()[0] is None for c in cams) or time.time() - t0 < 1.5:   # MJPEG quality ramp
        if time.time() - t0 > 8:
            raise SystemExit("no frames from one of the cameras")
        time.sleep(0.05)
    W, H = cams[0].get()[0].shape[::-1]
    t_start = time.time()
    last_seqs = None
    caps = []              # list of dicts: idx, feats, corners per cam
    hist = []              # (time, frames, dets) for the last STILL_S seconds
    still = 0
    drift = None
    flash = 0
    calibrated = False
    idx = 0
    while True:
        snap = []
        for c in cams:
            with c.lock:
                snap.append((c.frame, c.t, c.seq))
        seqs = (snap[0][2], snap[1][2])
        if seqs == last_seqs:               # same pair again: re-using it would make motion look like stillness
            time.sleep(0.003)
            if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                break
            continue
        if sync and abs(snap[0][1] - snap[1][1]) > 500 / SYNC_HZ:
            time.sleep(0.003)               # one camera's frame of this trigger hasn't arrived yet
            if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                break
            continue
        last_seqs = seqs
        frames = [f.copy() for f, _, _ in snap]
        dets = [detect(f) for f in frames]
        # stillness: over the last STILL_S s, every camera that sees the board saw it in the same place.
        # The cameras are free-running (~30 ms apart), so a moving board gives pairs that disagree -> bad stereo.
        now = time.time()
        win_s, win_px = (STILL_S_SYNC, STILL_PX_SYNC) if sync else (STILL_S, STILL_PX)
        hist = [h for h in hist if now - h[0] <= win_s] + [(now, frames, dets)]
        drift = None
        if any(d is not None for d in dets) and now - hist[0][0] >= win_s * 0.8 and len(hist) >= 3:
            drift = 0.0
            for i, d in enumerate(dets):
                if d is None:
                    continue
                for _, _, hd in hist[:-1]:
                    if hd[i] is None:
                        drift = 99; break
                    com, ia, ib = np.intersect1d(d[1], hd[i][1], return_indices=True)
                    m_ = float(np.median(np.linalg.norm(d[0][ia] - hd[i][0][ib], axis=1))) if len(com) >= 4 else 99
                    drift = max(drift, m_)
        still = int(drift is not None and drift < win_px)
        good = [d is not None and len(d[1]) >= MIN_CORNERS and not BOARD.checkCharucoCornersCollinear(d[1].reshape(-1, 1))
                for d in dets]
        lost = [not c.live_() for c in cams]
        if any(lost):                       # a frozen frame looks perfectly "still": never capture from it
            good, still, hist = [False, False], 0, []
        feats = [pose_feat(d, W, H) if g else None for d, g in zip(dets, good)]
        tilts = [tilt_deg(d, W, H) if g else None for d, g in zip(dets, good)]
        tmax = max([t for t in tilts if t is not None], default=None)
        flat_now = tmax is not None and tmax < FLAT_DEG
        n_flat = sum(1 for c in caps if c.get("tilt") is not None and c["tilt"] < FLAT_DEG)
        novel = False
        for i in range(2):
            if feats[i] is None:
                continue
            old = [c["feats"][i] for c in caps if c["feats"][i] is not None]
            if not old or min(np.linalg.norm(feats[i] - o) for o in old) > NOVEL:
                novel = True
        key = cv2.waitKey(1) & 0xFF
        force = key == ord(" ") and not any(lost)
        if key == ord("w"):
            t_start -= WARMUP_S                 # skip the warm-up wait
        warm_left = WARMUP_S - (time.time() - t_start)
        if any(good) and ((still and novel and warm_left <= 0 and not (flat_now and n_flat >= FLAT_MAX)) or force):
            idx += 1
            for i in range(2):     # save the average of the still window: same pose, less noise
                stack = np.mean([h[1][i] for h in hist], axis=0) if still and not sync else frames[i]
                cv2.imwrite(str(sess / f"cam{'AB'[i]}_{idx:03d}.png"), np.round(stack).astype(np.uint8))
            caps.append({"idx": idx, "feats": feats, "dets": dets, "tilt": tmax})
            flash, still, hist = 6, 0, []
            print(f"capture {idx}: A {len(dets[0][1]) if dets[0] else 0} corners, B {len(dets[1][1]) if dets[1] else 0}")
        if key == ord("u") and caps:
            c = caps.pop()
            for n in "AB":
                (sess / f"cam{n}_{c['idx']:03d}.png").unlink(missing_ok=True)
            print(f"undo capture {c['idx']}")
        quit_ = key in (ord("q"), 27) or cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1
        if key == ord("c") or (quit_ and caps and not calibrated):
            meta = {"board": {"squares": [SQX, SQY], "marker": MARKER, "dict": "DICT_4X4_50"},
                    "screen": STATE["board"], "cam_a": a.cam_a, "cam_b": a.cam_b,
                    "synced": sync}
            (sess / "meta.json").write_text(json.dumps(meta, indent=1))
            sq = a.square_mm or (STATE["board"] or {}).get("square_mm")
            if not sq:
                print("no board size known: open the board page on the iPad (or pass --square-mm)")
            else:
                try:
                    calibrate(sess, sq)
                    calibrated = True
                except Exception as e:   # keep the live session going
                    print("calibration failed:", e)
        if quit_:
            break
        # ---- display
        tiles = []
        for i, (f, d) in enumerate(zip(frames, dets)):
            v = cv2.cvtColor(f, cv2.COLOR_GRAY2BGR)
            # coverage grid 4x3: red = no captured corners there yet
            hit = np.zeros((3, 4), int)
            for c in caps:
                if c["dets"][i] is not None:
                    for x, y in c["dets"][i][0]:
                        hit[min(int(y / H * 3), 2), min(int(x / W * 4), 3)] += 1
            ov = v.copy()
            for gy in range(3):
                for gx in range(4):
                    if hit[gy, gx] < 3:
                        cv2.rectangle(ov, (gx * W // 4, gy * H // 3), ((gx + 1) * W // 4, (gy + 1) * H // 3), (0, 0, 200), -1)
            v = cv2.addWeighted(ov, 0.25, v, 0.75, 0)
            for c in caps:
                if c["dets"][i] is not None:
                    for x, y in c["dets"][i][0]:
                        cv2.circle(v, (int(x), int(y)), 2, (0, 160, 0), -1)
            if d is not None:
                col = (0, 255, 0) if good[i] and still else (0, 220, 255) if good[i] else (0, 0, 255)
                for x, y in d[0]:
                    cv2.circle(v, (int(x), int(y)), 5, col, 2)
            tl = f"  tilt {tilts[i]:.0f} deg" if tilts[i] is not None else ""
            cv2.putText(v, f"cam {'AB'[i]}: {0 if d is None else len(d[1])} corners{tl}   exp {cams[i].exp / 10:.1f} ms"
                        f"  white {cams[i].p_hi:.0f}", (15, 45), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 255), 3)
            if lost[i]:
                cv2.putText(v, "CAMERA LOST - reconnecting", (15, H // 2), cv2.FONT_HERSHEY_SIMPLEX, 2.0,
                            (0, 0, 255), 5)
            if flash:
                cv2.rectangle(v, (0, 0), (W - 1, H - 1), (255, 255, 255), 25)
            tiles.append(v)
        flash = max(0, flash - 1)
        img = np.hstack(tiles)
        pairs = sum(1 for c in caps if all(c["dets"][i] is not None for i in range(2))
                    and len(np.intersect1d(c["dets"][0][1], c["dets"][1][1])) >= MIN_COMMON)
        tilted = sum(1 for c in caps if c.get("tilt") is not None and c["tilt"] >= 20)
        sb = STATE["board"]
        status = (f"{'SYNCED' if sync else 'free-run'}  captures {len(caps)}  stereo pairs {pairs}  tilted {tilted}/{TILT_WANT}  flat {n_flat}/{FLAT_MAX}"
                  f"{'  TILT IT MORE' if flat_now and n_flat >= FLAT_MAX else ''}"
                  f"{f'  WARMING UP {warm_left:.0f}s' if warm_left > 0 else ''}   "
                  f"{'STILL' if still else 'no board' if all(d is None for d in dets) else f'drift {drift:.2f} px' if drift is not None and drift < 99 else 'moving'}   "
                  + (f"board {sb['square_mm']:.2f} mm squares" if sb else f"open http://{lan_ip()}:{a.port}/ on the iPad"))
        bar = np.zeros((90, img.shape[1], 3), np.uint8)
        cv2.putText(bar, status, (20, 60), cv2.FONT_HERSHEY_SIMPLEX, 1.6, (255, 255, 255), 3)
        cv2.imshow(win, np.vstack([img, bar]))
    for c in cams:
        c.run_ = False
    srv.shutdown()
    if nano:
        nano.write(b"s\n"); time.sleep(0.1); nano.close()


# ---------------------------------------------------------------- calibration maths
def calibrate(sess, square_mm):
    sess = Path(sess)
    board = make_board(square_mm)
    allc = board.getChessboardCorners().astype(np.float32)        # (N,3) mm
    idxs = sorted({int(p.stem.split("_")[1]) for p in sess.glob("cam?_*.png")})
    det = {}
    size = None
    for k in idxs:
        for n in "AB":
            g = cv2.imread(str(sess / f"cam{n}_{k:03d}.png"), cv2.IMREAD_GRAYSCALE)
            if g is None:
                continue
            size = g.shape[::-1]
            d = detect(g)
            if d is not None and len(d[1]) >= MIN_CORNERS and not BOARD.checkCharucoCornersCollinear(d[1].reshape(-1, 1)):
                det[(n, k)] = d
    lines = [f"session {sess.name}: {len(idxs)} captures, square {square_mm:.3f} mm, image {size}"]
    flags = 0
    intr = {}
    for n in "AB":
        views = [k for k in idxs if (n, k) in det]
        if len(views) < 6:
            raise RuntimeError(f"camera {n}: only {len(views)} usable views (need 6+)")
        f = flags | (cv2.CALIB_FIX_K3 if len(views) < 15 else 0)
        for rnd in range(4):
            obj = [allc[det[(n, k)][1]] for k in views]
            img = [det[(n, k)][0] for k in views]
            rms, K, D, rv, tv = cv2.calibrateCamera(obj, img, size, None, None, flags=f)
            errs = []
            for o, im, r, t in zip(obj, img, rv, tv):
                p, _ = cv2.projectPoints(o, r, t, K, D)
                errs.append(float(np.sqrt(np.mean(np.sum((p.reshape(-1, 2) - im) ** 2, 1)))))
            errs = np.array(errs)
            bad = errs > max(2 * np.median(errs), MONO_MAX_ERR)
            if rnd < 3 and bad.any() and (~bad).sum() >= 8:
                lines.append(f"camera {n}: dropped views {[v for v, b in zip(views, bad) if b]} (err {errs[bad].round(2).tolist()} px)")
                views = [v for v, b in zip(views, bad) if not b]
                continue
            break
        dist_mm = [float(np.linalg.norm(t)) for t in tv]
        fovx = 2 * np.degrees(np.arctan(size[0] / 2 / K[0, 0]))
        fovy = 2 * np.degrees(np.arctan(size[1] / 2 / K[1, 1]))
        intr[n] = (K, D, views)
        lines.append(f"camera {n}: {len(views)} views, RMS {rms:.3f} px, fx {K[0, 0]:.1f} fy {K[1, 1]:.1f} "
                     f"cx {K[0, 2]:.1f} cy {K[1, 2]:.1f}, FOV {fovx:.1f} x {fovy:.1f} deg, "
                     f"dist {np.round(D.ravel()[:5], 4).tolist()}, board at {min(dist_mm):.0f}-{max(dist_mm):.0f} mm")
    # ---- stereo
    pairs, objs, ia_, ib_ = [], [], [], []
    for k in idxs:
        if k in intr["A"][2] and k in intr["B"][2]:      # only views both mono fits kept
            (ca, ida), (cb, idb) = det[("A", k)], det[("B", k)]
            com, a_i, b_i = np.intersect1d(ida, idb, return_indices=True)
            if len(com) >= MIN_COMMON:
                pairs.append(k)
                objs.append(allc[com])
                ia_.append(ca[a_i])
                ib_.append(cb[b_i])
    if len(pairs) < 5:
        raise RuntimeError(f"only {len(pairs)} views where both cameras see the board (need 5+)")
    (KA, DA, _), (KB, DB, _) = intr["A"], intr["B"]
    for rnd in range(4):
        rms, KA2, DA2, KB2, DB2, R, T, E, F = cv2.stereoCalibrate(
            objs, ia_, ib_, KA.copy(), DA.copy(), KB.copy(), DB.copy(), size, flags=cv2.CALIB_FIX_INTRINSIC)
        # per-pair error (a pair where the iPad moved between the two unsynced frames shows up here)
        errs = []
        for o, pa, pb in zip(objs, ia_, ib_):
            ok, r, t = cv2.solvePnP(o, pa, KA, DA)
            qa, _ = cv2.projectPoints(o, r, t, KA, DA)
            Rb = cv2.Rodrigues(r)[0]
            rb = cv2.Rodrigues(R @ Rb)[0]
            tb = R @ t + T
            qb, _ = cv2.projectPoints(o, rb, tb, KB, DB)
            errs.append(float(np.sqrt(np.mean(np.sum((qb.reshape(-1, 2) - pb) ** 2, 1)))))
        errs = np.array(errs)
        bad = errs > max(2.5 * np.median(errs), STEREO_MAX_ERR)
        if rnd < 3 and bad.any() and (~bad).sum() >= 8:
            lines.append(f"stereo: dropped pairs {[p for p, b in zip(pairs, bad) if b]} (err {errs[bad].round(2).tolist()} px, moved?)")
            keep = ~bad
            pairs = [p for p, k in zip(pairs, keep) if k]
            objs = [p for p, k in zip(objs, keep) if k]
            ia_ = [p for p, k in zip(ia_, keep) if k]
            ib_ = [p for p, k in zip(ib_, keep) if k]
            continue
        break
    # joint refinement of everything, starting from the fixed-intrinsic solution
    rms2, KA2, DA2, KB2, DB2, R2, T2, E2, F2 = cv2.stereoCalibrate(
        objs, ia_, ib_, KA.copy(), DA.copy(), KB.copy(), DB.copy(), size, R.copy(), T.copy(),
        flags=cv2.CALIB_USE_INTRINSIC_GUESS | (cv2.CALIB_FIX_K3 if len(pairs) < 15 else 0))
    if rms2 <= rms * 1.02:
        KA, DA, KB, DB, R, T, E, F, rms = KA2, DA2, KB2, DB2, R2, T2, E2, F2, rms2
        lines.append("stereo: joint refinement used")
    base = float(np.linalg.norm(T))
    angle = float(np.degrees(np.linalg.norm(cv2.Rodrigues(R)[0])))
    # optical axes closest approach (in camera A frame): A at 0 dir z, B at -R^T T dir R^T z
    cb = (-R.T @ T).ravel()
    db = (R.T @ np.array([0, 0, 1.0])).ravel()
    da = np.array([0, 0, 1.0])
    w0 = -cb
    a_, b_, c_ = da @ da, da @ db, db @ db
    d_, e_ = da @ w0, db @ w0
    den = a_ * c_ - b_ * b_
    conv = float((b_ * e_ - c_ * d_) / den) if abs(den) > 1e-9 else float("inf")
    left = "A" if T[0, 0] < 0 else "B"        # X_B = R X_A + T; B centre in A = -R^T T, so T.x<0 -> B right of A
    R1, R2r, P1, P2, Q, roi1, roi2 = cv2.stereoRectify(KA, DA, KB, DB, size, R, T, alpha=0)
    # epipolar check: rectified y difference of the matched corners
    dys = []
    for pa, pb in zip(ia_, ib_):
        ra = cv2.undistortPoints(pa.reshape(-1, 1, 2), KA, DA, R=R1, P=P1).reshape(-1, 2)
        rb = cv2.undistortPoints(pb.reshape(-1, 1, 2), KB, DB, R=R2r, P=P2).reshape(-1, 2)
        dys.append(ra[:, 1] - rb[:, 1])
    dys = np.abs(np.concatenate(dys))
    # triangulated square size check (independent of the scale we fed in only through geometry consistency)
    lens = []
    for o, pa, pb in zip(objs, ia_, ib_):
        ra = cv2.undistortPoints(pa.reshape(-1, 1, 2), KA, DA, R=R1, P=P1).reshape(-1, 2).T
        rb = cv2.undistortPoints(pb.reshape(-1, 1, 2), KB, DB, R=R2r, P=P2).reshape(-1, 2).T
        X = cv2.triangulatePoints(P1, P2, ra, rb)
        X = (X[:3] / X[3]).T
        dO = np.linalg.norm(o[:, None] - o[None], axis=2)
        dX = np.linalg.norm(X[:, None] - X[None], axis=2)
        m = dO > 0
        lens.append((dX[m] - dO[m]))
    lens = np.concatenate(lens)
    lines.append(f"stereo: {len(pairs)} pairs, RMS {rms:.3f} px, baseline {base:.2f} mm, axes {angle:.2f} deg apart, "
                 f"optical axes cross ~{conv:.0f} mm in front of A, left camera = {left}")
    lines.append(f"epipolar |dy| after rectification: median {np.median(dys):.3f} px, p95 {np.percentile(dys, 95):.3f} px")
    lines.append(f"triangulated board distances vs true: mean {lens.mean():+.3f} mm, rms {np.sqrt(np.mean(lens ** 2)):.3f} mm")
    report = "\n".join(lines)
    print(report)
    (sess / "report.txt").write_text(report + "\n")
    # ---- save
    CALIB_DIR.mkdir(parents=True, exist_ok=True)
    out = CALIB_DIR / f"stereo_{sess.name}.yaml"
    fs = cv2.FileStorage(str(out), cv2.FILE_STORAGE_WRITE)
    fs.write("image_width", size[0]); fs.write("image_height", size[1])
    fs.write("square_mm", square_mm); fs.write("session", str(sess))
    meta = sess / "meta.json"
    if meta.exists():
        m = json.loads(meta.read_text())
        fs.write("cam_a_dev", m.get("cam_a", "")); fs.write("cam_b_dev", m.get("cam_b", ""))
    for k, v in dict(K_A=KA, D_A=DA, K_B=KB, D_B=DB, R=R, T=T, E=E, F=F, R1=R1, R2=R2r, P1=P1, P2=P2, Q=Q).items():
        fs.write(k, v)
    fs.write("rms_stereo", rms); fs.write("baseline_mm", base)
    fs.release()
    latest = CALIB_DIR / "stereo_latest.yaml"
    latest.write_bytes(out.read_bytes())
    print(f"saved {out} and {latest}")
    # rectified preview of the best-covered pair
    k = pairs[int(np.argmax([len(o) for o in objs]))]
    ga = cv2.imread(str(sess / f"camA_{k:03d}.png"), cv2.IMREAD_GRAYSCALE)
    gb = cv2.imread(str(sess / f"camB_{k:03d}.png"), cv2.IMREAD_GRAYSCALE)
    ma = cv2.initUndistortRectifyMap(KA, DA, R1, P1, size, cv2.CV_32FC1)
    mb = cv2.initUndistortRectifyMap(KB, DB, R2r, P2, size, cv2.CV_32FC1)
    ra, rb = cv2.remap(ga, *ma, cv2.INTER_LINEAR), cv2.remap(gb, *mb, cv2.INTER_LINEAR)
    pair = cv2.cvtColor(np.hstack([ra, rb] if left == "A" else [rb, ra]), cv2.COLOR_GRAY2BGR)
    for y in range(0, size[1], 40):
        cv2.line(pair, (0, y), (pair.shape[1], y), (0, 200, 0), 1)
    cv2.imwrite(str(sess / "rectified.png"), pair)
    print(f"rectified preview: {sess / 'rectified.png'}")
    return report


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cam-a", default=BYPATH.format(port=3))
    ap.add_argument("--cam-b", default=BYPATH.format(port=7))
    ap.add_argument("--port", type=int, default=8766)
    ap.add_argument("--square-mm", type=float, help="override the board square size")
    ap.add_argument("--from", dest="from_", help="calibrate an existing session folder")
    ap.add_argument("--free", action="store_true", help="don't trigger from the Nano: unsynced free-run (old way)")
    a = ap.parse_args()
    if a.from_:
        sq = a.square_mm
        meta = Path(a.from_) / "meta.json"
        if not sq and meta.exists():
            sq = (json.loads(meta.read_text()).get("screen") or {}).get("square_mm")
        if not sq:
            raise SystemExit("square size unknown: pass --square-mm")
        calibrate(a.from_, sq)
    else:
        live(a)


if __name__ == "__main__":
    main()
