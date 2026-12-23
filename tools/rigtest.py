#!/usr/bin/env python3
"""Rig rigidity test, calibration-free: does one camera move relative to the other?

    ./.venv/bin/python tools/rigtest.py

Prop the iPad showing the ChArUco board (same page as stereocal: http://<this PC>:8766/) where BOTH cameras see
all of it, hands off, rig resting on the table. Both cameras are triggered together by the Nano (lasers + LEDs off).
After ~2 s it stores where every board corner is in each camera's image (pixels), then shows live how far the
corners have shifted since, per camera, using only corners found in the reference (glare that hides a few
corners doesn't change the reading). Exposure is frozen after the reference.

Nothing uses the calibration, so nothing here depends on how good it is:
  A ~0, B ~0                 nothing moved
  A and B shift about the same    the board or the WHOLE rig moved (harmless) -> press z to re-zero
  B - A difference grows      one camera moved relative to the other = what ruins the calibration
The B-A difference in x (along the baseline) is what turns into depth error; 0.1 px is noise level,
0.3 px+ is a real move. A slow steady climb with nothing touched = thermal drift (warm-up) or creep.

Then press / wiggle one thing at a time (lens A, lens B, camera board A/B, holders, cables, the frame). Let go
and wait 2 s: a difference that STAYS after letting go = that part slipped.

Keys: z re-zero | space mark (before each poke, so the log shows which was which) | q quit
Log: runs/real/rigtest_<time>.csv (t, A dx dy, B dx dy, B-A dx dy, corners used A/B, event)
"""
import sys
import threading
import time
from http.server import ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import stereocal as S                                   # noqa: E402  (cameras, board, Nano, iPad page)

ROOT = Path(__file__).resolve().parent.parent
REF_S = 2.0
HIST_S = 60.0
SMOOTH = 10                    # frames (0.5 s at 20 Hz)
MIN_COMMON = 10


def corner_map(det):
    c, ids = det
    return {int(i): p for i, p in zip(ids.ravel(), c.reshape(-1, 2))}


def shift(ref, cur):
    """Median shift (dx, dy) of the corners seen in both, and how many."""
    ids = [i for i in cur if i in ref]
    if len(ids) < MIN_COMMON:
        return None, len(ids)
    d = np.array([cur[i] - ref[i] for i in ids])
    return np.median(d, 0), len(ids)


def main():
    import json
    if S.LAST_BOARD.exists():
        S.STATE["board"] = json.loads(S.LAST_BOARD.read_text())
    nano = S.quiet_nano(sync=True)
    if nano is None:
        sys.exit("needs the Nano to trigger both cameras (chmod 666 /dev/ttyUSB*?)")
    cams = [S.Cam(S.BYPATH.format(port=3), "A", trig=True), S.Cam(S.BYPATH.format(port=7), "B", trig=True)]
    for c in cams:
        c.start()
    link = S.ExposureLink(cams)
    link.start()
    srv = ThreadingHTTPServer(("0.0.0.0", 8766), S.Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"board page: http://{S.lan_ip()}:8766/")
    log_path = ROOT / "runs" / "real" / f"rigtest_px_{time.strftime('%Y%m%d_%H%M%S')}.csv"
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log = open(log_path, "w")
    log.write("t,A_dx,A_dy,B_dx,B_dy,BA_dx,BA_dy,nA,nB,event\n")
    win = "rigtest  (z zero | space mark | q quit)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, 1400, 800)
    t0 = time.time()
    ref, ref_buf, t_ref0 = None, [], None
    hist, smooth = [], []
    last_t, mark_n, cur = (0, 0), 0, None
    exp_frozen = False
    while True:
        key = cv2.waitKey(1) & 0xFF
        now = time.time() - t0
        if key in (ord("q"), 27) or cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
            break
        if key == ord("z"):
            ref, ref_buf, t_ref0, hist, smooth = None, [], None, [], []
            log.write(f"{now:.3f},,,,,,,,,zero\n")
            print(f"re-zero @ {now:.1f} s")
        if key == ord(" "):
            mark_n += 1
            log.write(f"{now:.3f},,,,,,,,,mark{mark_n}\n")
            print(f"mark {mark_n} @ {now:.1f} s")
        snap = []
        for c in cams:
            with c.lock:
                snap.append((c.frame, c.t))
        new = (snap[0][1], snap[1][1])
        if snap[0][0] is None or snap[1][0] is None or new == last_t or abs(new[0] - new[1]) > 25:
            time.sleep(0.003)
            continue
        last_t = new
        frames = [f.copy() for f, _ in snap]
        dets = [S.detect(f) for f in frames]
        info = None
        if not all(d is not None and len(d[1]) >= MIN_COMMON for d in dets):
            info = "board not seen by both cameras"
        elif ref is None:
            if not exp_frozen and any(c.settle > 0 for c in cams):
                info = "exposure settling..."
            else:
                if not exp_frozen:              # exposure fixed from here on: nothing changes but geometry
                    link.run_ = False
                    exp_frozen = True
                t_ref0 = t_ref0 or now
                ref_buf.append([corner_map(d) for d in dets])
                info = f"recording reference... keep still ({now - t_ref0:.1f} s)"
                if now - t_ref0 >= REF_S:
                    ref = []
                    for ci in range(2):
                        ids = set.intersection(*[set(b[ci]) for b in ref_buf])
                        ref.append({i: np.mean([b[ci][i] for b in ref_buf], 0) for i in ids})
                    print(f"reference: A {len(ref[0])} corners, B {len(ref[1])} corners")
        else:
            (sa, na), (sb, nb) = shift(ref[0], corner_map(dets[0])), shift(ref[1], corner_map(dets[1]))
            if sa is None or sb is None:
                info = f"too few reference corners visible (A {na}, B {nb})"
            else:
                raw = np.concatenate([sa, sb])
                smooth.append(raw)
                del smooth[:-SMOOTH]
                v = np.mean(smooth, 0)
                ba = v[2:] - v[:2]
                cur = (v, ba, na, nb)
                hist.append((now, ba[0], ba[1]))
                log.write(f"{now:.3f},{raw[0]:.4f},{raw[1]:.4f},{raw[2]:.4f},{raw[3]:.4f},"
                          f"{raw[2] - raw[0]:.4f},{raw[3] - raw[1]:.4f},{na},{nb},\n")
        hist = [h for h in hist if now - h[0] <= HIST_S]
        # ---- draw
        tiles = []
        for f, d, n in zip(frames, dets, "AB"):
            v_ = cv2.cvtColor(cv2.resize(f, (640, 400)), cv2.COLOR_GRAY2BGR)
            if d is not None:
                for x, y in d[0].reshape(-1, 2):
                    cv2.circle(v_, (int(x / 2), int(y / 2)), 3, (0, 255, 0), -1)
            cv2.putText(v_, f"cam {n}: {0 if d is None else len(d[1])} corners", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
            tiles.append(v_)
        top = np.hstack(tiles)
        panel = np.zeros((400, top.shape[1], 3), np.uint8)
        if info:
            cv2.putText(panel, info, (20, 70), cv2.FONT_HERSHEY_SIMPLEX, 1.3, (0, 200, 255), 3)
        elif cur:
            v, ba, na, nb = cur
            m = abs(ba[0])
            col = (0, 220, 0) if m < 0.1 else (0, 200, 255) if m < 0.3 else (0, 0, 255)
            verdict = "rigid" if m < 0.1 else "small move" if m < 0.3 else "CAMERA MOVED"
            cv2.putText(panel, f"B-A  x {ba[0]:+.2f} px  y {ba[1]:+.2f} px   {verdict}", (20, 70),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.4, col, 4)
            cv2.putText(panel, f"A shift ({v[0]:+.2f}, {v[1]:+.2f}) px   B shift ({v[2]:+.2f}, {v[3]:+.2f}) px   "
                        f"corners used {na}/{nb}   exp {cams[0].exp / 10:.1f} ms (frozen)",
                        (20, 110), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        # history: B-A x (white) and y (grey), -1..+1 px over HIST_S, guide lines at +-0.1 / +-0.3
        x0, y0, w, h = 20, 140, panel.shape[1] - 40, 240
        cv2.rectangle(panel, (x0, y0), (x0 + w, y0 + h), (80, 80, 80), 1)
        ymap = lambda val: int(y0 + h / 2 - np.clip(val, -1, 1) * h / 2)
        for lv, c in ((0.1, (0, 150, 0)), (0.3, (0, 0, 200))):
            for sgn in (1, -1):
                cv2.line(panel, (x0, ymap(sgn * lv)), (x0 + w, ymap(sgn * lv)), c, 1)
        cv2.line(panel, (x0, ymap(0)), (x0 + w, ymap(0)), (90, 90, 90), 1)
        for idx, colr in ((1, (255, 255, 255)), (2, (130, 130, 130))):
            pts = [(int(x0 + w - (now - hh[0]) / HIST_S * w), ymap(hh[idx])) for hh in hist]
            for p, q in zip(pts, pts[1:]):
                cv2.line(panel, p, q, colr, 2)
        cv2.putText(panel, f"B-A x (white), y (grey), last {HIST_S:.0f} s, +-1 px; lines at 0.1 / 0.3 px",
                    (x0 + 8, y0 + 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (170, 170, 170), 1)
        cv2.imshow(win, np.vstack([top, panel]))
    log.close()
    for c in cams:
        c.run_ = False
    srv.shutdown()
    nano.write(b"s\n")
    time.sleep(0.1)
    nano.close()
    print(f"log {log_path}")


if __name__ == "__main__":
    main()
