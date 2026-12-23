"""Live focus / exposure helper for the scanner camera (OV9281 / any UVC camera). Local window, no browser.

    .venv/bin/python tools/camfocus.py                 # /dev/video0, MJPEG 1280x800 @120
    .venv/bin/python tools/camfocus.py --dev /dev/video2 --fourcc YUYV --fps 10
    .venv/bin/python tools/camfocus.py --no-window      # just print the numbers (headless check)

Turn the focus ring until FOCUS peaks (the "best" marker remembers the highest value). The 3x3 grid shows
focus per region: equal numbers = sensor square to the lens; corners much lower than the centre = soft corners
or a tilted lens. Point it at something with fine detail (printed text, checkerboard) at scanning distance.

Keys:  q / Esc / window X quit | space reset best | s save frame | z 1:1 centre zoom | m manual/auto exposure
       [ ] exposure down/up (manual) | g G gain down/up | h help on/off
"""
import argparse
import subprocess
import time
from pathlib import Path

import cv2
import numpy as np

OUT = Path(__file__).with_name("camprobe_out") / "focus"


def ctl(dev, **kw):
    args = []
    for k, v in kw.items():
        args += ["-c", f"{k}={v}"]
    subprocess.run(["v4l2-ctl", "-d", dev] + args, capture_output=True)


def get(dev, name):
    r = subprocess.run(["v4l2-ctl", "-d", dev, "-C", name], capture_output=True, text=True).stdout
    try:
        return int(r.split(":", 1)[1].split()[0])        # "auto_exposure: 3 (Aperture Priority Mode)"
    except (ValueError, IndexError):
        return None


def focus(g):
    """Tenengrad (mean squared Sobel gradient), divided by brightness^2 so exposure changes don't fake focus."""
    g = g.astype(np.float32)
    gx = cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3)
    return 1000.0 * float(np.mean(gx * gx + gy * gy)) / max(float(g.mean()), 20.0) ** 2   # floor: dark scenes don't blow up


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dev", default="/dev/video0")
    ap.add_argument("--fourcc", default="MJPG")
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=800)
    ap.add_argument("--fps", type=int, default=120)
    ap.add_argument("--no-window", action="store_true")
    ap.add_argument("--seconds", type=float, default=5, help="--no-window: how long to measure")
    a = ap.parse_args()

    cap = cv2.VideoCapture(a.dev, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*a.fourcc))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, a.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, a.height)
    cap.set(cv2.CAP_PROP_FPS, a.fps)
    ctl(a.dev, sharpness=0)                      # camera-side sharpening would fake focus
    if not cap.isOpened():
        raise SystemExit(f"can't open {a.dev}")
    best, zoom, helpon = 0.0, False, True
    t_last, n, fps = time.time(), 0, 0.0
    score_s = None
    t_end = time.time() + a.seconds
    for _ in range(30):                          # MJPEG quality ramps up over the first frames
        cap.read()
    while True:
        ok, f = cap.read()
        if not ok:
            continue
        g = f if f.ndim == 2 else cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
        H, W = g.shape
        n += 1
        if time.time() - t_last > 0.5:
            fps = n / (time.time() - t_last)
            n, t_last = 0, time.time()
        roi = g[H // 3:2 * H // 3, W // 3:2 * W // 3]
        sc = focus(roi)
        score_s = sc if score_s is None else 0.7 * score_s + 0.3 * sc   # light smoothing so the number is readable
        best = max(best, score_s)
        grid = [[focus(g[i * H // 3:(i + 1) * H // 3, j * W // 3:(j + 1) * W // 3]) for j in range(3)] for i in range(3)]
        sat = float(np.mean(g >= 250) * 100)
        if a.no_window:
            if time.time() > t_end:
                print(f"focus centre {score_s:.1f} (best {best:.1f})  grid " +
                      " / ".join(" ".join(f"{v:5.1f}" for v in row) for row in grid) +
                      f"  mean {g.mean():.0f} max {g.max()} saturated {sat:.2f}%  {fps:.0f} fps  "
                      f"exposure {get(a.dev, 'exposure_time_absolute')} gain {get(a.dev, 'gain')} "
                      f"auto {get(a.dev, 'auto_exposure')}")
                break
            continue
        view = g[H // 2 - 200:H // 2 + 200, W // 2 - 320:W // 2 + 320] if zoom else g
        view = cv2.cvtColor(view, cv2.COLOR_GRAY2BGR)
        vh, vw = view.shape[:2]
        if not zoom:
            for i in range(1, 3):                # grid + per-cell focus
                cv2.line(view, (0, i * vh // 3), (vw, i * vh // 3), (80, 80, 80), 1)
                cv2.line(view, (i * vw // 3, 0), (i * vw // 3, vh), (80, 80, 80), 1)
            for i in range(3):
                for j in range(3):
                    cv2.putText(view, f"{grid[i][j]:.1f}", (j * vw // 3 + 8, (i + 1) * vh // 3 - 10),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 200, 255), 2)
            cv2.rectangle(view, (vw // 3, vh // 3), (2 * vw // 3, 2 * vh // 3), (0, 255, 0), 1)
        # focus bar + numbers
        frac = min(1.0, score_s / max(best, 1e-6))
        cv2.rectangle(view, (10, 10), (410, 40), (40, 40, 40), -1)
        cv2.rectangle(view, (10, 10), (10 + int(400 * frac), 40), (0, 220, 0) if frac > 0.97 else (0, 180, 255), -1)
        cv2.putText(view, f"FOCUS {score_s:6.1f}   best {best:6.1f}", (16, 33), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        info = (f"{fps:5.0f} fps  mean {g.mean():3.0f}  max {g.max():3d}  saturated {sat:4.1f}%  "
                f"exp {get(a.dev, 'exposure_time_absolute')}  gain {get(a.dev, 'gain')}  "
                f"{'AUTO' if get(a.dev, 'auto_exposure') == 3 else 'manual'}")
        cv2.putText(view, info, (10, 64), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        if helpon:
            for k, t in enumerate(["q quit  space reset best  s save  z zoom 1:1  h hide help",
                                   "m manual/auto exposure  [ ] exposure  g G gain"]):
                cv2.putText(view, t, (10, vh - 40 + 22 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 0), 1)
        cv2.imshow("camfocus", view)
        k = cv2.waitKey(1) & 0xFF
        try:                                     # window closed with the X button
            closed = cv2.getWindowProperty("camfocus", cv2.WND_PROP_VISIBLE) < 1
        except cv2.error:
            closed = True
        if k in (ord("q"), 27) or closed:        # q, Esc or the X
            break
        elif k == ord(" "):
            best = 0.0
        elif k == ord("z"):
            zoom = not zoom
        elif k == ord("h"):
            helpon = not helpon
        elif k == ord("s"):
            OUT.mkdir(parents=True, exist_ok=True)
            p = OUT / time.strftime("frame_%H%M%S.png")
            cv2.imwrite(str(p), g)
            print("saved", p)
        elif k == ord("m"):
            ctl(a.dev, auto_exposure=1 if get(a.dev, "auto_exposure") == 3 else 3)
        elif k in (ord("["), ord("]")):
            e = get(a.dev, "exposure_time_absolute") or 100
            ctl(a.dev, auto_exposure=1, exposure_time_absolute=max(1, int(e / 1.4) if k == ord("[") else int(e * 1.4) + 1))
        elif k in (ord("g"), ord("G")):
            gn = get(a.dev, "gain") or 0
            ctl(a.dev, gain=max(0, gn - 4) if k == ord("g") else min(64, gn + 4))
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
