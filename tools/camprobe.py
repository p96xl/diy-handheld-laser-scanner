"""Probe a UVC camera (e.g. innomaker U20CAM-9281M / OV9281) for what the scanner can really use.

    .venv/bin/python tools/camprobe.py            # first camera found
    .venv/bin/python tools/camprobe.py /dev/video2

Prints: advertised modes, measured fps per UNCOMPRESSED mode (MJPEG is listed but not used: compression
ruins sub-pixel laser peaks), dark-frame noise, controls (exposure / gain / trigger). Saves one frame per mode
to tools/camprobe_out/ and a summary JSON there, which the simulator can be set from.
"""
import json
import subprocess
import sys
import time
from pathlib import Path

import cv2
import numpy as np

OUT = Path(__file__).with_name("camprobe_out")


def sh(cmd):
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=20).stdout
    except Exception as e:
        return f"({e})"


def modes(dev):
    """[(fourcc, w, h, [fps...]), ...] from v4l2-ctl."""
    txt = sh(["v4l2-ctl", "-d", dev, "--list-formats-ext"])
    out, fmt, size = [], None, None
    for line in txt.splitlines():
        line = line.strip()
        if line.startswith("[") and "'" in line:
            fmt = line.split("'")[1]
        elif line.startswith("Size:") and "x" in line:
            w, h = line.split()[-1].split("x")
            size = (int(w), int(h))
            out.append([fmt, size[0], size[1], []])
        elif line.startswith("Interval:") and "fps" in line and out:
            out[-1][3].append(float(line.split("(")[1].split()[0]))
    return out, txt


def measure(dev, fourcc, w, h, fps, n=120):
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
    cap.set(cv2.CAP_PROP_FPS, fps)
    cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)
    for _ in range(10):
        cap.read()
    t0, got, last = time.time(), 0, None
    for _ in range(n):
        ok, f = cap.read()
        if ok:
            got, last = got + 1, f
    dt = time.time() - t0
    cap.release()
    return (got / dt if dt else 0.0), last


def main():
    dev = sys.argv[1] if len(sys.argv) > 1 else next((str(p) for p in sorted(Path("/dev").glob("video*"))), None)
    if not dev:
        sys.exit("no /dev/video* found - is the camera plugged in? (lsusb should list it)")
    OUT.mkdir(exist_ok=True)
    print(sh(["v4l2-ctl", "-d", dev, "--info"]))
    ms, raw = modes(dev)
    (OUT / "formats.txt").write_text(raw)
    print(raw)
    res = []
    for fmt, w, h, fpss in ms:
        if fmt in ("MJPG", "MJPEG", "H264"):
            continue                                    # compressed: not usable for laser peaks
        for fps in sorted(set(fpss), reverse=True)[:2]:
            got, frame = measure(dev, fmt, w, h, fps)
            r = dict(format=fmt, width=w, height=h, asked_fps=fps, measured_fps=round(got, 1))
            if frame is not None:
                g = frame if frame.ndim == 2 else frame[..., 0]
                r.update(dtype=str(g.dtype), max=int(g.max()), mean=round(float(g.mean()), 1))
                cv2.imwrite(str(OUT / f"{fmt}_{w}x{h}_{int(fps)}fps.png"), g)
            res.append(r)
            print(f"  {fmt} {w}x{h} asked {fps:g} fps -> measured {got:.1f} fps")
    ctrls = sh(["v4l2-ctl", "-d", dev, "--list-ctrls-menus"])
    (OUT / "controls.txt").write_text(ctrls)
    print(ctrls)
    (OUT / "summary.json").write_text(json.dumps(dict(device=dev, modes=res), indent=1))
    print(f"saved -> {OUT}/ (paste summary.json + controls.txt to Claude)")


if __name__ == "__main__":
    main()
