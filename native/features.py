#!/usr/bin/env python3
"""Recording -> what the image step hands the tracker: dot centres of every frame + laser peaks of the laser frames.
    ../.venv/bin/python features.py RAW_DIR OUT.bin        (also writes OUT.calib.txt)
Uses the project's own detect_dots / laser_peaks, so native/replay and dottrack.py start from identical input."""
import csv, struct, sys
from concurrent.futures import ProcessPoolExecutor
from multiprocessing import get_context
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "tools")]
import numpy as np


def pairs_of(d, period=20.0):
    t = {"A": [], "B": []}
    for name, _, ts, fn in csv.reader(open(d / "frames.csv")):
        t[name].append((float(ts), fn))
    tb = np.array([x[0] for x in t["B"]])
    out = []
    for ts, fn in t["A"]:
        j = int(np.argmin(np.abs(tb - ts)))
        if abs(tb[j] - ts) <= period / 2:
            out.append((fn, t["B"][j][1]))
    return out


def work(job):
    import cv2
    import dottrack as D, realscan as RS
    cv2.setNumThreads(1)
    d, ps = job
    st = RS.Stereo()
    out = []
    for fa, fb in ps:
        g = [cv2.imread(str(d / c / f), cv2.IMREAD_GRAYSCALE) for c, f in (("A", fa), ("B", fb))]
        dots = [D.detect_dots(x)[0] for x in g]
        pk = [np.zeros((0, 2), np.float32)] * 2
        if len(dots[0]) + len(dots[1]) < 3:
            pk = [RS.laser_peaks(st.rect(x, c), D.LASER_THRESH_DARK) for x, c in zip(g, "AB")]
        b = struct.pack("<f4i", float(g[0][::4, ::4].mean()), len(dots[0]), len(dots[1]), len(pk[0]), len(pk[1]))
        out.append(b + b"".join(x.astype("<f8").tobytes() for x in dots) + b"".join(x.astype("<f4").tobytes() for x in pk))
    return len(ps), b"".join(out)


def write_calib(path):
    """The current stereo calibration in the plain form the native programs read."""
    import dottrack as D
    rc = D.Rect()
    v = [rc.K["A"], rc.D["A"].ravel()[:5], rc.K["B"], rc.D["B"].ravel()[:5], rc.R1, rc.R2, rc.P["A"], rc.P["B"], rc.Q, rc.Rab, rc.Tab,
         [rc.f, rc.base, rc.sign]]
    assert all(np.allclose(rc.D[c].ravel()[5:], 0) for c in "AB"), "only the 5-coefficient lens model is supported"
    path.write_text("\n".join(repr(float(x)) for a in v for x in np.asarray(a).ravel()) + "\n")


def main():
    d, out = Path(sys.argv[1]), Path(sys.argv[2])
    ps = pairs_of(d)
    jobs = [(d, ps[i:i + 200]) for i in range(0, len(ps), 200)]
    with ProcessPoolExecutor(12, mp_context=get_context("spawn")) as ex, open(out, "wb") as f:
        f.write(struct.pack("<i", len(ps)))
        for _, b in ex.map(work, jobs):
            f.write(b)
    write_calib(out.with_suffix(".calib.txt"))
    print(len(ps), "frame pairs ->", out, out.stat().st_size // 1000, "KB")


if __name__ == "__main__":
    main()
