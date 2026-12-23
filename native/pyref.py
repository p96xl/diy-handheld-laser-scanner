#!/usr/bin/env python3
"""Reference: the project's Python tracker (dottrack.Scanner) on a features file -> OUT/poses.txt, cloud.npy, summary.
    ../.venv/bin/python pyref.py FEATURES.bin OUT_DIR [--frames N] [--no-ba]"""
import argparse, struct, sys, time
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "tools")]
import numpy as np
import dottrack as D, realscan as RS


def frames(path):
    b = memoryview(open(path, "rb").read())
    n, o = struct.unpack_from("<i", b)[0], 4
    for _ in range(n):
        m, na, nb, pa, pb = struct.unpack_from("<f4i", b, o); o += 20
        a = np.frombuffer(b, "<f8", 2 * na, o).reshape(-1, 2); o += 16 * na
        c = np.frombuffer(b, "<f8", 2 * nb, o).reshape(-1, 2); o += 16 * nb
        p = np.frombuffer(b, "<f4", 2 * pa, o).reshape(-1, 2); o += 8 * pa
        q = np.frombuffer(b, "<f4", 2 * pb, o).reshape(-1, 2); o += 8 * pb
        yield m, a, c, p, q


ap = argparse.ArgumentParser()
ap.add_argument("feat"); ap.add_argument("out", type=Path); ap.add_argument("--frames", type=int, default=0)
ap.add_argument("--no-ba", action="store_true")
ap.add_argument("--all-dots", action="store_true", help="recording without interleave (no laser in the features)")
a = ap.parse_args()
cur = {}
D.detect_dots = lambda g: (cur["dA"] if g is cur["gA"] else cur["dB"], None)
if a.all_dots:
    D.Scanner.laser_rig = lambda self, *x: np.zeros((0, 3))
RS.laser_peaks = lambda r, th: cur["p" + r]
rc = D.Rect()
rc.st.rect = lambda img, c: c
sc = D.Scanner(rc)
sc.online, sc.interleave = not a.no_ba, not a.all_dots
td, t0 = [], time.time()
for i, (m, da, db, pa, pb) in enumerate(frames(a.feat)):
    if a.frames and i >= a.frames:
        break
    cur.update(gA=np.array([[m]], np.float32), gB=np.array([[m]], np.float32), dA=da, dB=db, pA=pa, pB=pb)
    x = time.perf_counter()
    info = sc.process(cur["gA"], cur["gB"])
    if info["kind"] == "dots":
        td.append(time.perf_counter() - x)
wall = time.time() - t0
a.out.mkdir(parents=True, exist_ok=True)
np.savetxt(a.out / "poses_online.txt", np.array(sc.poses, float))
s = sc.save(a.out, final=not a.no_ba)
s += (f"\nposition step per dot frame: mean {1e3 * np.mean(td):.2f} ms, median {1e3 * np.median(td):.2f}, p95 "
      f"{1e3 * np.percentile(td, 95):.2f}; whole replay {wall:.0f} s, with final cleanup {time.time() - t0:.0f} s")
np.savetxt(a.out / "poses_final.txt", np.array([[f, *r["T"].ravel()] for f, r in sorted(sc.rec.items())]))
(a.out / "summary.txt").write_text(s + "\n")
print(s)
