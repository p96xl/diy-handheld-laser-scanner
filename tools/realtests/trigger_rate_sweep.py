import sys,time,numpy as np
sys.path.insert(0,"tools"); import realscan as rs
nano=rs.Nano(); nano.cmd("s"); nano.cmd("m1")
cams={k:rs.Cam(k,10) for k in "AB"}
for c in cams.values(): c.trigger(True); c.start()
for rate,pw in [(40,0),(45,0),(48,0),(50,0),(52,0),(55,0),(58,0)]:
    nano.cmd("s"); nano.cmd(f"r{rate}"); nano.cmd(f"w{pw}"); nano.cmd("g"); time.sleep(0.8)
    s0={k:c.seq for k,c in cams.items()}
    for c in cams.values():
        with c.lock: c.times.clear()
    time.sleep(3)
    fps={k:(c.seq-s0[k])/3 for k,c in cams.items()}
    off=rs.pair_up(sorted(cams["A"].times),sorted(cams["B"].times),1000/rate)
    print(f"{rate:4d} Hz pulse {pw:5d} us: A {fps['A']:6.1f} fps  B {fps['B']:6.1f} fps  pairs {len(off)}"
          + (f"  B-A {np.median(off):+.2f} ms" if len(off) else ""), flush=True)
nano.cmd("s")
for c in cams.values(): c.trigger(False); c.stop()
