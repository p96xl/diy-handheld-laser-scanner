import sys,time,numpy as np,cv2
sys.path.insert(0,"tools"); import realscan as rs
nano=rs.Nano(); nano.cmd("s"); nano.cmd("r50"); nano.cmd("w0"); nano.cmd("m1")
cams={k:rs.Cam(k,10) for k in "AB"}
for c in cams.values(): c.trigger(True); c.start()
nano.cmd("g"); time.sleep(1.5)
out=str(__import__("pathlib").Path(__file__).resolve().parents[2] / "runs/real/expsweep") + "/"
__import__("os").makedirs(out, exist_ok=True)
for e in [20,40,60,100,150]:
    for c in cams.values(): c.exp=e; c.apply_controls()
    time.sleep(0.6)
    for k,c in cams.items():
        g=cv2.imdecode(np.frombuffer(c.get()[2],np.uint8),0)
        cv2.imwrite(f"{out}exp{e}_{k}.png",g)
        print(e,k,"mean %.1f p50 %.0f p99 %.0f sat%% %.2f"%(g.mean(),np.median(g),np.percentile(g,99),(g>=250).mean()*100))
nano.cmd("s")
for c in cams.values(): c.trigger(False); c.stop()
