# Score a sim run of models/resolution_part.stl feature by feature, from the raw scan cloud (no meshing).
import sys, json, numpy as np, open3d as o3d
from pathlib import Path
run = Path(sys.argv[1]); spec = json.load(open(sys.argv[2]))
P = np.asarray(o3d.io.read_point_cloud(str(run / "recon/cloud.ply")).points)
gm = o3d.io.read_triangle_mesh(str(run / "part.ply"))                          # part as placed in the sim (centred on the table)
gt = o3d.t.geometry.RaycastingScene(); gt.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(gm))
P = P[(P[:, 2] > 0.5)]                                                         # drop the table
e = np.abs(gt.compute_signed_distance(o3d.core.Tensor(P.astype(np.float32))).numpy())
P = P[e < 2]; e = e[e < 2]
P = P - np.asarray(gm.vertices).min(0)                                         # -> STL frame (corner at 0)
H = spec["H"]; x, y, z = P.T
top = np.abs(z - H) < 0.3
out = {"points": len(P), "err_mean": e.mean(), "err_p95": np.percentile(e, 95)}
print(f"{run.name}: {len(P)} pts on part, error mean {e.mean():.3f} p95 {np.percentile(e,95):.3f} mm")
print(" holes (6 mm deep):  dia | measured dia | deepest point")
for hx, d in spec["HOLES"]:
    r = np.hypot(x - hx, y - spec["HY"])
    ring = top & (r < d / 2 + 1.5)
    md = 2 * np.percentile(r[ring], 2) if ring.sum() > 20 else np.nan        # empty disk = opening
    inside = (r < d / 2 - 0.1) & (z < H - 0.3)
    deep = H - np.percentile(z[inside], 5) if inside.sum() > 10 else 0
    floor = int((inside & (np.abs(z - (H - spec["HD"])) < 0.3)).sum())
    wall = int(((np.abs(r - d / 2) < 0.2) & (z < H - 0.5) & (z > H - spec["HD"] + 0.5)).sum())
    print(f"   {d:.0f} mm | {md:5.2f} | {deep:4.1f} mm | wall pts {wall:5d} floor pts {floor:5d}")
print(" pads:  height | measured | error")
for px, h in spec["PADS"]:
    inn = (np.abs(x - px) < spec["PL"] / 2 - 1) & (np.abs(y - spec["PY"]) < spec["PW"] / 2 - 1) & (z > H - 0.5)
    sur = top & (np.abs(x - px) < spec["PL"] / 2 + 3) & (np.abs(y - spec["PY"]) < spec["PW"] / 2 + 3) & ~((np.abs(x - px) < spec["PL"] / 2 + 0.7) & (np.abs(y - spec["PY"]) < spec["PW"] / 2 + 0.7))
    m = np.median(z[inn]) - np.median(z[sur]) if inn.sum() > 10 and sur.sum() > 10 else np.nan
    print(f"   {h:.1f} | {m:5.2f} | {m-h:+.2f}")
print(" ribs (5 mm tall):  width | measured width | top height")
y0, y1 = spec["RY"]
for rx, w in spec["RIBS"]:
    band = (y > y0 + 1) & (y < y1 - 1) & (np.abs(x - rx) < w / 2 + 1.5)
    mid = band & (z > H + 1.5) & (z < H + spec["RH"] - 0.7)
    wid = np.percentile(x[mid], 97) - np.percentile(x[mid], 3) if mid.sum() > 20 else np.nan
    tp = band & (z > H + spec["RH"] - 1) & (np.abs(x - rx) < w / 2 + 0.3)
    th = np.median(z[tp]) - H if tp.sum() > 5 else np.nan
    print(f"   {w:.1f} | {wid:5.2f} | {th:4.2f}")
x0, x1, yc, sw, sd = spec["SLOT"]
ins = (x > x0 + 1) & (x < x1 - 1) & (np.abs(y - yc) < sw / 2 - 0.2) & (z < H - 0.3)
print(f" slot {sw:.0f} mm wide, {sd:.0f} mm deep: deepest point {H - z[ins].min() if ins.sum() else 0:.1f} mm, floor points {int((ins & (z < H - sd + 0.5)).sum())}")
