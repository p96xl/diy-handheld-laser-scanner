"""sim prims <run> -- planes + cylinders from a finished scan cloud (no STL needed).

Light enough for a laptop: thin the cloud (default 1.5 mm), CGAL Efficient RANSAC labels shapes (~2 min, 1 core,
<0.5 GB for a whole engine), then each shape is classified and fitted here:
  plane    -> PCA
  cylinder -> geometric least squares on point distance + normal agreement (normals pin the axis on short arcs)
Touching cylinder pieces with ~the same radius and roughly aligned axes are joined into one pipe (bent hoses).

Writes <run>/<recon>/prims/: prims.json, freecad_prims.py (run as a FreeCAD macro), prims.png, pipes.png,
and, if the run has part.ply (sim only), a radius check against the true STL in report.txt.
"""
import argparse
import json
import time
from pathlib import Path

import numpy as np
import open3d as o3d
from scipy.optimize import least_squares
from scipy.spatial import cKDTree


def _basis(a):
    u = np.cross(a, [1, 0, 0] if abs(a[0]) < .9 else [0, 1, 0])
    u /= np.linalg.norm(u)
    return u, np.cross(a, u)


def _cyl_quick(X, Nn):
    c = X.mean(0)
    a = np.linalg.eigh(Nn.T @ Nn)[1][:, 0]               # normals don't vary along the axis
    u, v = _basis(a)
    q = np.c_[(X - c) @ u, (X - c) @ v]
    s = np.linalg.lstsq(np.c_[2 * q, np.ones(len(q))], (q ** 2).sum(1), rcond=None)[0]
    return a, c + s[0] * u + s[1] * v, float(np.sqrt(max(s[2] + s[:2] @ s[:2], 0)))


def fit_cylinder(X, Nn, max_pts=4000):
    a0, p0, R0 = _cyl_quick(X, Nn)
    if len(X) > max_pts:
        i = np.random.default_rng(0).choice(len(X), max_pts, replace=False)
        X, Nn = X[i], Nn[i]
    u, v = _basis(a0)

    def unpack(x):
        a = a0 + x[0] * u + x[1] * v
        return a / np.linalg.norm(a), p0 + x[2] * u + x[3] * v, x[4]

    def res(x):
        a, p, R = unpack(x)
        d = X - p
        rad = d - np.outer(d @ a, a)
        rn = np.linalg.norm(rad, axis=1) + 1e-9
        ndot = np.abs(np.einsum("ij,ij->i", rad / rn[:, None], Nn))
        return np.r_[rn - R, np.sqrt(np.maximum(0, 1 - ndot))]
    r = least_squares(res, [0, 0, 0, 0, R0], loss="huber", f_scale=0.5)
    a, p, R = unpack(r.x)
    R = abs(R)
    d = X - p
    rn = np.linalg.norm(d - np.outer(d @ a, a), axis=1)
    return a, p, R, float(np.sqrt(np.mean((rn - R) ** 2)))


def _arc_and_span(X, a, p):
    u, v = _basis(a)
    q = np.c_[(X - p) @ u, (X - p) @ v]
    ang = np.sort(np.arctan2(q[:, 1], q[:, 0]))
    arc = np.degrees(2 * np.pi - np.max(np.diff(np.r_[ang, ang[0] + 2 * np.pi])))
    t = (X - p) @ a
    return float(arc), float(t.min()), float(t.max())


def detect(P, N, min_points=200, eps=0.6, cluster_eps=3.0, log=print):
    """CGAL Efficient RANSAC -> label per point (-1 = none)."""
    import tempfile
    from CGAL.CGAL_Point_set_3 import Point_set_3
    from CGAL.CGAL_Shape_detection import efficient_RANSAC
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P))
    pc.normals = o3d.utility.Vector3dVector(N)
    with tempfile.TemporaryDirectory() as td:
        f = str(Path(td) / "pts.ply")
        o3d.io.write_point_cloud(f, pc)
        ps = Point_set_3(f)
    m = ps.add_int_map("shape")
    t = time.time()
    efficient_RANSAC(ps, m, min_points=min_points, epsilon=eps, cluster_epsilon=cluster_eps,
                     normal_threshold=0.9, probability=0.05, planes=True, cylinders=True)
    log(f"  CGAL RANSAC: {time.time() - t:.0f}s")
    return np.fromiter((m.get(i) for i in range(ps.size())), np.int64, ps.size())


def classify(P, N, lab, max_R=400.0):
    planes, cyls = [], []
    for s in range(lab.max() + 1):
        idx = np.flatnonzero(lab == s)
        if len(idx) < 30:
            continue
        X = P[idx]
        c = X.mean(0)
        w, V = np.linalg.eigh(np.cov((X - c).T))
        plane_rms = float(np.sqrt(max(w[0], 0)))
        a, p, R = _cyl_quick(X, N[idx])
        if R < max_R:
            u, v = _basis(a)
            q = np.c_[(X - p) @ u, (X - p) @ v]
            cyl_rms = float(np.sqrt(np.mean((np.linalg.norm(q, axis=1) - R) ** 2)))
        if R < max_R and cyl_rms < 0.8 * plane_rms and len(idx) >= 100:
            a, p, R, rms = fit_cylinder(X, N[idx])
            if R < max_R:
                arc, t0, t1 = _arc_and_span(X, a, p)
                cyls.append(dict(idx=idx, axis=a, point=p + a * t0, length=t1 - t0, radius=R, rms=rms, arc=arc))
                continue
        n = V[:, 0]
        e = (X - c) @ V[:, 1:]
        planes.append(dict(idx=idx, normal=n, point=c, rms=plane_rms, axes=V[:, 1:].T,
                           extent=np.c_[e.min(0), e.max(0)]))
    return planes, cyls


def save_shapes(path, n, planes, cyls):
    """Per thinned point: shape id (-1 none). Per shape: kind 0 plane / 1 cylinder, unit vector (plane normal or
    cylinder axis), a point (on the plane / on the axis), radius (0 for planes), fit rms, arc seen (deg, cylinders)."""
    lab = np.full(n, -1, np.int32)
    kind, vec, pt, rad, rms, arc = [], [], [], [], [], []
    for p in planes:
        lab[p["idx"]] = len(kind)
        kind.append(0); vec.append(p["normal"]); pt.append(p["point"]); rad.append(0.0); rms.append(p["rms"]); arc.append(0.0)
    for c in cyls:
        lab[c["idx"]] = len(kind)
        kind.append(1); vec.append(c["axis"]); pt.append(c["point"]); rad.append(c["radius"]); rms.append(c["rms"]); arc.append(c["arc"])
    np.savez(path, label=lab, kind=np.array(kind, np.int8), vec=np.array(vec).reshape(-1, 3), point=np.array(pt).reshape(-1, 3),
             radius=np.array(rad), rms=np.array(rms), arc=np.array(arc))


def snap_cloud(full_ply, thin_P, shapes_npz, out_ply, max_off=0.6, max_fit=0.35, log=print):
    """Shape-aware de-noise: each full-detail point that sits within max_off of its plane/cylinder (and that shape
    fits well, rms < max_fit) is moved onto the shape. Everything else (fins, castings, bends) keeps its raw point.
    LS3 test: snapped 32% of points, mean error 0.112 -> 0.102 mm, pipes/flats visibly smooth, edges kept."""
    S = np.load(shapes_npz)
    X = np.asarray(o3d.io.read_point_cloud(str(full_ply)).points)
    d, j = cKDTree(thin_P).query(X, distance_upper_bound=2.0, workers=-1)
    ok = np.isfinite(d)
    lab = np.full(len(X), -1)
    lab[ok] = S["label"][j[ok]]
    has = np.flatnonzero(lab >= 0)
    L = lab[has]
    kind, v, p, R = S["kind"][L], S["vec"][L], S["point"][L], S["radius"][L]
    rel = X[has] - p
    al = np.einsum("ij,ij->i", rel, v)
    radial = rel - al[:, None] * v
    rn = np.linalg.norm(radial, axis=1) + 1e-12
    off = np.where(kind == 0, al, rn - R)
    step = np.where((kind == 0)[:, None], -al[:, None] * v, -(off / rn)[:, None] * radial)
    m = (np.abs(off) < max_off) & (S["rms"][L] < max_fit)
    X[has[m]] += step[m]
    o3d.io.write_point_cloud(str(out_ply), o3d.geometry.PointCloud(o3d.utility.Vector3dVector(X)))
    log(f"  snapped {m.sum() / len(X):.0%} of {len(X) / 1e6:.1f}M points onto planes/cylinders -> {out_ply}")


def merge_pipes(P, cyls, touch=2.5, r_tol=0.08, max_bend_deg=35):
    owner = np.full(len(P), -1)
    for k, c in enumerate(cyls):
        owner[c["idx"]] = k
    pairs = cKDTree(P).query_pairs(touch, output_type="ndarray")
    oa, ob = owner[pairs[:, 0]], owner[pairs[:, 1]]
    m = (oa >= 0) & (ob >= 0) & (oa != ob)
    par = list(range(len(cyls)))

    def find(x):
        while par[x] != x:
            par[x] = par[par[x]]
            x = par[x]
        return x
    if m.any():
        cand, cnt = np.unique(np.sort(np.c_[oa[m], ob[m]], 1), axis=0, return_counts=True)
        for (i, j), c in zip(cand, cnt):
            ci, cj = cyls[i], cyls[j]
            if (c >= 5 and abs(ci["radius"] - cj["radius"]) < r_tol * max(ci["radius"], cj["radius"])
                    and abs(ci["axis"] @ cj["axis"]) > np.cos(np.radians(max_bend_deg))):
                par[find(i)] = find(j)
    groups = {}
    for k in range(len(cyls)):
        groups.setdefault(find(k), []).append(k)
    return list(groups.values())


def truth_check(run, P, cyls, pipes, log=print):
    """Fit the same cylinder model to the true STL under each scanned patch; compare radii."""
    mesh = o3d.io.read_triangle_mesh(str(run / "part.ply"))
    mesh.compute_triangle_normals()
    T = mesh.sample_points_uniformly(min(12_000_000, max(2_000_000, 8 * len(mesh.triangles))), use_triangle_normal=True)
    TP, TN = np.asarray(T.points), np.asarray(T.normals)
    tt = cKDTree(TP)

    def true_R(idx):
        ti = np.unique(np.concatenate([np.array(x, int) for x in tt.query_ball_point(P[idx], 1.0)]))
        return fit_cylinder(TP[ti], TN[ti])[2] if len(ti) >= 300 else None
    lines, seg = [], []
    for c in cyls:
        if len(c["idx"]) >= 1000:
            Rt = true_R(c["idx"])
            if Rt and Rt < 400:
                c["radius_true"] = Rt
                seg.append((c["arc"], c["radius"] - Rt))
    seg = np.array(seg).reshape(-1, 2)
    lines.append(f"radius vs true STL (cylinders with >= 1000 points, n={len(seg)}):")
    for lo, hi in ((0, 120), (120, 200), (200, 361)):
        m = (seg[:, 0] >= lo) & (seg[:, 0] < hi)
        if m.any():
            lines.append(f"  seen {lo:3d}-{hi:3d} deg around: n={m.sum():3d}  median |err| {np.median(abs(seg[m, 1])):.2f} mm"
                         f"  p90 {np.percentile(abs(seg[m, 1]), 90):.2f}")
    g = []
    for mem in pipes:
        if len(mem) < 2:
            continue
        Rt = [cyls[k].get("radius_true") for k in mem]
        Rt = [r for r in Rt if r]
        if Rt:
            w = [len(cyls[k]["idx"]) for k in mem]
            g.append(np.average([cyls[k]["radius"] for k in mem], weights=w) - np.median(Rt))
    if g:
        g = np.abs(g)
        lines.append(f"  joined pipes (>= 2 pieces), n={len(g)}: median |err| {np.median(g):.2f} mm  p90 {np.percentile(g, 90):.2f}")
    for ln in lines:
        log(ln)
    return lines


def freecad_macro(planes, cyls, path):
    L = ["# FreeCAD macro: Macro > Macros... > (this file) > Execute. Units mm.",
         "import FreeCAD as App, Part", "doc = App.newDocument('scan_prims')"]
    for k, c in enumerate(cyls):
        a, p = c["axis"], c["point"]
        L.append(f"s = Part.makeCylinder({c['radius']:.3f}, {max(c['length'], 0.5):.3f}, App.Vector({p[0]:.3f},{p[1]:.3f},{p[2]:.3f}), "
                 f"App.Vector({a[0]:.5f},{a[1]:.5f},{a[2]:.5f})); o = doc.addObject('Part::Feature', 'pipe{c['pipe']}_cyl{k}_R{c['radius']:.2f}'); o.Shape = s")
    for k, pl in enumerate(planes):
        if len(pl["idx"]) < 300:
            continue
        c, (u, v), e = pl["point"], pl["axes"], pl["extent"]
        corners = [c + u * e[0, i] + v * e[1, j] for i, j in ((0, 0), (1, 0), (1, 1), (0, 1))]
        vs = ", ".join(f"App.Vector({q[0]:.3f},{q[1]:.3f},{q[2]:.3f})" for q in corners)
        L.append(f"w = Part.makePolygon([{vs}, App.Vector({corners[0][0]:.3f},{corners[0][1]:.3f},{corners[0][2]:.3f})]); "
                 f"o = doc.addObject('Part::Feature', 'plane{k}'); o.Shape = Part.Face(w)")
    L.append("doc.recompute()")
    Path(path).write_text("\n".join(L) + "\n")


def main(argv=None):
    ap = argparse.ArgumentParser(prog="sim prims", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run")
    ap.add_argument("--name", default="recon")
    ap.add_argument("--voxel", type=float, default=1.5, help="thin the cloud to this spacing, mm")
    ap.add_argument("--eps", type=float, default=0.6, help="max point-to-shape distance, mm")
    ap.add_argument("--min-points", type=int, default=200)
    ap.add_argument("--no-truth", action="store_true")
    ap.add_argument("--snap", action="store_true", help="also write cloud_snapped.ply: full-detail points snapped onto "
                    "well-fitting planes/cylinders (de-noise without blurring edges)")
    a = ap.parse_args(argv)
    run = Path(a.run)
    out = run / a.name / "prims"
    out.mkdir(parents=True, exist_ok=True)
    rep = []

    def log(s):
        print(s, flush=True)
        rep.append(s)
    t0 = time.time()
    thin = out / f"cloud_{a.voxel}mm.ply"
    if thin.exists():
        pc = o3d.io.read_point_cloud(str(thin))
    else:
        pc = o3d.io.read_point_cloud(str(run / a.name / "cloud.ply")).voxel_down_sample(a.voxel)
        pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=max(5.0, 3 * a.voxel), max_nn=30))
        o3d.io.write_point_cloud(str(thin), pc)
    P, N = np.asarray(pc.points), np.asarray(pc.normals)
    log(f"{run.name}: {len(P) / 1e6:.2f}M points at {a.voxel} mm ({time.time() - t0:.0f}s)")
    lab = detect(P, N, a.min_points, a.eps, cluster_eps=2 * a.voxel, log=log)
    t = time.time()
    planes, cyls = classify(P, N, lab)
    pipes = merge_pipes(P, cyls)
    for gi, mem in enumerate(pipes):
        for k in mem:
            cyls[k]["pipe"] = gi
    log(f"  {len(planes)} planes, {len(cyls)} cylinder pieces -> {len(pipes)} pipes; "
        f"{(lab >= 0).mean():.0%} of points on a shape  (fit + join {time.time() - t:.0f}s)")
    arcs = np.array([c["arc"] for c in cyls])
    if len(arcs):
        log(f"  cylinders seen < 120 deg around: {np.mean(arcs < 120):.0%} (their radius is the least certain)")
    if not a.no_truth and (run / "part.ply").exists():
        truth_check(run, P, cyls, pipes, log=log)
    js = dict(planes=[dict(normal=p["normal"].tolist(), point=p["point"].tolist(), n=len(p["idx"]), rms=p["rms"])
                      for p in planes],
              pipes=[dict(radius=float(np.average([cyls[k]["radius"] for k in mem], weights=[len(cyls[k]["idx"]) for k in mem])),
                          pieces=[dict(axis=cyls[k]["axis"].tolist(), point=cyls[k]["point"].tolist(), radius=cyls[k]["radius"],
                                       length=cyls[k]["length"], arc_deg=cyls[k]["arc"], rms=cyls[k]["rms"], n=len(cyls[k]["idx"]))
                                  for k in mem]) for mem in pipes])
    (out / "prims.json").write_text(json.dumps(js, indent=1))
    save_shapes(out / "shapes.npz", len(P), planes, cyls)
    if a.snap:
        snap_cloud(run / a.name / "cloud.ply", P, out / "shapes.npz", out / "cloud_snapped.ply", log=log)
    freecad_macro(planes, cyls, out / "freecad_prims.py")
    # images (render_views writes with OpenCV -> colours are BGR)
    from .scanview import render_views
    lo, hi = P.min(0), P.max(0)
    ppm = min(3.0, 1400 / max(hi - lo))
    rng = np.random.default_rng(1)
    C = np.full((len(P), 3), 0.80)
    for p in planes:
        C[p["idx"]] = np.array([0.30, 0.55, 0.90]) * rng.uniform(0.75, 1)
    for c in cyls:
        C[c["idx"]] = np.array([0.95, 0.45, 0.10]) * rng.uniform(0.75, 1)
    render_views(pc, out / "prims.png", px_per_mm=ppm, colors=C[:, ::-1],
                 title=f"{run.name}: shapes from the scan | blue = plane, orange = cylinder, grey = neither")
    C = np.full((len(P), 3), 0.82)
    for p in planes:
        C[p["idx"]] = [0.55, 0.70, 0.90]
    for mem in pipes:
        col = rng.uniform(0.15, 0.95, 3)
        col[rng.integers(3)] = 0.1
        for k in mem:
            C[cyls[k]["idx"]] = col
    render_views(pc, out / "pipes.png", px_per_mm=ppm, colors=C[:, ::-1],
                 title=f"{run.name}: joined pipes, one colour each | light blue = planes, grey = neither")
    log(f"  total {time.time() - t0:.0f}s -> {out}")
    (out / "report.txt").write_text("\n".join(rep) + "\n")


if __name__ == "__main__":
    main()
