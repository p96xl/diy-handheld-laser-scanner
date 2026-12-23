"""Compare a scanned cloud with the reference STL and measure systematic distortion.

1. crop the cloud to the part (drop the table)
2. rigid fit (point-to-plane ICP)          -> residual = real shape error
3. affine fit (12 params, point-to-plane)  -> per-axis scale + shear ("skew")
   decomposed as A = R @ K, K upper-triangular: diag(K) = scales, off-diagonals = shears.

The affine A, t can be applied to future scans as a first-order correction. Real fix is
better calibration (the affine only absorbs *global linear* error) - see README.
On real hardware use a reference whose true shape you know (gauge blocks, a machined
part, or a print you've measured); a printed Benchy is not its STL to 0.1 mm.
"""
import json
from pathlib import Path

import numpy as np
import open3d as o3d


def _stats(d):
    d = np.abs(d)
    return dict(mean=float(d.mean()), rms=float(np.sqrt((d ** 2).mean())), p95=float(np.percentile(d, 95)),
                within_0p3=float((d <= 0.3).mean()))


class MeshRef:
    def __init__(self, mesh):
        self.rc = o3d.t.geometry.RaycastingScene()
        self.rc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))

    def closest(self, P):
        ans = self.rc.compute_closest_points(o3d.core.Tensor(P.astype(np.float32)))
        Q = ans["points"].numpy().astype(np.float64)
        N = np.nan_to_num(ans["primitive_normals"].numpy().astype(np.float64))
        return Q, N


def fit(P, ref, affine, iters=60, k=0.25, gate=3.0):
    """Point-to-plane fit of x -> A x + t (A rotation if not affine).

    Robust: points further than `gate` mm from the surface are ignored, the rest are
    Huber-weighted (k mm) so a few wrong-plane points can't drag the fit.
    """
    A, t = np.eye(3), np.zeros(3)
    c = P.mean(0)  # work around the centroid: keeps the affine well conditioned
    Pc = P - c
    for _ in range(iters):
        X = Pc @ A.T + t + c
        Q, N = ref.closest(X)
        r = np.einsum("ij,ij->i", X - Q, N)
        dist = np.linalg.norm(X - Q, axis=1)
        keep = dist < gate
        w = np.sqrt(np.where(np.abs(r) <= k, 1.0, k / np.maximum(np.abs(r), 1e-9)))[keep]
        Xk, Nk, rk = (X[keep] - c), N[keep] * w[:, None], r[keep] * w
        if affine:
            # d(r)/d(dA_ij) = n_i x_j, d(r)/d(dt) = n : solve for incremental affine
            J = np.concatenate([(Nk[:, :, None] * Xk[:, None, :]).reshape(len(Xk), 9), Nk], 1)
        else:
            J = np.concatenate([np.cross(Xk, Nk), Nk], 1)  # small rotation w, translation
        dx = np.linalg.lstsq(J, -rk, rcond=None)[0]
        if affine:
            dA = np.eye(3) + dx[:9].reshape(3, 3)
            dt = dx[9:]
        else:
            w = dx[:3]
            import cv2
            dA = cv2.Rodrigues(w.reshape(3, 1))[0]
            dt = dx[3:]
        A, t = dA @ A, dA @ t + dt
        if np.abs(dx).max() < 1e-9:
            break
    X = Pc @ A.T + t + c
    Q, N = ref.closest(X)
    # express as x -> A x + t' on the original coordinates
    return A, t + c - A @ c, np.einsum("ij,ij->i", X - Q, N)


def decompose(A):
    """A = R @ K (QR with positive diagonal). Returns scale per axis (%) and shear (deg)."""
    Q, K = np.linalg.qr(A)
    s = np.sign(np.diag(K))
    Q, K = Q * s, (K.T * s).T
    sx, sy, sz = np.diag(K)
    shear = dict(xy=np.degrees(np.arctan(K[0, 1] / sy)), xz=np.degrees(np.arctan(K[0, 2] / sz)),
                 yz=np.degrees(np.arctan(K[1, 2] / sz)))
    return dict(scale_pct=dict(x=100 * (sx - 1), y=100 * (sy - 1), z=100 * (sz - 1)),
                shear_deg={k: float(v) for k, v in shear.items()})


def compare(run, cloud="cloud.ply", recon_dir="recon", pad=5.0):
    run = Path(run)
    mesh = o3d.io.read_triangle_mesh(str(run / "part.ply"))
    mesh.remove_degenerate_triangles()  # zero-area faces have no normal (Benchy has some)
    mesh.remove_unreferenced_vertices()
    mesh.compute_triangle_normals()
    P = np.asarray(o3d.io.read_point_cloud(str(run / recon_dir / cloud)).points)
    bb = mesh.get_axis_aligned_bounding_box()
    lo, hi = bb.min_bound - pad, bb.max_bound + pad
    P = P[np.all((P >= lo) & (P <= hi), 1)]
    ref = MeshRef(mesh)
    # keep points closer to the part than to the table plane (z = 0)
    Qp, _ = ref.closest(P)
    P = P[np.linalg.norm(P - Qp, axis=1) < np.abs(P[:, 2])]
    if len(P) > 200000:
        P = P[np.random.default_rng(0).choice(len(P), 200000, replace=False)]
    Q, N = ref.closest(P)
    d_raw = np.einsum("ij,ij->i", P - Q, N)
    Ar, tr, d_rigid = fit(P, ref, affine=False)
    Aa, ta, d_aff = fit(P, ref, affine=True)
    rep = dict(points=int(len(P)),
               as_scanned=_stats(d_raw), after_rigid=_stats(d_rigid), after_affine=_stats(d_aff),
               rigid=dict(rot_deg=float(np.degrees(np.arccos(np.clip((np.trace(Ar) - 1) / 2, -1, 1)))),
                          shift_mm=tr.tolist()),
               affine=dict(A=Aa.tolist(), t=ta.tolist(), **decompose(Aa)),
               signed_bias_mm=float(np.median(d_rigid)))
    (run / recon_dir / "compare.json").write_text(json.dumps(rep, indent=1))
    return rep


def format_compare(r):
    f = lambda s: f"mean {s['mean']:.3f}  rms {s['rms']:.3f}  p95 {s['p95']:.3f}  <=0.3mm {100 * s['within_0p3']:.1f}%"
    a = r["affine"]
    sc, sh = a["scale_pct"], a["shear_deg"]
    return "\n".join([
        f"part points: {r['points']}",
        f"as scanned   : {f(r['as_scanned'])}",
        f"after rigid  : {f(r['after_rigid'])}   (moved {r['rigid']['rot_deg']:.3f} deg, "
        f"{np.linalg.norm(r['rigid']['shift_mm']):.3f} mm)",
        f"after affine : {f(r['after_affine'])}",
        f"scale error  : x {sc['x']:+.3f}%  y {sc['y']:+.3f}%  z {sc['z']:+.3f}%",
        f"skew (shear) : xy {sh['xy']:+.4f} deg  xz {sh['xz']:+.4f} deg  yz {sh['yz']:+.4f} deg",
        f"surface bias : {r['signed_bias_mm']:+.3f} mm (median signed; + = scan sits outside the part)",
    ])
