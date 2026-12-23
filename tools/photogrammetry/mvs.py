# Plane-sweep multi-view stereo on the undistorted COLMAP model, restricted to the object on the turntable,
# fused with a TSDF.  CPU/OpenCV (no CUDA here, so COLMAP's own patch-match isn't available).
import sys, time
from pathlib import Path
from multiprocessing import Pool
import numpy as np, cv2, pycolmap, open3d as o3d
cv2.setNumThreads(2)

U = Path(sys.argv[1])                     # undistorted workspace (images/, sparse/)
OUT = Path(sys.argv[2]); OUT.mkdir(exist_ok=True, parents=True)
import os
NPLANES, NNB, WIN = 192, 6, int(os.environ.get("MVS_WIN", 9))
MIN_SCORE = float(os.environ.get("MVS_MIN_SCORE", 0.6))

rec = pycolmap.Reconstruction(U / "sparse")
def pose(im):
    c = im.cam_from_world() if callable(im.cam_from_world) else im.cam_from_world
    return c.rotation.matrix(), np.asarray(c.translation)
ids = sorted(rec.images)
P = {}
for i in ids:
    im = rec.images[i]; R, t = pose(im)
    K = rec.cameras[im.camera_id].calibration_matrix()
    P[i] = (K, R, t, -R.T @ t, im.name)
C = np.array([P[i][3] for i in ids])

# --- board plane + object points
o3d.utility.random.seed(0)
X = np.array([p.xyz for p in rec.points3D.values()])
pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(X))
spread = np.median(np.linalg.norm(X - np.median(X, 0), axis=1))
pl, inl = pcd.segment_plane(spread * 0.01, 3, 2000)
n = np.array(pl[:3]); d0 = pl[3]
if np.median(C @ n + d0) < 0: n, d0 = -n, -d0
h = X @ n + d0
# object centre = point closest to all optical axes (every photo is aimed at the part)
A = np.zeros((3, 3)); bb = np.zeros(3)
for i in ids:
    K, R, t, c, _ = P[i]; v = R.T @ np.array([0, 0, 1.0]); M_ = np.eye(3) - np.outer(v, v); A += M_; bb += M_ @ c
ctr0 = np.linalg.solve(A, bb)
dist = np.median(np.linalg.norm(C - ctr0, axis=1))
near = np.linalg.norm(X - ctr0, axis=1) < 0.12 * dist
noise = np.percentile(np.abs(h[inl]), 90)
obj = X[near & (h > 3 * noise)]
lab = np.array(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(obj)).cluster_dbscan(dist * 0.004, 10))
obj = obj[lab == np.bincount(lab[lab >= 0]).argmax()]
lo, hi = np.percentile(obj, 0.2, 0), np.percentile(obj, 99.8, 0)
ctr = (lo + hi) / 2; rad = np.linalg.norm(hi - lo) / 2 * 1.15
print(f"cam dist {dist:.3f}, board noise {noise:.4f}, {len(X)} sparse pts, board inliers {len(inl)}, object pts {len(obj)}, object radius {rad:.3f} (model units), spread {spread:.3f}")
np.savez(OUT / "frame.npz", n=n, d0=d0, ctr=ctr, rad=rad)

# box corners of the object sphere (for depth range + ROI) incl. a bit of board under it
ext_ = (hi - lo) * 0.08
corn = np.array([[a, b, c] for a in (lo[0]-ext_[0], hi[0]+ext_[0]) for b in (lo[1]-ext_[1], hi[1]+ext_[1]) for c in (lo[2]-ext_[2], hi[2]+ext_[2])])
np.savez(OUT / "frame.npz", n=n, d0=d0, ctr=ctr, rad=rad, lo=lo, hi=hi)

def neighbours(i):
    ci = P[i][3]; vi = ctr - ci; vi /= np.linalg.norm(vi)
    out = []
    for j in ids:
        if j == i: continue
        vj = ctr - P[j][3]; vj /= np.linalg.norm(vj)
        a = np.degrees(np.arccos(np.clip(vi @ vj, -1, 1)))
        if 4 < a < 25: out.append((abs(a - 10), j))
    return [j for _, j in sorted(out)[:NNB]]

def load(name):
    return cv2.imread(str(U / "images" / name), cv2.IMREAD_GRAYSCALE).astype(np.float32) / 255

def depthmap(i):
    K, R, t, c, name = P[i]
    pc = (R @ corn.T).T + t; z = pc[:, 2]
    uv = (K @ pc.T).T; uv = uv[:, :2] / uv[:, 2:]
    ref = load(name); H_, W_ = ref.shape
    x0, y0 = np.clip(uv.min(0).astype(int), 0, [W_ - 1, H_ - 1]); x1, y1 = np.clip(uv.max(0).astype(int) + 1, 0, [W_, H_])
    roi = ref[y0:y1, x0:x1]; rh, rw = roi.shape
    zmin, zmax = z.min(), z.max()
    inv = np.linspace(1 / zmax, 1 / zmin, NPLANES)                 # planes uniform in inverse depth
    def stats(a):
        m = cv2.blur(a, (WIN, WIN)); s = cv2.blur(a * a, (WIN, WIN)) - m * m
        return m, np.sqrt(np.maximum(s, 1e-6))
    mr, sr = stats(roi)
    T = np.array([[1, 0, x0], [0, 1, y0], [0, 0, 1]], float)      # roi px -> ref px
    Kinv = np.linalg.inv(K)
    nb = neighbours(i)
    imgs = [load(P[j][4]) for j in nb]
    rel = []
    for j in nb:
        Kj, Rj, tj, _, _ = P[j]; Rrel = Rj @ R.T; rel.append((Kj, Rrel, tj - Rrel @ t))
    kk = max(2, len(nb) // 2)
    agg = np.empty((NPLANES, rh, rw), np.float32)
    nf = np.array([0, 0, 1.0])
    for p_, iz in enumerate(inv):
        cs = np.empty((len(nb), rh, rw), np.float32)
        for k, (Kj, Rrel, trel) in enumerate(rel):
            Hm = Kj @ (Rrel + np.outer(trel, nf) * iz) @ Kinv @ T   # roi px -> neighbour px  (plane z = 1/iz)
            w = cv2.warpPerspective(imgs[k], Hm, (rw, rh), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderValue=-1)
            mw, sw = stats(w)
            ncc = (cv2.blur(roi * w, (WIN, WIN)) - mr * mw) / (sr * sw)
            ncc[(w < 0) | (sw < 0.004) | (sr < 0.004)] = -1
            cs[k] = ncc
        agg[p_] = -np.sort(-cs, axis=0)[:kk].mean(0)
    # aggregate: mean of best half of neighbours
    best = agg.argmax(0); score = np.take_along_axis(agg, best[None], 0)[0]
    b = np.clip(best, 1, NPLANES - 2)
    c0 = np.take_along_axis(agg, (b - 1)[None], 0)[0]; c1 = np.take_along_axis(agg, b[None], 0)[0]; c2 = np.take_along_axis(agg, (b + 1)[None], 0)[0]
    den = c0 - 2 * c1 + c2; off = np.where(den < -1e-6, 0.5 * (c0 - c2) / den, 0)
    izv = np.interp(b + np.clip(off, -0.5, 0.5), np.arange(NPLANES), inv)
    depth = (1 / izv).astype(np.float32)
    good = (score > 0.6) & (best > 0) & (best < NPLANES - 1)
    full = np.zeros((H_, W_), np.float32); full[y0:y1, x0:x1] = np.where(good, depth, 0)
    np.save(OUT / f"depth_{i}.npy", full[y0:y1, x0:x1]); np.save(OUT / f"roi_{i}.npy", np.array([x0, y0, x1, y1]))
    return i, good.mean()

def fuse(t0):
    # fusion: consistency is left to the TSDF; voxel ~ object radius / 400
    vox = rad / 400
    tsdf = o3d.pipelines.integration.ScalableTSDFVolume(voxel_length=vox, sdf_trunc=vox * 5,
                                                        color_type=o3d.pipelines.integration.TSDFVolumeColorType.Gray32)
    for i in ids:
        K, R, t, c, name = P[i]
        x0, y0, x1, y1 = np.load(OUT / f"roi_{i}.npy"); d = np.load(OUT / f"depth_{i}.npy")
        g = cv2.imread(str(U / "images" / name), cv2.IMREAD_GRAYSCALE)[y0:y1, x0:x1]
        Kc = K.copy(); Kc[0, 2] -= x0; Kc[1, 2] -= y0
        yy, xx = np.nonzero(d > 0); z = d[yy, xx]
        pc = np.linalg.inv(Kc) @ np.vstack([xx * z, yy * z, z]); pw = (R.T @ (pc - t[:, None])).T
        lo2, hi2 = lo - ext_ * 0.5, hi + ext_ * 0.5
        ok = np.all((pw > lo2) & (pw < hi2), 1) & (pw @ n + d0 > -2 * noise)
        d = d.copy(); d[yy[~ok], xx[~ok]] = 0
        intr = o3d.camera.PinholeCameraIntrinsic(x1 - x0, y1 - y0, Kc[0, 0], Kc[1, 1], Kc[0, 2], Kc[1, 2])
        ext = np.eye(4); ext[:3, :3] = R; ext[:3, 3] = t
        rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(
            o3d.geometry.Image(np.ascontiguousarray(np.dstack([g] * 3))), o3d.geometry.Image(np.ascontiguousarray(d)),
            depth_scale=1.0, depth_trunc=1e9, convert_rgb_to_intensity=True)
        tsdf.integrate(rgbd, intr, ext)
    m = tsdf.extract_triangle_mesh(); m.compute_vertex_normals()
    o3d.io.write_triangle_mesh(str(OUT / "tsdf.ply"), m)
    print("mesh", len(m.triangles), "tris", f"{time.time()-t0:.0f}s")

if __name__ == "__main__":
    t0 = time.time()
    todo = [i for i in ids if not (OUT / f"depth_{i}.npy").exists()]
    with Pool(8) as p:
        for k, (i, g) in enumerate(p.imap_unordered(depthmap, todo)):
            if k % 20 == 0: print(f"  depth {k}/{len(todo)}  valid {g:.2f}  {time.time()-t0:.0f}s", flush=True)
    fuse(t0)
