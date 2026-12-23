# GPU (OpenGL 4.3 compute, moderngl/EGL) version of mvs.depthmap: same plane sweep, same NCC + best-half
# aggregation + parabola refinement, same outputs (depth_<id>.npy / roi_<id>.npy), then mvs.fuse().
#   python gpu_mvs.py <undistorted workspace> <out dir> [--check ID]
import sys, time, os
import numpy as np, moderngl
import mvs                                   # loads the model, object box, neighbours, fuse()
from mvs import P, ids, corn, NPLANES, WIN, OUT, load, neighbours, MIN_SCORE

LX = LY = 16
HDR = f"#version 430\nlayout(local_size_x={LX}, local_size_y={LY}) in;\n"

# 1) warp neighbour k through homography H (roi px -> neighbour px), write (w, w^2, ref*w, valid)
WARP = HDR + """
uniform sampler2D nb; uniform sampler2D ref; uniform mat3 H; uniform ivec2 nbsize;
layout(rgba32f, binding=0) writeonly uniform image2D prod;
void main() {
  ivec2 p = ivec2(gl_GlobalInvocationID.xy); ivec2 sz = imageSize(prod);
  if (p.x >= sz.x || p.y >= sz.y) return;
  vec3 q = H * vec3(p, 1.0); vec2 s = q.xy / q.z;
  float r = texelFetch(ref, p, 0).r;
  if (q.z <= 0.0 || s.x < 0.0 || s.y < 0.0 || s.x > float(nbsize.x - 1) || s.y > float(nbsize.y - 1)) {
    imageStore(prod, p, vec4(0.0)); return; }
  float w = texture(nb, (s + 0.5) / vec2(nbsize)).r;
  imageStore(prod, p, vec4(w, w * w, r * w, 1.0));
}"""
# 2) horizontal box sum
HBOX = HDR + f"""
layout(rgba32f, binding=0) readonly uniform image2D src;
layout(rgba32f, binding=1) writeonly uniform image2D dst;
void main() {{
  ivec2 p = ivec2(gl_GlobalInvocationID.xy); ivec2 sz = imageSize(src);
  if (p.x >= sz.x || p.y >= sz.y) return;
  vec4 a = vec4(0.0);
  for (int d = -{WIN // 2}; d <= {WIN // 2}; d++) {{ int x = p.x + d; if (x >= 0 && x < sz.x) a += imageLoad(src, ivec2(x, p.y)); }}
  imageStore(dst, p, a);
}}"""
# 3) vertical box sum -> NCC for neighbour k (layer k)
VNCC = HDR + f"""
layout(rgba32f, binding=1) readonly uniform image2D src;
layout(rg32f,  binding=2) readonly uniform image2D rstat;      // ref window mean, std
layout(r32f,   binding=3) writeonly uniform image2DArray ncc;
uniform int k;
void main() {{
  ivec2 p = ivec2(gl_GlobalInvocationID.xy); ivec2 sz = imageSize(src);
  if (p.x >= sz.x || p.y >= sz.y) return;
  vec4 a = vec4(0.0);
  for (int d = -{WIN // 2}; d <= {WIN // 2}; d++) {{ int y = p.y + d; if (y >= 0 && y < sz.y) a += imageLoad(src, ivec2(p.x, y)); }}
  const float n = {float(WIN * WIN)};
  vec2 rs = imageLoad(rstat, p).rg;
  float v = -1.0;
  if (a.w > n - 0.5) {{
    float mw = a.x / n; float sw = sqrt(max(a.y / n - mw * mw, 1e-6));
    if (sw >= 0.004 && rs.y >= 0.004) v = (a.z / n - rs.x * mw) / (rs.y * sw);
  }}
  imageStore(ncc, ivec3(p, k), vec4(v));
}}"""
# 4) aggregate (mean of best kk of nk) and update running argmax state for plane `plane`
AGG = HDR + """
layout(r32f,    binding=3) readonly uniform image2DArray ncc;
layout(rgba32f, binding=4) uniform image2D state;   // best score, best plane, score before best, score after best
layout(r32f,    binding=5) uniform image2D last;
uniform int nk; uniform int kk; uniform int plane;
void main() {
  ivec2 p = ivec2(gl_GlobalInvocationID.xy); ivec2 sz = imageSize(state);
  if (p.x >= sz.x || p.y >= sz.y) return;
  float c[8];
  for (int i = 0; i < nk; i++) c[i] = imageLoad(ncc, ivec3(p, i)).r;
  for (int i = 1; i < nk; i++) { float v = c[i]; int j = i - 1; while (j >= 0 && c[j] < v) { c[j + 1] = c[j]; j--; } c[j + 1] = v; }
  float s = 0.0; for (int i = 0; i < kk; i++) s += c[i]; s /= float(kk);
  vec4 st = imageLoad(state, p); float l = imageLoad(last, p).r;
  if (plane == 0) { st = vec4(s, 0.0, -1.0, -1.0); }
  else if (s > st.x) { st = vec4(s, float(plane), l, -1.0); }
  else if (int(st.y + 0.5) == plane - 1) { st.w = s; }
  imageStore(state, p, st); imageStore(last, p, vec4(s));
}"""

FUSE = """#version 430
layout(local_size_x=8, local_size_y=8, local_size_z=8) in;
layout(rg32f, binding=0) uniform image3D vol;        // sum of truncated sdf, weight
uniform sampler2D dep; uniform mat3 R; uniform vec3 t; uniform vec4 kc; uniform ivec2 dsz;
uniform vec3 org; uniform float vox; uniform float trunc;
void main() {
  ivec3 v = ivec3(gl_GlobalInvocationID); ivec3 sz = imageSize(vol);
  if (any(greaterThanEqual(v, sz))) return;
  vec3 pw = org + (vec3(v) + 0.5) * vox;
  vec3 pc = R * pw + t; if (pc.z <= 0.0) return;
  vec2 uv = vec2(kc.x * pc.x / pc.z + kc.z, kc.y * pc.y / pc.z + kc.w);
  ivec2 px = ivec2(floor(uv + 0.5));
  if (px.x < 0 || px.y < 0 || px.x >= dsz.x || px.y >= dsz.y) return;
  float d = texelFetch(dep, px, 0).r; if (d <= 0.0) return;
  float sdf = (d - pc.z) * length(pc) / pc.z;             // along the ray
  if (sdf < -trunc) return;
  vec2 a = imageLoad(vol, v).rg;
  imageStore(vol, v, vec4(a.x + min(1.0, sdf / trunc), a.y + 1.0, 0, 0));
}"""

def gpu_fuse(sw, t0, res=640, trunc_vox=5, min_w=3):
    from skimage.measure import marching_cubes
    import open3d as o3d, cv2
    lo2, hi2 = mvs.lo - mvs.ext_ * 0.5, mvs.hi + mvs.ext_ * 0.5
    vox = float((hi2 - lo2).max() / res); dims = tuple(int(x) for x in np.ceil((hi2 - lo2) / vox))
    ctx = sw.ctx; prog = ctx.compute_shader(FUSE)
    vol = ctx.texture3d(dims, 2, dtype="f4"); vol.write(np.zeros(dims[::-1] + (2,), np.float32).tobytes())
    vol.bind_to_image(0, read=True, write=True)
    prog["org"] = tuple(float(x) for x in lo2); prog["vox"] = vox; prog["trunc"] = vox * trunc_vox; prog["dep"] = 0
    g = [(n_ + 7) // 8 for n_ in dims]
    for i in ids:
        K, R, t, c, name = P[i]
        x0, y0, x1, y1 = np.load(OUT / f"roi_{i}.npy"); d = np.load(OUT / f"depth_{i}.npy").astype(np.float32)
        Kc = K.copy(); Kc[0, 2] -= x0; Kc[1, 2] -= y0
        yy, xx = np.nonzero(d > 0); z = d[yy, xx]
        pc = np.linalg.inv(Kc) @ np.vstack([xx * z, yy * z, z]); pw = (R.T @ (pc - t[:, None])).T
        ok = np.all((pw > lo2) & (pw < hi2), 1) & (pw @ mvs.n + mvs.d0 > -2 * mvs.noise)
        d[yy[~ok], xx[~ok]] = 0
        tex = ctx.texture(d.shape[::-1], 1, np.ascontiguousarray(d).tobytes(), dtype="f4")
        tex.filter = (moderngl.NEAREST, moderngl.NEAREST); tex.use(0)
        prog["R"].write(R.T.astype("f4").tobytes()); prog["t"] = tuple(float(x) for x in t)
        prog["kc"] = (float(Kc[0, 0]), float(Kc[1, 1]), float(Kc[0, 2]), float(Kc[1, 2])); prog["dsz"] = tex.size
        prog.run(*g); ctx.memory_barrier(); tex.release()
    a = np.frombuffer(vol.read(), np.float32).reshape(dims[2], dims[1], dims[0], 2); vol.release()
    w = a[..., 1]; f = np.where(w > 0, a[..., 0] / np.maximum(w, 1), 1.0)
    f = np.ascontiguousarray(f.transpose(2, 1, 0)); m = np.ascontiguousarray((w >= min_w).transpose(2, 1, 0))
    print(f"  volume {dims} vox {vox:.5f}, {m.mean()*100:.1f}% observed  {time.time()-t0:.0f}s", flush=True)
    V, F, _, _ = marching_cubes(f, 0.0, mask=m)
    V = lo2 + (V + 0.5) * vox
    M = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(V), o3d.utility.Vector3iVector(F[:, ::-1].copy()))
    cl, cnt, _ = M.cluster_connected_triangles(); cl = np.asarray(cl); cnt = np.asarray(cnt)
    M.remove_triangles_by_mask(cl != cnt.argmax()); M.remove_unreferenced_vertices(); M.compute_vertex_normals()
    o3d.io.write_triangle_mesh(str(OUT / "tsdf.ply"), M)
    print("mesh", len(M.triangles), "tris (largest piece)", f"{time.time()-t0:.0f}s")

class Sweeper:
    def __init__(self):
        self.ctx = moderngl.create_standalone_context(backend="egl", require=430)
        self.warp, self.hbox, self.vncc, self.agg = (self.ctx.compute_shader(s) for s in (WARP, HBOX, VNCC, AGG))
        print("GPU:", self.ctx.info["GL_RENDERER"])
        self.nbtex = {}

    def nb_texture(self, j):                       # neighbour images cached on the GPU (all ~291 fit easily)
        if j not in self.nbtex:
            im = load(P[j][4]); t = self.ctx.texture(im.shape[::-1], 1, im.tobytes(), dtype="f4")
            t.filter = (moderngl.LINEAR, moderngl.LINEAR); t.repeat_x = t.repeat_y = False
            self.nbtex[j] = t
        return self.nbtex[j]

    def depthmap(self, i):
        K, R, t, c, name = P[i]
        pc = (R @ corn.T).T + t; z = pc[:, 2]
        uv = (K @ pc.T).T; uv = uv[:, :2] / uv[:, 2:]
        ref = load(name); H_, W_ = ref.shape
        x0, y0 = np.clip(uv.min(0).astype(int), 0, [W_ - 1, H_ - 1]); x1, y1 = np.clip(uv.max(0).astype(int) + 1, 0, [W_, H_])
        roi = np.ascontiguousarray(ref[y0:y1, x0:x1]); rh, rw = roi.shape
        inv = np.linspace(1 / z.max(), 1 / z.min(), NPLANES)
        import cv2
        sr = np.sqrt(np.maximum(cv2.blur(roi * roi, (WIN, WIN)) - cv2.blur(roi, (WIN, WIN)) ** 2, 1e-6))
        mr = cv2.blur(roi, (WIN, WIN))                                   # ref window stats (cheap, CPU)
        T = np.array([[1, 0, x0], [0, 1, y0], [0, 0, 1]], float); Kinv = np.linalg.inv(K)
        nb = neighbours(i); nk = len(nb); kk = max(2, nk // 2)
        ctx = self.ctx; sz = (rw, rh)
        reft = ctx.texture(sz, 1, roi.tobytes(), dtype="f4")
        rst = ctx.texture(sz, 2, np.dstack([mr, sr]).astype(np.float32).tobytes(), dtype="f4")
        prod = ctx.texture(sz, 4, dtype="f4"); hs = ctx.texture(sz, 4, dtype="f4")
        ncc = ctx.texture_array((rw, rh, nk), 1, dtype="f4")
        state = ctx.texture(sz, 4, dtype="f4"); last = ctx.texture(sz, 1, dtype="f4")
        prod.bind_to_image(0, read=True, write=True); hs.bind_to_image(1, read=True, write=True)
        rst.bind_to_image(2, read=True, write=False); ncc.bind_to_image(3, read=True, write=True)
        state.bind_to_image(4, read=True, write=True); last.bind_to_image(5, read=True, write=True)
        reft.use(1); self.warp["ref"] = 1; self.warp["nb"] = 0
        gx, gy = (rw + LX - 1) // LX, (rh + LY - 1) // LY
        rel = []
        for j in nb:
            Kj, Rj, tj, _, _ = P[j]; Rrel = Rj @ R.T; rel.append((self.nb_texture(j), Kj, Rrel, tj - Rrel @ t))
        self.agg["nk"] = nk; self.agg["kk"] = kk
        # plane families: fronto-parallel (uniform in inverse depth) + parallel to the board (uniform in height),
        # so steep top faces get a matching plane too.  Plane: nc . X = 1/q in ref camera coords.
        fams = [(np.array([0, 0, 1.0]), inv)]
        if os.environ.get("MVS_BOARD_SWEEP", "1") == "1":
            nc = R @ mvs.n; s_ = pc @ nc
            fams.append((nc, 1 / np.linspace(s_.min(), s_.max(), NPLANES)))
        yy, xx = np.mgrid[0:rh, 0:rw]; rays = np.stack([xx, yy, np.ones_like(xx)], -1).astype(float) @ (Kinv @ T).T
        best_d = np.zeros((rh, rw), np.float32); best_s = np.full((rh, rw), -2, np.float32); best_ok = np.zeros((rh, rw), bool)
        for nf, qs in fams:
            for p_, q in enumerate(qs):
                for k, (tex, Kj, Rrel, trel) in enumerate(rel):
                    Hm = Kj @ (Rrel + np.outer(trel, nf) * q) @ Kinv @ T
                    tex.use(0)
                    self.warp["H"].write(Hm.T.astype("f4").tobytes())     # GLSL mat3 is column-major
                    self.warp["nbsize"] = tex.size
                    self.warp.run(gx, gy); ctx.memory_barrier()
                    self.hbox.run(gx, gy); ctx.memory_barrier()
                    self.vncc["k"] = k; self.vncc.run(gx, gy); ctx.memory_barrier()
                self.agg["plane"] = p_; self.agg.run(gx, gy); ctx.memory_barrier()
            st = np.frombuffer(state.read(), np.float32).reshape(rh, rw, 4)
            score, best = st[..., 0], np.rint(st[..., 1]).astype(int); c0, c2 = st[..., 2], st[..., 3]
            den = c0 - 2 * score + c2
            with np.errstate(divide="ignore", invalid="ignore"):
                off = np.where(den < -1e-6, 0.5 * (c0 - c2) / den, 0)
                qv = np.interp(best + np.clip(off, -0.5, 0.5), np.arange(NPLANES), qs)
                depth = (1 / (qv * (rays @ nf))).astype(np.float32)     # z of the ray hitting plane nf.X = 1/q
            ok = (score > MIN_SCORE) & (best > 0) & (best < NPLANES - 1) & (depth > 0)
            take = ok & (score > best_s)
            best_d[take] = depth[take]; best_s[take] = score[take]; best_ok |= ok
        for o in (reft, rst, prod, hs, ncc, state, last): o.release()
        good = best_ok
        out = np.where(good, best_d, 0).astype(np.float32)
        return out, np.array([x0, y0, x1, y1]), good.mean()

if __name__ == "__main__":
    sw = Sweeper()
    if "--fuse" in sys.argv:
        gpu_fuse(sw, time.time()); sys.exit()
    if "--check" in sys.argv:                       # compare one view against the CPU result
        i = int(sys.argv[sys.argv.index("--check") + 1])
        t = time.time(); d, roi, g = sw.depthmap(i); print(f"view {i}: {time.time()-t:.2f}s valid {g:.2f}")
        ref = np.load(OUT / f"depth_{i}.npy"); both = (ref > 0) & (d > 0)
        rel = np.abs(d[both] - ref[both]) / ref[both]
        print(f"  CPU valid {(ref>0).mean():.2f}  both {both.mean():.2f}  |rel diff| median {np.median(rel):.2e}  p95 {np.percentile(rel,95):.2e}")
        np.save(OUT.parent / f"gpu_check_{i}.npy", d)
        sys.exit()
    t0 = time.time()
    todo = [i for i in ids if not (OUT / f"depth_{i}.npy").exists()]
    for k, i in enumerate(todo):
        d, roi, g = sw.depthmap(i)
        np.save(OUT / f"depth_{i}.npy", d); np.save(OUT / f"roi_{i}.npy", roi)
        if k % 20 == 0: print(f"  depth {k}/{len(todo)}  valid {g:.2f}  {time.time()-t0:.0f}s", flush=True)
    gpu_fuse(sw, t0)
