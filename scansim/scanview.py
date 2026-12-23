"""Look at a scan the way you would with real hardware: no STL, no error colours.

  plain cloud : grey points shaded by their own surface normals (estimated from the cloud)
  surface     : Poisson mesh built from the cloud alone (first step of reverse engineering)

Normals are oriented with the per-point "towards the scanner" vectors recon stores in cloud.ply.
Snapshots are rendered on the GPU (moderngl / EGL), falling back to a CPU point splat.
"""
from pathlib import Path

import cv2
import numpy as np
import open3d as o3d


def load_scan(recon_dir, voxel=0.0):
    pc = o3d.io.read_point_cloud(str(Path(recon_dir) / "cloud.ply"))
    view = np.asarray(pc.normals).copy() if pc.has_normals() else None
    pc.colors = o3d.utility.Vector3dVector(np.zeros((0, 3)))
    if voxel > 0:
        pc.normals = o3d.utility.Vector3dVector(np.zeros((0, 3)))
        if view is not None:
            pc.normals = o3d.utility.Vector3dVector(view)
        pc = pc.voxel_down_sample(voxel)
        view = np.asarray(pc.normals).copy() if pc.has_normals() else None
    pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=1.5, max_nn=30))
    n = np.asarray(pc.normals)
    if view is not None and len(view) == len(n):
        flip = np.einsum("ij,ij->i", n, view) < 0       # point the normal at the side it was seen from
        n[flip] *= -1
        pc.normals = o3d.utility.Vector3dVector(n)
    else:
        pc.orient_normals_consistent_tangent_plane(20)
    pc.paint_uniform_color([0.75, 0.75, 0.75])
    return pc


def surface(pc, depth=10, trim=0.04, max_gap=1.5):
    """Poisson mesh; vertices backed by few points (where Poisson invents surface) are trimmed."""
    mesh, dens = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(pc, depth=depth)
    dens = np.asarray(dens)
    mesh.remove_vertices_by_mask(dens < np.quantile(dens, trim))
    # Poisson closes the shape: also drop surface it made up far from any scan point
    from scipy.spatial import cKDTree
    d, _ = cKDTree(np.asarray(pc.points)).query(np.asarray(mesh.vertices))
    mesh.remove_vertices_by_mask(d > max_gap)
    mesh.compute_vertex_normals()
    mesh.paint_uniform_color([0.75, 0.75, 0.75])
    return mesh


# ---------------------------------------------------------------- snapshots (GPU)
_VS = """
#version 430
in vec3 in_pos; in vec3 in_nrm; in vec3 in_col;
uniform mat3 R; uniform vec3 lo; uniform vec3 hi;
out vec3 v_n; out vec3 v_c;
void main() {
    vec3 p = R * in_pos;
    vec3 a = R * lo, b = R * hi;
    vec3 mn = min(a, b), mx = max(a, b);
    gl_Position = vec4(2.0 * (p.xy - mn.xy) / (mx.xy - mn.xy) - 1.0, 1.0 - 2.0 * (p.z - mn.z) / (mx.z - mn.z), 1.0);
    gl_PointSize = 2.0;
    v_n = R * in_nrm;
    v_c = in_col;
}
"""
_FS = """
#version 430
in vec3 v_n; in vec3 v_c; out vec4 o;
void main() {
    vec3 n = normalize(v_n);
    if (n.z < 0.0) n = -n;          // two-sided: light whichever side faces the viewer
    float l = 0.25 + 0.75 * clamp(dot(n, normalize(vec3(-0.35, 0.45, 0.82))), 0.0, 1.0);
    o = vec4(v_c * l, 1.0);
}
"""
VIEWS = {  # rows: screen x, screen y, towards the viewer
    "top": np.array([[1, 0, 0], [0, 1, 0], [0, 0, 1]], float),
    "front": np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float),
    "side": np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]], float),
    "iso": None,
}


def _iso():
    from scipy.spatial.transform import Rotation
    return (Rotation.from_euler("x", -55, degrees=True) * Rotation.from_euler("z", 35, degrees=True)).as_matrix()


def render_views(geom, out_png, px_per_mm=6, pad=4, colors=None, title=""):
    """Top / front / side / iso images of a point cloud or mesh with normals, lit, on the GPU.
    colors: per point / per vertex RGB 0..1 (default light grey). Every view gets a scale bar; the
    header gives the title and the size of what is shown."""
    import moderngl
    is_mesh = isinstance(geom, o3d.geometry.TriangleMesh)
    if is_mesh:
        V, N, F = np.asarray(geom.vertices), np.asarray(geom.vertex_normals), np.asarray(geom.triangles)
        Cv = np.full((len(V), 3), 0.85) if colors is None else np.asarray(colors)
        data = np.concatenate([V[F].reshape(-1, 3), N[F].reshape(-1, 3), Cv[F].reshape(-1, 3)], 1)
    else:
        P = np.asarray(geom.points)
        Cv = np.full((len(P), 3), 0.85) if colors is None else np.asarray(colors)
        data = np.concatenate([P, np.asarray(geom.normals), Cv], 1)
    lo, hi = data[:, :3].min(0) - pad, data[:, :3].max(0) + pad
    ctx = moderngl.create_standalone_context(backend="egl", require=430)
    prog = ctx.program(vertex_shader=_VS, fragment_shader=_FS)
    vbo = ctx.buffer(data.astype("f4").tobytes())
    vao = ctx.vertex_array(prog, [(vbo, "3f 3f 3f", "in_pos", "in_nrm", "in_col")])
    imgs = []
    for name, R in VIEWS.items():
        R = _iso() if R is None else R
        c = np.array([[lo[0], lo[1], lo[2]], [hi[0], lo[1], lo[2]], [lo[0], hi[1], lo[2]], [lo[0], lo[1], hi[2]],
                      [hi[0], hi[1], lo[2]], [hi[0], lo[1], hi[2]], [lo[0], hi[1], hi[2]], [hi[0], hi[1], hi[2]]]) @ R.T
        mn, mx = c.min(0), c.max(0)
        W, H = int((mx[0] - mn[0]) * px_per_mm), int((mx[1] - mn[1]) * px_per_mm)
        fbo = ctx.framebuffer([ctx.renderbuffer((W, H), 4)], ctx.depth_renderbuffer((W, H)))
        fbo.use()
        ctx.viewport = (0, 0, W, H)
        fbo.clear(1, 1, 1, 1, depth=1.0)
        ctx.enable(moderngl.DEPTH_TEST | moderngl.PROGRAM_POINT_SIZE)
        prog["R"].write(R.astype("f4").T.tobytes())
        prog["lo"].value = tuple(map(float, (R.T @ mn)))   # corners of the rotated box, back in world
        prog["hi"].value = tuple(map(float, (R.T @ mx)))
        vao.render(moderngl.TRIANGLES if is_mesh else moderngl.POINTS)
        img = np.frombuffer(fbo.read(components=3), np.uint8).reshape(H, W, 3)[::-1].copy()
        cv2.putText(img, name, (6, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 2)
        _scale_bar(img, px_per_mm)
        imgs.append(img)
        fbo.release()
    ctx.release()
    top = np.concatenate([np.pad(i, ((0, max(x.shape[0] for x in imgs[:2]) - i.shape[0]), (0, 6), (0, 0)),
                                 constant_values=200) for i in imgs[:2]], 1)
    bot = np.concatenate([np.pad(i, ((0, max(x.shape[0] for x in imgs[2:]) - i.shape[0]), (0, 6), (0, 0)),
                                 constant_values=200) for i in imgs[2:]], 1)
    w = max(top.shape[1], bot.shape[1])
    pad_w = lambda a: np.pad(a, ((0, 6), (0, w - a.shape[1]), (0, 0)), constant_values=200)
    body = np.concatenate([pad_w(top), pad_w(bot)], 0)
    ext = data[:, :3].max(0) - data[:, :3].min(0)
    head = np.full((64, body.shape[1], 3), 255, np.uint8)
    cv2.putText(head, title or Path(out_png).stem, (8, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 2)
    cv2.putText(head, f"shown: {ext[0]:.1f} x {ext[1]:.1f} x {ext[2]:.1f} mm (x, y, z)", (8, 54),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (40, 40, 40), 2)
    cv2.imwrite(str(out_png), np.concatenate([head, body], 0))
    return out_png


def _scale_bar(img, px_per_mm):
    """A round-number bar about a fifth of the view wide, bottom left."""
    H, W = img.shape[:2]
    want = W / 5 / px_per_mm
    L = min((v for v in (0.5, 1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000) if v >= want * 0.6), default=2000)
    n = int(round(L * px_per_mm))
    x0, y0 = 12, H - 16
    cv2.rectangle(img, (x0, y0 - 6), (x0 + n, y0), (0, 0, 0), -1)
    lab = f"{L:g} mm"
    cv2.putText(img, lab, (x0, y0 - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2)


def _part_size(run):
    import json
    try:
        e = o3d.io.read_triangle_mesh(str(run / "part.ply")).get_axis_aligned_bounding_box().get_extent()
        return f" | part {e[0]:.0f} x {e[1]:.0f} x {e[2]:.0f} mm"
    except Exception:
        return ""


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(prog="sim shots", description="scan-only images (no STL): cloud + Poisson surface")
    ap.add_argument("run")
    ap.add_argument("--name", default="recon")
    ap.add_argument("--depth", type=int, default=10, help="Poisson octree depth (detail vs noise)")
    a = ap.parse_args(argv)
    d = Path(a.run) / a.name
    pc = load_scan(d)
    part = _part_size(Path(a.run))
    print(render_views(pc, d / "scan_cloud.png", title=f"{Path(a.run).name}: scan cloud (no STL){part}"))
    m = surface(pc, a.depth)
    o3d.io.write_triangle_mesh(str(d / "surface.ply"), m)
    print(d / "surface.ply")
    print(render_views(m, d / "scan_surface.png", title=f"{Path(a.run).name}: surface from the scan only{part}"))


if __name__ == "__main__":
    main()
