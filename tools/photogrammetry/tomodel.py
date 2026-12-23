# tsdf.ply (model units, board frame from frame.npz) -> board removed, x = long axis, z up, scaled so length = L mm
import sys, numpy as np, open3d as o3d
src, frame, out, Lmm = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4])
f = np.load(frame); n, d0 = f["n"], f["d0"]
M = o3d.io.read_triangle_mesh(src); V = np.asarray(M.vertices)
M.remove_vertices_by_mask(V @ n + d0 < 0.004); M.remove_unreferenced_vertices()
cl, cnt, _ = M.cluster_connected_triangles(); M.remove_triangles_by_mask(np.asarray(cl) != np.asarray(cnt).argmax()); M.remove_unreferenced_vertices()
V = np.asarray(M.vertices); e1 = np.cross(n, [1, 0, 0]); e1 /= np.linalg.norm(e1); e2 = np.cross(n, e1)
L = np.c_[V @ e1, V @ e2, V @ n + d0]; c = L[:, :2].mean(0); ax = np.linalg.eigh(np.cov((L[:, :2] - c).T))[1][:, -1]
xy = (L[:, :2] - c) @ np.array([[ax[0], ax[1]], [-ax[1], ax[0]]]).T
L = np.c_[xy, L[:, 2] - L[:, 2].min()]; L *= Lmm / np.ptp(L[:, 0])
M.vertices = o3d.utility.Vector3dVector(L); M.compute_vertex_normals()
o3d.io.write_triangle_mesh(out, M); print("extent mm", np.round(np.ptp(L, 0), 1), "tris", len(M.triangles))
