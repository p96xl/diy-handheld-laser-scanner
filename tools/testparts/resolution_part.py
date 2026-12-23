# Synthetic resolution test part (exact geometry, mm, z up from 0) -> STL, built with exact booleans (manifold3d).
#   row 1 (y=7):   blind holes  d = 1, 2, 3, 4 mm, 6 mm deep
#   row 2 (y=17):  raised pads  h = 0.2, 0.5, 1.0, 2.0 mm (8 x 6 mm)
#   row 3 (y=28):  ribs 5 mm tall, w = 0.5, 1.0, 2.0 mm  +  slot 2 mm wide, 6 mm deep
import sys, json, numpy as np, open3d as o3d
from manifold3d import Manifold

L, W, H = 50.0, 34.0, 12.0
HOLES = [(8, 1.0), (18, 2.0), (29, 3.0), (41, 4.0)]; HY, HD = 7.0, 6.0
PADS = [(8, 0.2), (18, 0.5), (29, 1.0), (41, 2.0)]; PY, PW, PL = 17.0, 6.0, 8.0
RIBS = [(7, 0.5), (14, 1.0), (22, 2.0)]; RY0, RY1, RH = 25.0, 31.0, 5.0
SLOT = (30.0, 46.0, 28.0, 2.0, 6.0)                 # x0, x1, y centre, width, depth

def box(lo, hi): return Manifold.cube(tuple(np.subtract(hi, lo))).translate(tuple(lo))
m = box((0, 0, 0), (L, W, H))
for x, h in PADS: m = m + box((x - PL/2, PY - PW/2, H - 1), (x + PL/2, PY + PW/2, H + h))
for x, w in RIBS: m = m + box((x - w/2, RY0, H - 1), (x + w/2, RY1, H + RH))
for x, d in HOLES: m = m - Manifold.cylinder(HD + 1, d / 2, d / 2, 128).translate((x, HY, H - HD))
x0, x1, yc, sw, sd = SLOT
m = m - box((x0, yc - sw/2, H - sd), (x1, yc + sw/2, H + 1))
mesh = m.to_mesh(); v = np.asarray(mesh.vert_properties)[:, :3]; f = np.asarray(mesh.tri_verts)
o = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(v), o3d.utility.Vector3iVector(f)); o.compute_vertex_normals()
o3d.io.write_triangle_mesh(sys.argv[1], o)
json.dump(dict(H=H, HOLES=HOLES, HY=HY, HD=HD, PADS=PADS, PY=PY, PW=PW, PL=PL, RIBS=RIBS, RY=[RY0, RY1], RH=RH, SLOT=SLOT),
          open(sys.argv[1].rsplit(".", 1)[0] + ".json", "w"))
print(len(f), "tris, bbox", v.min(0), v.max(0), "volume", m.volume())
