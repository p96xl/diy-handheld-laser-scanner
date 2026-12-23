"""Scene: the part, the table it sits on, and the retroreflective dots."""
import numpy as np
import open3d as o3d

PART, TABLE = 0, 1


def _box(w, d, h, at):
    m = o3d.geometry.TriangleMesh.create_box(w, d, h)
    return m.translate(at)


def builtin_test_block():
    """A test part with flats, a step, a cylinder, a dome and a slanted block (~200 x 100 x 60 mm)."""
    parts = [
        _box(160, 100, 30, (-90, -50, 0)),            # base
        _box(40, 100, 15, (70, -50, 0)),              # low step
    ]
    cyl = o3d.geometry.TriangleMesh.create_cylinder(radius=18, height=28, resolution=96, split=1)
    parts.append(cyl.translate((-55, 15, 30 + 14)))
    sph = o3d.geometry.TriangleMesh.create_sphere(radius=26, resolution=80)
    parts.append(sph.translate((25, 5, 30)))          # dome: lower half buried in the base
    wedge = o3d.geometry.TriangleMesh.create_box(45, 30, 25).translate((-22.5, -15, -12.5))
    R = o3d.geometry.get_rotation_matrix_from_xyz((np.radians(35), 0, 0))
    parts.append(wedge.rotate(R, center=(0, 0, 0)).translate((-20, -32, 34)))  # slanted block
    m = o3d.geometry.TriangleMesh()
    for p in parts:
        m += p
    return m


def load_part(cfg):
    spec = cfg["scene"]["mesh"]
    if spec == "builtin:test_block":
        m = builtin_test_block()
    else:
        m = o3d.io.read_triangle_mesh(spec)
        if len(m.triangles) == 0:
            raise SystemExit(f"could not read mesh {spec}")
        m.scale(cfg["scene"]["mesh_scale"], center=(0, 0, 0))
        bb = m.get_axis_aligned_bounding_box()
        c = bb.get_center()
        m.translate((-c[0], -c[1], -bb.min_bound[2]))  # centre on the table, sit at z = 0
    m.compute_triangle_normals()
    return m


def place_part(canon, rot_deg):
    """Turn the part (as loaded: centred, sitting on z = 0) by rot_deg = [rx, ry, rz] (degrees, about its
    own centre), then sit it back on the table. Returns (placed mesh, 4x4 pose canonical -> world)."""
    R = o3d.geometry.get_rotation_matrix_from_xyz(np.radians(np.asarray(rot_deg, float)))
    c = canon.get_axis_aligned_bounding_box().get_center()
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, c - R @ c
    m = o3d.geometry.TriangleMesh(canon).transform(T)
    bb = m.get_axis_aligned_bounding_box()
    c2 = bb.get_center()
    T2 = np.eye(4)
    T2[:3, 3] = (-c2[0], -c2[1], -bb.min_bound[2])
    m.transform(T2)
    m.compute_triangle_normals()
    return m, T2 @ T


def make_table(size, z=0.0):
    w, d = size
    m = o3d.geometry.TriangleMesh()
    m.vertices = o3d.utility.Vector3dVector(
        [[-w / 2, -d / 2, z], [w / 2, -d / 2, z], [w / 2, d / 2, z], [-w / 2, d / 2, z]])
    m.triangles = o3d.utility.Vector3iVector([[0, 1, 2], [0, 2, 3]])
    m.compute_triangle_normals()
    return m


class Scene:
    def __init__(self, part, table, dots, dot_normals, dot_radius, albedo, part_pose=None):
        self.part, self.table = part, table
        self.part_pose = np.eye(4) if part_pose is None else np.asarray(part_pose, float)  # loaded part -> world
        self.dots, self.dot_normals, self.dot_radius = dots, dot_normals, float(dot_radius)
        self.albedo = np.asarray(albedo, dtype=np.float32)  # indexed by geometry id
        T = o3d.t.geometry.TriangleMesh.from_legacy
        # render scene: part (id 0), table (id 1), retro dots as thin discs (id 2)
        self.rc = o3d.t.geometry.RaycastingScene()
        self.rc.add_triangles(T(part))
        self.rc.add_triangles(T(table))
        if len(dots):
            self.rc.add_triangles(T(dot_discs(dots, dot_normals, self.dot_radius)))
        # surface-only scenes for evaluation / visibility tests
        self.surf_rc = o3d.t.geometry.RaycastingScene()
        self.surf_rc.add_triangles(T(part))
        self.surf_rc.add_triangles(T(table))
        self.part_rc = o3d.t.geometry.RaycastingScene()
        self.part_rc.add_triangles(T(part))

    def cast(self, origins, dirs):
        """Returns t_hit (inf = miss), geometry id (0 part, 1 table, 2 dot), face normals."""
        rays = np.empty((len(dirs), 6), np.float32)
        rays[:, :3] = origins
        rays[:, 3:] = dirs
        ans = self.rc.cast_rays(o3d.core.Tensor(rays))
        return (ans["t_hit"].numpy(), ans["geometry_ids"].numpy(), ans["primitive_normals"].numpy())

    def distance(self, pts):
        """Unsigned distance from points to the scene surface (part + table)."""
        q = o3d.core.Tensor(np.asarray(pts, dtype=np.float32))
        return self.surf_rc.compute_distance(q).numpy()

    def save(self, outdir):
        o3d.io.write_triangle_mesh(str(outdir / "part.ply"), self.part)
        o3d.io.write_triangle_mesh(str(outdir / "table.ply"), self.table)
        np.savetxt(outdir / "part_pose.txt", self.part_pose)   # the STL as loaded -> this run's world
        np.savez(outdir / "dots.npz", centers=self.dots, normals=self.dot_normals, radius=self.dot_radius,
                 albedo=self.albedo)

    @classmethod
    def load(cls, outdir):
        part = o3d.io.read_triangle_mesh(str(outdir / "part.ply"))
        table = o3d.io.read_triangle_mesh(str(outdir / "table.ply"))
        part.compute_triangle_normals()
        table.compute_triangle_normals()
        d = np.load(outdir / "dots.npz")
        pose = np.loadtxt(outdir / "part_pose.txt") if (outdir / "part_pose.txt").exists() else None
        return cls(part, table, d["centers"], d["normals"], float(d["radius"]), d["albedo"], pose)

    def visible_part_samples(self, n=20000, seed=0):
        """Points on the part's outer surface (for coverage). Skips buried faces and the underside."""
        pcd = self.part.sample_points_uniformly(n * 3)
        pts = np.asarray(pcd.points)
        cl = self.part_rc.compute_closest_points(o3d.core.Tensor(pts.astype(np.float32)))
        nrm = cl["primitive_normals"].numpy()
        keep = _escapes(self.surf_rc, pts, nrm) & (nrm[:, 2] > -0.5)
        return pts[keep][:n]


def dot_discs(centers, normals, radius, segs=20, lift=0.02):
    """Flat discs (sticker dots) sitting `lift` mm above the surface."""
    verts, tris = [], []
    ang = np.linspace(0, 2 * np.pi, segs, endpoint=False)
    for c, n in zip(centers, normals):
        n = n / np.linalg.norm(n)
        a = np.array([1.0, 0, 0]) if abs(n[0]) < 0.9 else np.array([0, 1.0, 0])
        u = np.cross(n, a)
        u /= np.linalg.norm(u)
        v = np.cross(n, u)
        base = len(verts)
        c = c + n * lift
        verts.append(c)
        verts += list(c + radius * (np.cos(ang)[:, None] * u + np.sin(ang)[:, None] * v))
        for i in range(segs):
            tris.append([base, base + 1 + i, base + 1 + (i + 1) % segs])
    m = o3d.geometry.TriangleMesh()
    m.vertices = o3d.utility.Vector3dVector(np.array(verts))
    m.triangles = o3d.utility.Vector3iVector(np.array(tris))
    m.compute_triangle_normals()
    return m


def _flat_under_disc(rc, pts, normals, radius, tol, rings=(0.5, 1.0), segs=12):
    """True where the surface under a whole sticker of `radius` stays within `tol` mm of the
    sticker's plane, i.e. a flat spot. A flat disc on a curve or an edge is partly buried or
    hangs off, which shifts its seen centre: real advice is the same, put dots on flat areas."""
    if tol is None or tol <= 0 or len(pts) == 0:
        return np.ones(len(pts), bool)
    ok = np.ones(len(pts), bool)
    ang = np.linspace(0, 2 * np.pi, segs, endpoint=False)
    for i, (c, n) in enumerate(zip(pts, normals)):
        n = n / np.linalg.norm(n)
        a = np.array([1.0, 0, 0]) if abs(n[0]) < 0.9 else np.array([0, 1.0, 0])
        u = np.cross(n, a); u /= np.linalg.norm(u)
        v = np.cross(n, u)
        q = np.concatenate([c + rr * radius * (np.cos(ang)[:, None] * u + np.sin(ang)[:, None] * v)
                            for rr in rings])
        o = q + n * 3.0                                  # look straight down onto the sticker spot
        rays = np.concatenate([o, np.tile(-n, (len(o), 1))], 1).astype(np.float32)
        t = rc.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
        ok[i] = np.all(np.isfinite(t)) and np.all(np.abs(t - 3.0) <= tol)
    return ok


def _escapes(rc, pts, normals, eps=0.3):
    """True where a ray leaving the surface along its normal hits nothing (= outer surface)."""
    o = pts + normals * eps
    rays = np.concatenate([o, normals], axis=1).astype(np.float32)
    t = rc.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
    return ~np.isfinite(t)


def build_scene(cfg, rng):
    sc = cfg["scene"]
    canon = load_part(cfg)
    part, pose = place_part(canon, sc.get("mesh_rotation_deg") or [0, 0, 0])
    # table at least the part's footprint plus a margin (big parts get a big table)
    ext = part.get_axis_aligned_bounding_box().get_extent()
    pad = max(60.0, 0.25 * float(max(ext)))
    tsize = [max(float(sc["table_size_mm"][0]), ext[0] + 2 * pad), max(float(sc["table_size_mm"][1]), ext[1] + 2 * pad)]
    table = make_table(tsize)
    dcfg = sc["dots"]
    r = dcfg["diameter_mm"] / 2
    tmp = Scene(part, table, np.zeros((0, 3)), np.zeros((0, 3)), r, [1, 1])

    dots, normals = [], []
    bb = part.get_axis_aligned_bounding_box()
    if dcfg["on_table"]:
        s = dcfg["table_spacing_mm"]
        w, d = tsize
        xs = np.arange(-w / 2 + s / 2, w / 2, s)
        ys = np.arange(-d / 2 + s / 2, d / 2, s)
        gx, gy = np.meshgrid(xs, ys)
        p = np.stack([gx.ravel(), gy.ravel()], 1) + rng.uniform(-0.3, 0.3, (gx.size, 2)) * s
        lo, hi = bb.min_bound[:2] - 8, bb.max_bound[:2] + 8
        outside = ~np.all((p > lo) & (p < hi), axis=1)
        inside_table = np.all(np.abs(p) < np.array([w / 2, d / 2]) - r, axis=1)
        p = p[outside & inside_table]
        dots.append(np.concatenate([p, np.zeros((len(p), 1))], 1))
        normals.append(np.tile([0, 0, 1.0], (len(p), 1)))
    if dcfg["on_part"] and dcfg.get("all_sides"):
        # stickers stay on the part when you turn it: place them all over the part as loaded (same dots
        # for every orientation, from the seed alone), then carry them with the part's pose
        cp, cn = _part_dots(canon, dcfg, r, cfg["seed"])
        cp = cp @ pose[:3, :3].T + pose[:3, 3]
        cn = cn @ pose[:3, :3].T
        on_table = (cp[:, 2] < 0.5) & (cn[:, 2] < -0.5)          # face resting on the table: buried
        dots.append(cp[~on_table])
        normals.append(cn[~on_table])
    elif dcfg["on_part"]:
        s = dcfg["part_spacing_mm"]
        o3d.utility.random.seed(int(cfg["seed"]))       # Poisson-disk sampling: same dots every run
        area = part.get_surface_area()
        n = max(int(area / (s * s)), 4)
        pcd = part.sample_points_poisson_disk(n * 2)
        pts = np.asarray(pcd.points)
        cl = tmp.part_rc.compute_closest_points(o3d.core.Tensor(pts.astype(np.float32)))
        nrm = cl["primitive_normals"].numpy().astype(np.float64)
        keep = _escapes(tmp.surf_rc, pts, nrm) & (nrm[:, 2] > -0.3)
        keep &= _flat_under_disc(tmp.part_rc, pts, nrm, r, dcfg.get("flat_tol_mm", 0.2))
        pts, nrm = pts[keep], nrm[keep]
        # thin to the requested spacing
        chosen = []
        for i in rng.permutation(len(pts)):
            if all(np.linalg.norm(pts[i] - pts[j]) >= s for j in chosen):
                chosen.append(i)
        dots.append(pts[chosen])
        normals.append(nrm[chosen])
    dots = np.concatenate(dots) if dots else np.zeros((0, 3))
    normals = np.concatenate(normals) if normals else np.zeros((0, 3))
    return Scene(part, table, dots, normals, r, [sc["part_albedo"], sc["table_albedo"]], pose)


def _part_dots(part, dcfg, r, seed):
    """Dots on every outer, flat-enough spot of the part (any side), thinned to part_spacing_mm."""
    rng = np.random.default_rng([seed, 4242])
    o3d.utility.random.seed(int(seed) + 4242)
    rc = o3d.t.geometry.RaycastingScene()
    rc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(part))
    s = dcfg["part_spacing_mm"]
    n = max(int(part.get_surface_area() / (s * s)), 4)
    pts = np.asarray(part.sample_points_poisson_disk(n * 2).points)
    nrm = rc.compute_closest_points(o3d.core.Tensor(pts.astype(np.float32)))["primitive_normals"].numpy().astype(np.float64)
    keep = _escapes(rc, pts, nrm) & _flat_under_disc(rc, pts, nrm, r, dcfg.get("flat_tol_mm", 0.2))
    pts, nrm = pts[keep], nrm[keep]
    chosen, grid = [], {}                                     # greedy min-spacing thinning, hashed grid
    for i in rng.permutation(len(pts)):
        c = tuple(np.floor(pts[i] / s).astype(int))
        near = [j for dx in (-1, 0, 1) for dy in (-1, 0, 1) for dz in (-1, 0, 1)
                for j in grid.get((c[0] + dx, c[1] + dy, c[2] + dz), ())]
        if all(np.linalg.norm(pts[i] - pts[j]) >= s for j in near):
            chosen.append(i)
            grid.setdefault(c, []).append(i)
    return pts[chosen], nrm[chosen]
