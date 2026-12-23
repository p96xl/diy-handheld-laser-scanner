"""Surface-following scan path: works for any part size and any rig.

The old paths aim at the part's centre from a fixed distance, which only works when the whole part fits
comfortably in view. This one plans like a person scanning a big object:
  1. sample the outer surface, group it by which way it faces (26 directions) and into patches about
     half a field of view across,
  2. one viewpoint per patch: back off from the surface along its normal by the rig's standoff,
     tilted if needed so the line of sight is clear and the scanner stays above the table,
  3. order the viewpoints into a short tour (nearest neighbour + 2-opt),
  4. walk the tour at scanning speed, pushing the scanner out wherever a move between viewpoints
     would come too close to the part.
Everything is in units of the rig's field of view, so a 50 mm figure and a 2 m tank both get covered.
"""
import numpy as np
import open3d as o3d
from scipy.spatial.transform import Rotation, Slerp


def view_footprint_mm(cfg, standoff):
    """Smallest of: camera view width/height and laser line length, at the standoff."""
    cam, rig = cfg["camera"], cfg["rig"]
    sensor_w = cam["width"] * cam["pixel_um"] / 1000
    sensor_h = cam["height"] * cam["pixel_um"] / 1000
    w = standoff * sensor_w / cam["focal_mm"]
    h = standoff * sensor_h / cam["focal_mm"]
    line = 2 * standoff * np.tan(np.radians(rig["laser_fan_deg"] / 2))
    return float(min(w, h, line))


def _fib_dirs(n):
    i = np.arange(n) + 0.5
    phi = np.arccos(1 - 2 * i / n)
    th = np.pi * (1 + 5 ** 0.5) * i
    return np.stack([np.cos(th) * np.sin(phi), np.sin(th) * np.sin(phi), np.cos(phi)], 1)


def _frame(z, x_hint):
    """Rotation with columns x, y, z (z = viewing direction); x as close to x_hint as possible."""
    z = z / np.linalg.norm(z)
    x = x_hint - (x_hint @ z) * z
    if np.linalg.norm(x) < 1e-6:
        a = np.array([1.0, 0, 0]) if abs(z[0]) < 0.9 else np.array([0, 1.0, 0])
        x = a - (a @ z) * z
    x /= np.linalg.norm(x)
    return np.stack([x, np.cross(z, x), z], 1)


class CoverPath:
    def __init__(self, cfg, part, standoff, rng, log=None, dots=None, dot_normals=None):
        tc = cfg["trajectory"]
        self.dots, self.dot_n = dots, dot_normals
        self.min_dots = tc.get("cover_min_dots", 8)
        self.backed_off = 0
        self.S = S = float(standoff)
        self.foot = view_footprint_mm(cfg, S)
        spacing = tc.get("cover_spacing", 0.45) * self.foot
        self.speed = tc["speed_mm_s"]
        rc = o3d.t.geometry.RaycastingScene()
        rc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(part))
        self.rc = rc
        # inside/outside only means something on a closed mesh; CAD exports are often many open solids
        self.closed = bool(o3d.geometry.TriangleMesh(part).merge_close_vertices(1e-4).is_watertight())
        bb = part.get_axis_aligned_bounding_box()
        self.centre, self.radius = bb.get_center(), 0.5 * float(np.linalg.norm(bb.get_extent()))
        z_floor = float(bb.min_bound[2])
        min_z = z_floor + tc.get("cover_min_height_frac", 0.12) * S    # scanner never lower than this

        # 1) outer surface samples
        area = part.get_surface_area()
        cell = max(spacing / 4, 0.5)
        n = int(np.clip(area / cell ** 2, 2000, 40000))
        pc = part.sample_points_uniformly(n, use_triangle_normal=True)
        P, N = np.asarray(pc.points), np.asarray(pc.normals)
        o = P + N * 0.05 * cell
        hit = rc.cast_rays(o3d.core.Tensor(np.concatenate([o, N], 1).astype(np.float32)))["t_hit"].numpy()
        keep = ~np.isfinite(hit) | (hit > 0.5 * S)          # can see out at least half a standoff
        keep &= ~((P[:, 2] < z_floor + 0.5) & (N[:, 2] < -0.7))   # face resting on the table
        P, N = P[keep], N[keep]

        # 2) patches = (facing direction, spatial cell); one viewpoint each
        D = _fib_dirs(tc.get("cover_dirs", 26))
        D = D[D[:, 2] > -0.35]                                # nobody scans from under the table
        b = np.argmax(N @ D.T, 1)
        views = []
        for k in range(len(D)):
            m = b == k
            if m.sum() < 3:
                continue
            Q, Nq = P[m], N[m]
            key = np.floor(Q / spacing).astype(np.int64)
            _, inv = np.unique(key, axis=0, return_inverse=True)
            for c in range(inv.max() + 1):
                mm = inv.ravel() == c
                if mm.sum() < max(3, 0.02 * (spacing / cell) ** 2):   # crumbs: neighbours will see them
                    continue
                aim = Q[mm].mean(0)
                aim = Q[mm][np.argmin(np.linalg.norm(Q[mm] - aim, axis=1))]
                nv = Nq[mm].mean(0)
                nv = 0.5 * nv / max(np.linalg.norm(nv), 1e-9) + 0.5 * D[k]
                v = self._place(aim, nv / np.linalg.norm(nv), min_z)
                if v is not None:
                    views.append(v)
        if not views:
            raise SystemExit("cover path: no clear viewpoint found (standoff too large for the room above the table?)")
        pos = np.array([v[0] for v in views])
        dirs = np.array([v[1] for v in views])                # viewing direction (scanner -> surface)

        # 3) tour: nearest neighbour from the highest viewpoint, then 2-opt
        cost = (np.linalg.norm(pos[:, None] - pos[None], axis=2)
                + 0.6 * S * np.arccos(np.clip(dirs @ dirs.T, -1, 1)))
        order = self._tour(cost, int(np.argmax(pos[:, 2])))
        pos, dirs = pos[order], dirs[order]
        self.views = (pos, dirs)

        # 4) dense, collision-free path with a smooth (parallel-transported) roll
        step = max(min(spacing / 6, 0.05 * S), 1.0)
        pts, zs = [pos[0]], [dirs[0]]
        for i in range(1, len(pos)):
            L = np.linalg.norm(pos[i] - pos[i - 1]) + 0.6 * S * np.arccos(np.clip(dirs[i] @ dirs[i - 1], -1, 1))
            k = max(1, int(np.ceil(L / step)))
            u = np.linspace(0, 1, k + 1)[1:]
            seg = pos[i - 1] + (pos[i] - pos[i - 1]) * u[:, None]
            if not self._clear_los(pos[i - 1], pos[i]):
                # the straight move would cut through the part: go round it instead (on an arc about the
                # part's centre, never inside the sphere that encloses it plus clearance)
                a, b = pos[i - 1] - self.centre, pos[i] - self.centre
                ra, rb = np.linalg.norm(a), np.linalg.norm(b)
                ang = np.arccos(np.clip(a @ b / (ra * rb), -1, 1))
                R = max(ra, rb, self.radius + 0.6 * S)
                lift = np.sin(np.pi * u) * (R - (1 - u) * ra - u * rb)
                if ang > 1e-3:
                    d = (np.sin((1 - u) * ang)[:, None] * a / ra + np.sin(u * ang)[:, None] * b / rb) / np.sin(ang)
                else:
                    d = np.tile(a / ra, (len(u), 1))
                d /= np.linalg.norm(d, axis=1, keepdims=True)
                seg = self.centre + d * ((1 - u) * ra + u * rb + lift)[:, None]
            pts += list(seg)
            r = Slerp([0, 1], Rotation.from_matrix(np.stack([_frame(dirs[i - 1], np.array([1.0, 0, 0])),
                                                             _frame(dirs[i], np.array([1.0, 0, 0]))])))
            zs += list(r(u).as_matrix()[:, :, 2])
        pts, zs = np.array(pts), np.array(zs)
        pts = self._clear(pts, 0.55 * S, min_z)
        # light smoothing (a hand doesn't corner sharply)
        w = max(1, int(round(0.15 * spacing / step)))
        if w > 1 and len(pts) > 2 * w:
            ker = np.ones(2 * w + 1) / (2 * w + 1)
            pad = lambda a: np.pad(a, ((w, w), (0, 0)), mode="edge")
            pts = np.stack([np.convolve(pad(pts)[:, j], ker, "valid") for j in range(3)], 1)
            zs = np.stack([np.convolve(pad(zs)[:, j], ker, "valid") for j in range(3)], 1)
            zs /= np.linalg.norm(zs, axis=1, keepdims=True)
            pts = self._clear(pts, 0.5 * S, min_z)
        # pushing out can pull neighbours apart (e.g. either side of a gun barrel): the straight move
        # between them could cut through the part. Fill such gaps with midpoints and clear those too.
        for _ in range(8):
            gap = np.flatnonzero(np.linalg.norm(np.diff(pts, axis=0), axis=1) > 2 * step)
            if not len(gap):
                break
            mid = self._clear(0.5 * (pts[gap] + pts[gap + 1]), 0.5 * S, min_z)
            zm = zs[gap] + zs[gap + 1]
            zm /= np.maximum(np.linalg.norm(zm, axis=1, keepdims=True), 1e-9)
            pts, zs = np.insert(pts, gap + 1, mid, axis=0), np.insert(zs, gap + 1, zm, axis=0)
        # tracking needs dots in view along the WHOLE path, not just at the viewpoints: where too few
        # would be visible, ease back along the view axis (up to 1.6x standoff), smoothly
        self.dot_backoff_frac = 0.0
        if self.dots is not None and len(self.dots) and self.min_dots > 0:
            f = np.ones(len(pts))
            need = self._vis_counts(pts, zs) < self.min_dots
            for fac in (1.15, 1.3, 1.45, 1.6):
                idx = np.flatnonzero(need & (f == 1))
                if not len(idx):
                    break
                okk = self._vis_counts(pts[idx] - zs[idx] * S * (fac - 1), zs[idx]) >= self.min_dots
                f[idx[okk]] = fac
            f[need & (f == 1)] = 1.6                         # nothing helps: widest view anyway
            w2 = max(2, int(round(0.5 * spacing / step)))   # ease in/out over ~half a patch
            fm = np.array([f[max(0, i - w2):i + w2 + 1].max() for i in range(len(f))])
            ker = np.ones(2 * w2 + 1) / (2 * w2 + 1)
            fm = np.convolve(np.pad(fm, w2, mode="edge"), ker, "valid")
            self.dot_backoff_frac = float(np.mean(fm > 1.02))
            pts = self._clear(pts - zs * S * (fm - 1)[:, None], 0.5 * S, min_z)
        Rs, x = [], np.array([1.0, 0, 0])
        for z in zs:
            R = _frame(z, x)
            x = R[:, 0]
            Rs.append(R)
        self.pts, self.Rs = pts, Rotation.from_matrix(np.array(Rs))
        seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        ang = self.Rs[1:] * self.Rs[:-1].inv()
        seg = seg + 0.3 * S * ang.magnitude()                  # turning in place takes time too
        self.s = np.concatenate([[0], np.cumsum(seg)])
        self.length = float(self.s[-1])
        self.duration = self.length / self.speed
        self.rc = None                                         # planning only; render workers get pickled copies
        if log:
            log(f"cover path: {len(pos)} viewpoints, {100 * self.dot_backoff_frac:.0f}% of path backed off for dots, view {self.foot:.0f} mm, patch {spacing:.0f} mm, "
                f"standoff {S:.0f} mm, {self.length / 1000:.1f} m")

    # ------------------------------------------------------------------
    def _clear_los(self, aim, pos):
        d = pos - aim
        L = np.linalg.norm(d)
        o = aim + d / L * 0.5
        t = self.rc.cast_rays(o3d.core.Tensor(np.concatenate([o, d / L])[None].astype(np.float32)))["t_hit"].numpy()[0]
        return not np.isfinite(t) or t > L - 1.0

    def _place(self, aim, nv, min_z):
        """Viewpoint for a patch: along the normal, else tilted up / sideways until the view is clear."""
        S = self.S
        up = np.array([0, 0, 1.0])
        side = np.cross(up, nv)
        side = side / np.linalg.norm(side) if np.linalg.norm(side) > 1e-6 else np.array([1.0, 0, 0])
        for tilt_up in (0, 20, 40, 60):
            for yaw in (0, 25, -25, 50, -50):
                v = Rotation.from_rotvec(np.radians(yaw) * up).apply(nv)
                ax = np.cross(v, up)
                if np.linalg.norm(ax) > 1e-6 and tilt_up:
                    v = Rotation.from_rotvec(np.radians(tilt_up) * ax / np.linalg.norm(ax)).apply(v)
                    if v[2] < nv[2]:   # rotated the wrong way: we want more "from above"
                        v = Rotation.from_rotvec(-np.radians(tilt_up) * ax / np.linalg.norm(ax)).apply(nv)
                pos = aim + v * S
                if pos[2] < min_z:
                    continue
                if self._dist(pos[None])[0] < 0.5 * S:
                    continue
                if self._clear_los(aim, pos):
                    return self._enough_dots(aim, v, min_z), -v
        return None

    def _n_dots(self, aim, v, dist):
        """Dots a camera at aim + v*dist (looking back along -v) would see: in the view cone, facing it, unblocked."""
        if self.dots is None or not len(self.dots):
            return 10 ** 6
        pos = aim + v * dist
        d = pos - self.dots
        L = np.linalg.norm(d, axis=1)
        u = d / L[:, None]
        cone = (u @ -v) > np.cos(np.arctan(0.5 * self.foot / self.S))      # same angular view at any distance
        facing = np.sum(u * self.dot_n, 1) > 0.3
        m = np.flatnonzero(cone & facing & (L < 1.6 * dist))
        if not len(m):
            return 0
        o = self.dots[m] + u[m] * 0.3
        t = self.rc.cast_rays(o3d.core.Tensor(np.concatenate([o, u[m]], 1).astype(np.float32)))["t_hit"].numpy()
        return int(np.sum(~np.isfinite(t) | (t > L[m] - 1.0)))

    def _vis_counts(self, P, Z, chunk=256):
        """Dots visible from each path sample (position P, looking along Z): in the view cone, within the
        depth window, facing the scanner and not hidden behind the part."""
        half = np.arctan(0.5 * self.foot / self.S)
        out = np.zeros(len(P), int)
        for s0 in range(0, len(P), chunk):
            p, z = P[s0:s0 + chunk], Z[s0:s0 + chunk]
            d = self.dots[None] - p[:, None]                   # (n, D, 3) scanner -> dot
            L = np.linalg.norm(d, axis=2)
            u = d / L[..., None]
            m = ((u * z[:, None]).sum(2) > np.cos(half)) & (-(u * self.dot_n[None]).sum(2) > 0.3) & (L < 1.75 * self.S)
            i, j = np.nonzero(m)
            if not len(i):
                continue
            o = self.dots[j] - u[i, j] * 0.3
            t = self.rc.cast_rays(o3d.core.Tensor(np.concatenate([o, -u[i, j]], 1).astype(np.float32)))["t_hit"].numpy()
            vis = ~np.isfinite(t) | (t > L[i, j] - 1.0)
            np.add.at(out, s0 + i[vis], 1)
        return out

    def _enough_dots(self, aim, v, min_z):
        """Tracking needs dots in view: where the patch alone has too few (e.g. tracks, wheels), back off
        (trading a little resolution) until enough of the surrounding dots are in the picture."""
        for f in (1.0, 1.2, 1.4, 1.6):
            pos = aim + v * self.S * f
            if self._n_dots(aim, v, self.S * f) >= self.min_dots and pos[2] >= min_z:
                if f > 1:
                    self.backed_off += 1
                return pos
        return aim + v * self.S

    def _dist(self, X):
        return self.rc.compute_distance(o3d.core.Tensor(np.asarray(X, np.float32))).numpy()

    def _clear(self, X, clearance, min_z, iters=12):
        """Push path points out to at least `clearance` from the part (signed: inside -> out), above min_z."""
        X = X.copy()
        for _ in range(iters):
            X[:, 2] = np.maximum(X[:, 2], min_z)
            d = (self.rc.compute_signed_distance if self.closed else self.rc.compute_distance)(
                o3d.core.Tensor(X.astype(np.float32))).numpy()
            bad = d < clearance
            if not bad.any():
                break
            cp = self.rc.compute_closest_points(o3d.core.Tensor(X[bad].astype(np.float32)))["points"].numpy()
            g = X[bad] - cp
            g /= np.maximum(np.linalg.norm(g, axis=1, keepdims=True), 1e-9)
            if self.closed:
                g[d[bad] < 0] *= -1                           # inside: the way out is towards the surface
            X[bad] += g * (clearance - d[bad])[:, None] * 1.05
        return X

    @staticmethod
    def _tour(C, start):
        n = len(C)
        order, left = [start], set(range(n)) - {start}
        while left:
            l = np.fromiter(left, int)
            j = l[np.argmin(C[order[-1], l])]
            order.append(j)
            left.remove(j)
        order = np.array(order)
        for _ in range(50):                                   # 2-opt (open tour)
            improved = False
            for i in range(1, n - 1):
                a, b = order[i - 1], order[i]
                c, d = order[i + 1:], np.append(order[i + 2:], -1)
                gain = C[a, b] + np.where(d >= 0, C[c, d.clip(0)], 0) - C[a, c] - np.where(d >= 0, C[b, d.clip(0)], 0)
                j = int(np.argmax(gain))
                if gain[j] > 1e-6:
                    order[i:i + j + 2] = order[i:i + j + 2][::-1]
                    improved = True
            if not improved:
                break
        return order

    def pose_base(self, t):
        """(R, position) along the path at time t, before hand shake."""
        s = np.clip(t * self.speed, 0, self.length)
        i = int(np.clip(np.searchsorted(self.s, s) - 1, 0, len(self.s) - 2))
        u = (s - self.s[i]) / max(self.s[i + 1] - self.s[i], 1e-9)
        p = (1 - u) * self.pts[i] + u * self.pts[i + 1]
        R = Slerp([0, 1], self.Rs[[i, i + 1]])(u).as_matrix()
        return R, p
