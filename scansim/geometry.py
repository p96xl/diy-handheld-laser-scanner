"""Cameras, laser planes and the rig.

Frames (all right-handed, OpenCV style):
  camera: x right, y down, z forward.
  rig:    origin midway between cameras, x along the baseline (cam0 -> cam1),
          y down, z forward (toward the part).
  world:  table at z = 0, z up.
T_a_b maps points in frame b into frame a.
"""
import json

import cv2
import numpy as np


# ---------------------------------------------------------------- transforms
def rot_x(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rodrigues(w):
    return cv2.Rodrigues(np.asarray(w, dtype=np.float64).reshape(3, 1))[0]


def make_T(R=None, t=None):
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    if t is not None:
        T[:3, 3] = t
    return T


def inv_T(T):
    R, t = T[:3, :3], T[:3, 3]
    return make_T(R.T, -R.T @ t)


def xform(T, pts):
    return np.asarray(pts) @ T[:3, :3].T + T[:3, 3]


def orthonormalize(T):
    """Project the rotation part back onto SO(3). Chained pose products drift otherwise."""
    U, _, Vt = np.linalg.svd(T[:3, :3])
    R = U @ Vt
    if np.linalg.det(R) < 0:
        U[:, -1] *= -1
        R = U @ Vt
    return make_T(R, T[:3, 3])


def rot_angle_deg(R):
    return np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)))


# ---------------------------------------------------------------- camera
_UNDIST_CRIT = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 40, 1e-12)


class Camera:
    def __init__(self, name, width, height, K, dist, T_rig_cam):
        self.name = name
        self.width, self.height = int(width), int(height)
        self.K = np.asarray(K, dtype=np.float64)
        self.dist = np.asarray(dist, dtype=np.float64).ravel()
        self.T_rig_cam = np.asarray(T_rig_cam, dtype=np.float64)
        self._ray_cache = {}

    @property
    def center_rig(self):
        return self.T_rig_cam[:3, 3]

    def to_dict(self):
        return dict(name=self.name, width=self.width, height=self.height,
                    K=self.K.tolist(), dist=self.dist.tolist(), T_rig_cam=self.T_rig_cam.tolist())

    @classmethod
    def from_dict(cls, d):
        return cls(d["name"], d["width"], d["height"], d["K"], d["dist"], d["T_rig_cam"])

    def undistort_to_rays(self, px):
        """(N,2) pixels -> (N,3) unit rays in the camera frame."""
        px = np.asarray(px, dtype=np.float64).reshape(-1, 1, 2)
        if len(px) == 0:
            return np.zeros((0, 3))
        n = cv2.undistortPoints(px, self.K, self.dist, R=None, P=None, criteria=_UNDIST_CRIT).reshape(-1, 2)
        r = np.concatenate([n, np.ones((len(n), 1))], axis=1)
        return r / np.linalg.norm(r, axis=1, keepdims=True)

    def pixel_rays(self, ss=1):
        """Unit rays (H*ss, W*ss, 3) for sub-pixel sample centres (pixel centres at integers)."""
        if ss not in self._ray_cache:
            xs = (np.arange(self.width * ss) + 0.5) / ss - 0.5
            ys = (np.arange(self.height * ss) + 0.5) / ss - 0.5
            gx, gy = np.meshgrid(xs, ys)
            pts = np.stack([gx.ravel(), gy.ravel()], axis=1)
            rays = self.undistort_to_rays(pts).astype(np.float32)
            self._ray_cache[ss] = rays.reshape(self.height * ss, self.width * ss, 3)
        return self._ray_cache[ss]

    def project_cam(self, pts_cam):
        """(N,3) camera-frame points -> (N,2) pixels, (N,) in-front mask."""
        pts_cam = np.asarray(pts_cam, dtype=np.float64).reshape(-1, 3)
        front = pts_cam[:, 2] > 1e-6
        if len(pts_cam) == 0:
            return np.zeros((0, 2)), front
        px, _ = cv2.projectPoints(pts_cam, np.zeros(3), np.zeros(3), self.K, self.dist)
        return px.reshape(-1, 2), front

    def project_rig(self, pts_rig):
        return self.project_cam(xform(inv_T(self.T_rig_cam), pts_rig))

    def in_image(self, px, border=0):
        return ((px[:, 0] >= border) & (px[:, 0] <= self.width - 1 - border)
                & (px[:, 1] >= border) & (px[:, 1] <= self.height - 1 - border))


# ---------------------------------------------------------------- laser
class Laser:
    """A line laser = a fan of light inside a plane.

    origin: emitter position; d: fan centre direction; u: in-plane direction across
    the fan (= the line direction seen head-on); n = u x d is the plane normal.
    """

    def __init__(self, name, group, origin, u, d, fan_deg, fwhm_mm, focus_mm, rayleigh_mm):
        self.name, self.group = name, int(group)
        self.origin = np.asarray(origin, dtype=np.float64)
        u = np.asarray(u, dtype=np.float64)
        d = np.asarray(d, dtype=np.float64)
        d = d / np.linalg.norm(d)
        u = u - d * (u @ d)
        self.u = u / np.linalg.norm(u)
        self.d = d
        n = np.cross(self.u, self.d)
        self.n = n / np.linalg.norm(n)
        self.fan_deg = float(fan_deg)
        self.fwhm_mm, self.focus_mm, self.rayleigh_mm = float(fwhm_mm), float(focus_mm), float(rayleigh_mm)

    @property
    def offset(self):
        return float(self.n @ self.origin)

    def fwhm_at(self, r):
        return self.fwhm_mm * np.sqrt(1 + ((r - self.focus_mm) / self.rayleigh_mm) ** 2)

    def transformed(self, T):
        R = T[:3, :3]
        return Laser(self.name, self.group, xform(T, self.origin), R @ self.u, R @ self.d,
                     self.fan_deg, self.fwhm_mm, self.focus_mm, self.rayleigh_mm)

    def perturbed(self, deg, mm, rng):
        """Rotate the plane by `deg` about a random in-plane axis and shift it `mm` along n."""
        if deg == 0 and mm == 0:
            return self
        axis = self.u if rng.random() < 0.5 else self.d
        R = rodrigues(axis * np.radians(deg) * rng.choice([-1, 1]))
        return Laser(self.name, self.group, self.origin + self.n * mm * rng.choice([-1, 1]),
                     R @ self.u, R @ self.d, self.fan_deg, self.fwhm_mm, self.focus_mm, self.rayleigh_mm)

    def intersect(self, o, dirs):
        """Ray (o + t*dirs) / plane intersection. Returns points (N,3), t (N,)."""
        denom = dirs @ self.n
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (self.offset - o @ self.n) / denom
        pts = o + dirs * t[:, None] if np.ndim(o) == 2 else o[None] + dirs * t[:, None]
        return pts, t

    def in_fan(self, pts):
        v = pts - self.origin
        r = v @ self.d
        lat = v @ self.u
        return (r > 0) & (np.abs(np.degrees(np.arctan2(lat, r))) <= self.fan_deg / 2), r

    def to_dict(self):
        return dict(name=self.name, group=self.group, origin=self.origin.tolist(), u=self.u.tolist(),
                    d=self.d.tolist(), fan_deg=self.fan_deg, fwhm_mm=self.fwhm_mm,
                    focus_mm=self.focus_mm, rayleigh_mm=self.rayleigh_mm)

    @classmethod
    def from_dict(cls, x):
        return cls(x["name"], x["group"], x["origin"], x["u"], x["d"], x["fan_deg"],
                   x["fwhm_mm"], x["focus_mm"], x["rayleigh_mm"])


# ---------------------------------------------------------------- rig
class Rig:
    def __init__(self, cams, lasers, multiplex):
        self.cams, self.lasers, self.multiplex = cams, lasers, bool(multiplex)

    @property
    def n_groups(self):
        return max(l.group for l in self.lasers) + 1

    def active_group(self, frame):
        return frame % self.n_groups if self.multiplex else None

    def lasers_for(self, frame):
        g = self.active_group(frame)
        return [l for l in self.lasers if g is None or l.group == g]

    @classmethod
    def from_config(cls, cfg):
        c, r = cfg["camera"], cfg["rig"]
        f = c["focal_mm"] / (c["pixel_um"] * 1e-3)
        K = [[f, 0, (c["width"] - 1) / 2], [0, f, (c["height"] - 1) / 2], [0, 0, 1]]
        b, conv = r["baseline_mm"], r["converge_mm"]
        toe = np.arctan2(b / 2, conv)
        cams = [
            Camera("cam0", c["width"], c["height"], K, c["dist"], make_T(rot_y(+toe), [-b / 2, 0, 0])),
            Camera("cam1", c["width"], c["height"], K, c["dist"], make_T(rot_y(-toe), [+b / 2, 0, 0])),
        ]
        lasers = []
        for spec in r["lasers"]:
            a = np.radians(spec["line_angle_deg"])
            u = np.array([np.cos(a), np.sin(a), 0.0])
            d = rodrigues(u * np.radians(spec.get("tilt_deg", 0))) @ np.array([0, 0, 1.0])
            lasers.append(Laser(spec["name"], spec.get("group", 0), spec.get("origin_mm", [0, 0, 0]), u, d,
                                r["laser_fan_deg"], r["laser_fwhm_mm"],
                                conv if r["laser_focus_mm"] in (None, "auto") else r["laser_focus_mm"],
                                r["laser_rayleigh_mm"]))
        return cls(cams, lasers, r.get("multiplex", False))

    def to_dict(self):
        return dict(cams=[c.to_dict() for c in self.cams], lasers=[l.to_dict() for l in self.lasers],
                    multiplex=self.multiplex)

    @classmethod
    def from_dict(cls, d):
        return cls([Camera.from_dict(c) for c in d["cams"]], [Laser.from_dict(l) for l in d["lasers"]],
                   d["multiplex"])

    def save(self, path):
        with open(path, "w") as f:
            json.dump(self.to_dict(), f, indent=1)

    @classmethod
    def load(cls, path):
        with open(path) as f:
            return cls.from_dict(json.load(f))
