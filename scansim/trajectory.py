"""Handheld motion: serpentine lanes over the part and/or a loop around it, plus slow wander and
hand tremor. mode: serpentine | orbit | wave | serpentine+orbit | serpentine+wave | cover.
  cover: follows the surface at the standoff, any part size (see coverpath.py)
  orbit: one height (orbit_elevation_deg), looking at the part
  wave : circles the part while sweeping up and down between wave_elevation_deg [low, high], aiming
         lower on the part when low: sees the sides, not just the top"""
import numpy as np

from scipy.spatial.transform import Rotation, Slerp

from .geometry import make_T, rot_x, rot_y, rot_z


class Trajectory:
    def __init__(self, cfg, scene, rng, log=None):
        tc = self.cfg = dict(cfg["trajectory"])
        if tc["standoff_mm"] in (None, "auto"):              # scan at the rig's best distance
            tc["standoff_mm"] = float(cfg["rig"]["converge_mm"])
        bb = scene.part.get_axis_aligned_bounding_box()
        lo, hi = bb.min_bound, bb.max_bound
        m = tc["margin_mm"]
        self.target_z = hi[2] / 2 if tc["target_z"] in (None, "auto") else float(tc["target_z"])
        y0, y1 = lo[1] - m / 2, hi[1] + m / 2
        n_lanes = max(1, int(np.ceil((y1 - y0) / tc["lane_spacing_mm"])) + 1)
        ys = np.linspace(y0, y1, n_lanes) if n_lanes > 1 else [(y0 + y1) / 2]
        x0, x1 = lo[0] - m, hi[0] + m
        wps = []
        for i, y in enumerate(ys):
            xa, xb = (x0, x1) if i % 2 == 0 else (x1, x0)
            wps += [(xa, y), (xb, y)]
        self.wps = np.array(wps, dtype=np.float64)
        seg = np.linalg.norm(np.diff(self.wps, axis=0), axis=1)
        self.s = np.concatenate([[0], np.cumsum(seg)])
        self.length = self.s[-1]
        self.mode = tc.get("mode", "serpentine")
        self.t_serp = self.length / tc["speed_mm_s"] if "serpentine" in self.mode else 0.0
        # orbit: circle the part centre at an elevation angle, looking at it
        c = bb.get_center()
        self.orbit_target = np.array([c[0], c[1], self.target_z])
        self.el = np.radians(tc.get("orbit_elevation_deg", 45))
        self.orbit_r = tc["standoff_mm"] * np.cos(self.el)
        self.part_lo_z, self.part_h = lo[2], hi[2] - lo[2]
        self.wave = "wave" in self.mode
        if self.wave:
            e0, e1 = np.radians(tc.get("wave_elevation_deg", [15, 65]))
            self.wave_el = (e0, e1)
            turns = tc.get("wave_turns", 3)
            self.orbit_r = tc["standoff_mm"] * np.cos((e0 + e1) / 2)
        else:
            turns = tc.get("orbit_turns", 1)
        self.turns = turns
        self.orbit_w = tc.get("orbit_speed_mm_s", 150) / self.orbit_r  # rad/s
        self.t_orbit = (2 * np.pi * turns / self.orbit_w) if ("orbit" in self.mode or self.wave) else 0.0
        self.t_blend = tc.get("transition_s", 1.5) if self.t_serp and self.t_orbit else 0.0
        self.duration = self.t_serp + self.t_blend + self.t_orbit
        self.length += self.orbit_r * 2 * np.pi * turns if self.t_orbit else 0
        self.cover = None
        if self.mode == "cover":                              # surface-following, any part size
            from .coverpath import CoverPath
            self.cover = CoverPath(cfg, scene.part, tc["standoff_mm"], rng, log=log,
                                   dots=scene.dots, dot_normals=scene.dot_normals)
            self.t_serp = self.t_orbit = self.t_blend = 0.0
            self.duration, self.length = self.cover.duration, self.cover.length
        # base orientation: rig x = world +x, rig z = straight down
        self.R0 = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]], dtype=np.float64)
        # wander (0.15-0.6 Hz) and tremor (8-12 Hz): random phase sums of sines, per axis
        self.wander_f = rng.uniform(0.15, 0.6, (6, 3))
        self.wander_p = rng.uniform(0, 2 * np.pi, (6, 3))
        self.tremor_f = rng.uniform(8, 12, (3, 2))
        self.tremor_p = rng.uniform(0, 2 * np.pi, (3, 2))

    def _wander(self, t, k):
        return np.sum(np.sin(2 * np.pi * self.wander_f[k] * t + self.wander_p[k])) / np.sqrt(1.5)

    def pose(self, t):
        """T_world_rig at time t (seconds)."""
        if self.cover is not None:
            R, p = self.cover.pose_base(t)
            R = R @ self._shake(t)
            wm = self.cfg["wobble_mm"]
            p = p - R[:, 2] * wm * self._wander(t, 3) + wm * 0.5 * (R[:, 0] * self._wander(t, 4) + R[:, 1] * self._wander(t, 5))
            return make_T(R, p)
        if t <= self.t_serp or not self.t_orbit:
            return self._pose_serp(t)
        if t >= self.t_serp + self.t_blend:
            return self._pose_orbit(t, t - self.t_serp - self.t_blend)
        # smooth hand move from the end of the sweep to the start of the orbit
        a, b = self._pose_serp(self.t_serp), self._pose_orbit(t, 0.0)
        u = (t - self.t_serp) / self.t_blend
        u = u * u * (3 - 2 * u)
        R = Slerp([0, 1], Rotation.from_matrix([a[:3, :3], b[:3, :3]]))(u).as_matrix()
        return make_T(R, (1 - u) * a[:3, 3] + u * b[:3, 3])

    def _shake(self, t):
        tc = self.cfg
        wd, tr = np.radians(tc["wobble_deg"]), np.radians(tc["tremor_deg"])
        ang = [wd * self._wander(t, k) + tr * np.sum(np.sin(2 * np.pi * self.tremor_f[k] * t + self.tremor_p[k]))
               for k in range(3)]
        return rot_x(ang[0]) @ rot_y(ang[1]) @ rot_z(ang[2])

    def _wave_at(self, tau):
        """(elevation rad, aim height) on the wave. Up-down cycles per turn = wave_cycles_per_turn + 0.5,
        so each turn is shifted half a cycle and fills the previous turn's gaps."""
        tc = self.cfg
        phi = self.orbit_w * tau
        cyc = tc.get("wave_cycles_per_turn", 2) + 0.5
        u = 0.5 - 0.5 * np.cos(cyc * phi)                      # 0 = low, 1 = high
        e0, e1 = self.wave_el
        el = e0 + (e1 - e0) * u
        f0, f1 = tc.get("wave_aim_frac", [0.3, 0.6])          # aim this far up the part, low .. high
        return el, self.part_lo_z + self.part_h * (f0 + (f1 - f0) * u)

    def _pose_orbit(self, t, tau):
        tc = self.cfg
        phi = -np.pi / 2 + self.orbit_w * tau
        el = self.el
        orbit_target = self.orbit_target
        if self.wave:
            el, tz = self._wave_at(tau)
            orbit_target = np.array([self.orbit_target[0], self.orbit_target[1], tz])
        d = np.array([np.cos(el) * np.cos(phi), np.cos(el) * np.sin(phi), np.sin(el)])
        z = -d
        x = np.array([-np.sin(phi), np.cos(phi), 0.0])
        y = np.cross(z, x)
        R = np.stack([x, y, z], 1) @ self._shake(t)
        base = tc["standoff_mm"]
        if self.wave and tc.get("wave_standoff_mm"):
            # move in close and back out, on its own rhythm (not locked to the up-down one)
            n0, n1 = tc["wave_standoff_mm"]
            cyc = tc.get("wave_standoff_cycles_per_turn", 1.25)
            base = n1 - (n1 - n0) * (0.5 - 0.5 * np.cos(cyc * self.orbit_w * tau))
        standoff = base + tc["wobble_mm"] * self._wander(t, 3)
        target = orbit_target + tc["wobble_mm"] * 0.5 * np.array([self._wander(t, 4), self._wander(t, 5), 0])
        return make_T(R, target - R[:, 2] * standoff)

    def _pose_serp(self, t):
        tc = self.cfg
        s = np.clip(t * tc["speed_mm_s"], 0, self.s[-1])
        xy = np.array([np.interp(s, self.s, self.wps[:, 0]), np.interp(s, self.s, self.wps[:, 1])])
        target = np.array([xy[0], xy[1], self.target_z])
        wd, wm = np.radians(tc["wobble_deg"]), tc["wobble_mm"]
        tr = np.radians(tc["tremor_deg"])
        rx = wd * self._wander(t, 0) + tr * np.sum(np.sin(2 * np.pi * self.tremor_f[0] * t + self.tremor_p[0]))
        ry = wd * self._wander(t, 1) + tr * np.sum(np.sin(2 * np.pi * self.tremor_f[1] * t + self.tremor_p[1]))
        rz = wd * self._wander(t, 2) + tr * np.sum(np.sin(2 * np.pi * self.tremor_f[2] * t + self.tremor_p[2]))
        R = self.R0 @ rot_x(np.radians(tc["tilt_deg"])) @ rot_x(rx) @ rot_y(ry) @ rot_z(rz)
        standoff = tc["standoff_mm"] + wm * self._wander(t, 3)
        target = target + wm * 0.5 * np.array([self._wander(t, 4), self._wander(t, 5), 0])
        pos = target - R[:, 2] * standoff
        return make_T(R, pos)
