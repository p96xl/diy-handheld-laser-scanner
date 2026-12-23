"""Ray-cast renderer: laser lines, LED ring, retro dots, motion blur, lens blur, sensor noise."""
import cv2
import numpy as np

from .geometry import rot_angle_deg, xform
from .scene import TABLE  # noqa: F401  (ids: 0 part, 1 table, 2 dot)

DOT = 2


def _dot(a, b):
    return np.einsum("ij,ij->i", a, b)


class Renderer:
    def __init__(self, cfg, rig, scene):
        self.cfg, self.rig, self.scene = cfg, rig, scene
        self.ss = int(cfg["camera"]["supersample"])
        self.rays = [c.pixel_rays(self.ss).reshape(-1, 3) for c in rig.cams]
        alb = list(scene.albedo) + [1.0]  # dots: albedo handled separately
        self.albedo = np.asarray(alb, np.float32)

    # ------------------------------------------------------------ public
    def render(self, cam_idx, pose_fn, t_center, lasers, rng):
        """One camera frame. pose_fn(t) -> T_world_rig. Returns (image, n_substeps)."""
        L = self.cfg["lighting"]
        strobe_s = L["strobe_ms"] * 1e-3
        n = self._substeps(pose_fn, t_center, strobe_s)
        acc = None
        for k in range(n):
            t = t_center + strobe_s * ((k + 0.5) / n - 0.5)
            fs = self._shade(cam_idx, pose_fn(t), lasers)
            acc = fs if acc is None else acc + fs
        acc /= n
        return self._sensor(acc, rng), n

    # ------------------------------------------------------------ internals
    def _substeps(self, pose_fn, t, strobe_s):
        """Enough sub-renders that the image moves < ~0.5 px between them."""
        a, b = pose_fn(t - strobe_s / 2), pose_fn(t + strobe_s / 2)
        wd = self.cfg["rig"]["converge_mm"]
        move_mm = np.linalg.norm(a[:3, 3] - b[:3, 3]) + np.radians(rot_angle_deg(a[:3, :3].T @ b[:3, :3])) * wd
        px = move_mm * self.rig.cams[0].K[0, 0] / wd
        return int(np.clip(np.ceil(px / 0.5), 1, 12))

    def _shade(self, ci, T_world_rig, lasers):
        L, sc = self.cfg["lighting"], self.scene
        cam = self.rig.cams[ci]
        Hs, Ws = cam.height * self.ss, cam.width * self.ss
        T_wc = T_world_rig @ cam.T_rig_cam
        o = T_wc[:3, 3].astype(np.float32)
        dirs = self.rays[ci] @ T_wc[:3, :3].T.astype(np.float32)
        t, gid, nrm = sc.cast(o, dirs)
        img = np.zeros(len(dirs), np.float32)
        idx = np.flatnonzero(np.isfinite(t))
        if len(idx) == 0:
            return img.reshape(Hs, Ws)
        d_hit = dirs[idx]
        p = o + d_hit * t[idx, None]
        nn = nrm[idx]
        nn = np.where((_dot(nn, d_hit) > 0)[:, None], -nn, nn)  # face the camera
        g = gid[idx]
        in_dot = g == DOT
        alb = self.albedo[g]
        strobe = np.float32(L["strobe_ms"])

        # LED rings at both camera centres: diffuse light from both, retro return only from own ring
        val = np.zeros(len(idx), np.float32)
        for cj, other in enumerate(self.rig.cams):
            v = xform(T_world_rig, other.center_rig).astype(np.float32) - p
            d2 = _dot(v, v)
            d = np.sqrt(d2)
            cos = np.clip(_dot(nn, v) / d, 0, 1)
            fall = np.float32(L["led_ref_mm"] ** 2) / d2
            if cj == ci:
                val += np.where(in_dot, np.float32(L["dot_fs"]) * strobe * fall * np.sqrt(cos),
                                np.float32(L["led_diffuse_fs"]) * strobe * alb * fall * cos)
            else:
                val += np.where(in_dot, 0, np.float32(L["led_diffuse_fs"]) * strobe * alb * fall * cos)

        # lasers
        for las in lasers:
            lw = las.transformed(T_world_rig)
            v = p - lw.origin.astype(np.float32)
            s = v @ lw.n.astype(np.float32)
            r = v @ lw.d.astype(np.float32)
            smax = lw.fwhm_mm * 6 / 2.3548 * 5  # generous gate; refined below
            cand = np.flatnonzero((np.abs(s) < smax) & (r > 1))
            if len(cand) == 0:
                continue
            rc, sc_, vc = r[cand].astype(np.float64), s[cand].astype(np.float64), v[cand].astype(np.float64)
            sigma = lw.fwhm_at(rc) / 2.3548
            lat = vc @ lw.u
            ok = (np.abs(sc_) < 5 * sigma) & (np.abs(np.degrees(np.arctan2(lat, rc))) <= lw.fan_deg / 2)
            if not ok.any():
                continue
            cand, rc, sc_, vc, sigma = cand[ok], rc[ok], sc_[ok], vc[ok], sigma[ok]
            dist = np.linalg.norm(vc, axis=1)
            vhat = vc / dist[:, None]
            tt, _, _ = sc.cast(lw.origin.astype(np.float32), vhat.astype(np.float32))  # shadow ray
            lit = tt > dist - 0.05
            cand, rc, sc_, vhat, sigma = cand[lit], rc[lit], sc_[lit], vhat[lit], sigma[lit]
            cos_inc = np.clip(-_dot(nn[cand].astype(np.float64), vhat), 0, 1)
            irr = (L["laser_peak_fs"] * L["strobe_ms"] * (las.focus_mm / rc) * (las.fwhm_mm / lw.fwhm_at(rc))
                   * cos_inc * np.exp(-0.5 * (sc_ / sigma) ** 2))
            refl = np.where(in_dot[cand], L["dot_laser_gain"], alb[cand])
            val[cand] += (irr * refl).astype(np.float32)

        # ambient room light (integrates over the whole exposure)
        val += np.float32(L["ambient_fs_per_ms"] * L["exposure_ms"]) * alb
        img[idx] = val
        return img.reshape(Hs, Ws)

    def _sensor(self, fs, rng):
        c = self.cfg["camera"]
        ss = self.ss
        sig = c["psf_sigma_px"] * ss
        if sig > 0.05:
            fs = cv2.GaussianBlur(fs, (0, 0), sigmaX=sig, sigmaY=sig)
        if ss > 1:
            H, W = fs.shape[0] // ss, fs.shape[1] // ss
            fs = fs.reshape(H, ss, W, ss).mean(axis=(1, 3))
        fw = c["full_well_e"]
        e = np.clip(fs, 0, 4.0).astype(np.float64) * fw
        e = rng.poisson(e).astype(np.float64) + rng.normal(0, c["read_noise_e"], e.shape)
        e = np.clip(e, 0, fw)
        maxdn = 2 ** c["bits"] - 1
        dn = np.round(e / fw * maxdn)
        return dn.astype(np.uint8 if c["bits"] <= 8 else np.uint16)
