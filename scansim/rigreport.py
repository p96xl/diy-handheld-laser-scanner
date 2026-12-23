"""Instant geometry check of a rig design (no rendering)."""
import numpy as np

from .geometry import Rig, inv_T, xform


def rig_report(cfg):
    rig = Rig.from_config(cfg)
    c0, c1 = rig.cams
    r, camc, L, tr = cfg["rig"], cfg["camera"], cfg["lighting"], cfg["trajectory"]
    wd = r["converge_mm"]
    lines, warns = [], []
    f = c0.K[0, 0]

    # field of view (with distortion)
    cy, cx = c0.K[1, 2], c0.K[0, 2]
    edge = c0.undistort_to_rays(np.array([[0, cy], [c0.width - 1, cy], [cx, 0], [cx, c0.height - 1]]))
    hfov = np.degrees(np.arccos(edge[0] @ edge[1]))
    vfov = np.degrees(np.arccos(edge[2] @ edge[3]))
    toe = np.degrees(np.arctan2(r["baseline_mm"] / 2, wd))
    lines.append(f"Camera   f = {f:.0f} px | FOV {hfov:.1f} x {vfov:.1f} deg | toe-in {toe:.2f} deg each")
    lines.append(f"At {wd:.0f} mm: pixel = {wd / f:.3f} mm | view ~{2 * wd * np.tan(np.radians(hfov / 2)):.0f}"
                 f" x {2 * wd * np.tan(np.radians(vfov / 2)):.0f} mm")

    # stereo overlap on the plane z = wd
    gx, gy = np.meshgrid(np.linspace(0, c0.width - 1, 64), np.linspace(0, c0.height - 1, 40))
    rays = xform(c0.T_rig_cam, c0.undistort_to_rays(np.stack([gx.ravel(), gy.ravel()], 1))) - c0.center_rig
    t = (wd - c0.center_rig[2]) / rays[:, 2]
    P = c0.center_rig + rays * t[:, None]
    px, front = c1.project_rig(P)
    lines.append(f"Stereo overlap at {wd:.0f} mm: {100 * np.mean(front & c1.in_image(px)):.0f}% of cam0 view")

    # each laser: lever arm + depth sensitivity per pixel of line-centre error
    lines.append("")
    lines.append(f"{'laser':6} {'cam':5} {'lever mm':>8} {'mm/px med':>10} {'mm/px max':>10} {'line vis mm':>12}")
    for las in rig.lasers:
        for cam in rig.cams:
            lever = abs(las.n @ cam.center_rig - las.offset)
            # points on plane at depth wd across the fan
            half = wd * np.tan(np.radians(las.fan_deg / 2))
            ls = np.linspace(-half, half, 401)
            pts = []
            for l in ls:
                base = las.origin + l * las.u
                a = (wd - base[2]) / las.d[2]
                pts.append(base + a * las.d)
            pts = np.array(pts)
            ok_fan, _ = las.in_fan(pts)
            px0, fr = cam.project_rig(pts)
            vis = ok_fan & fr & cam.in_image(px0, 2)
            sens = []
            for p, q in zip(pts[vis], px0[vis]):
                q2, _ = cam.project_rig((p + 0.5 * las.u)[None])
                tdir = q2[0] - q
                tdir /= np.linalg.norm(tdir)
                nrm = np.array([-tdir[1], tdir[0]])
                ray = xform(cam.T_rig_cam, cam.undistort_to_rays((q + 0.1 * nrm)[None])) - cam.center_rig
                P2, _ = las.intersect(cam.center_rig, ray)
                sens.append(np.linalg.norm(P2[0] - p) / 0.1)
            sens = np.array(sens) if sens else np.array([np.nan])
            vis_len = np.ptp(ls[vis]) if vis.any() else 0
            lines.append(f"{las.name:6} {cam.name:5} {lever:8.1f} {np.median(sens):10.3f} {np.max(sens):10.3f} {vis_len:12.0f}")
            if lever < 20:
                warns.append(f"{las.name} plane passes {lever:.1f} mm from {cam.name} centre -> almost no "
                             f"triangulation (that's the horizontal-line problem)")
            elif np.nanmax(sens) > 3:
                need = 0.3 / np.nanmax(sens)
                warns.append(f"{las.name}/{cam.name}: up to {np.nanmax(sens):.1f} mm depth per px of line error "
                             f"-> 0.3 mm needs <= {need:.2f} px peak precision")

    # motion
    v = tr["speed_mm_s"]
    blur = v * L["strobe_ms"] * 1e-3
    lines.append("")
    lines.append(f"Motion @ {v:.0f} mm/s: smear {blur:.2f} mm ({blur * f / wd:.2f} px) per {L['strobe_ms']} ms strobe | "
                 f"{v / camc["fps"]:.1f} mm between frames @ {camc["fps"]} fps")
    off = camc["sync_offset_ms"]
    if off:
        lines.append(f"Sync offset {off} ms -> cams see poses {v * off * 1e-3:.2f} mm apart (+ rotation)")
    if rig.multiplex:
        lines.append(f"Multiplex: {rig.n_groups} groups, each laser fires every {rig.n_groups} frames")
    if warns:
        lines.append("")
        lines += ["WARNING: " + w for w in warns]
    return "\n".join(lines)
