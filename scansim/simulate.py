"""Render a full scan: frames for both cameras + ground truth."""
import json
import multiprocessing as mp
import os
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cv2
import numpy as np

from . import config as cfgmod
from .geometry import Rig
from .render import Renderer
from .scene import Scene, build_scene
from .trajectory import Trajectory

_W = {}  # per-worker state


def _init_worker(cfg, out, traj):
    os.environ.setdefault("OMP_NUM_THREADS", "4")
    rig = Rig.from_config(cfg)
    scene = Scene.load(Path(out))
    _W.update(cfg=cfg, out=Path(out), traj=traj, rig=rig, renderer=make_renderer(cfg, rig, scene))


def make_renderer(cfg, rig, scene):
    """camera.renderer: gpu | cpu | auto (gpu if an OpenGL 4.3 context is available)."""
    mode = cfg["camera"].get("renderer", "auto")
    if mode in ("gpu", "auto"):
        try:
            from .gl_render import GLRenderer
            return GLRenderer(cfg, rig, scene)
        except Exception as e:  # noqa: BLE001
            if mode == "gpu":
                raise
            print(f"GPU renderer unavailable ({e}); using CPU")
    return Renderer(cfg, rig, scene)


def _gpu_available(cfg):
    if cfg["camera"].get("renderer", "auto") == "cpu":
        return False
    try:
        import moderngl
        moderngl.create_standalone_context(backend="egl", require=430).release()
        return True
    except Exception:  # noqa: BLE001
        return False


def _render_frame(k):
    cfg, out, traj, rig, R = (_W[x] for x in ("cfg", "out", "traj", "rig", "renderer"))
    t = k / cfg["camera"]["fps"]
    off = cfg["camera"]["sync_offset_ms"] * 1e-3
    lasers = rig.lasers_for(k)
    subs = []
    for ci, tc in ((0, t), (1, t + off)):
        rng = np.random.default_rng([cfg["seed"], k, ci])
        img, s = R.render(ci, traj.pose, tc, lasers, rng)
        cv2.imwrite(str(out / "frames" / f"cam{ci}" / f"{k:06d}.png"), img)
        subs.append(s)
        if k == 0:
            _W.setdefault("first", []).append(img)
    if k == 0:
        _preview(out, *_W["first"])
    return k, max(subs)


def run_render(cfg, out, frames=None, workers=None, log=print):
    out = Path(out)
    (out / "frames" / "cam0").mkdir(parents=True, exist_ok=True)
    (out / "frames" / "cam1").mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(cfg["seed"])
    if cfg["lighting"].get("led_ref_mm") in (None, "auto"):   # ring light sized for the rig's working distance
        cfg["lighting"]["led_ref_mm"] = 1.05 * float(cfg["rig"]["converge_mm"])
    rig = Rig.from_config(cfg)
    scene = build_scene(cfg, rng)
    traj = Trajectory(cfg, scene, rng, log=log)

    fps = cfg["camera"]["fps"]
    n = int(traj.duration * fps)
    cap = frames if frames is not None else cfg["trajectory"].get("max_frames")
    if cap:
        n = min(n, int(cap))
    off = cfg["camera"]["sync_offset_ms"] * 1e-3
    cfgmod.save(cfg, out / "config.yaml")
    rig.save(out / "calib_true.json")
    scene.save(out)
    t_all = np.arange(n) / fps
    np.savez(out / "gt.npz", t=t_all,
             T_world_rig_cam0=np.array([traj.pose(t) for t in t_all]),
             T_world_rig_cam1=np.array([traj.pose(t + off) for t in t_all]),
             group=np.array([-1 if rig.active_group(k) is None else rig.active_group(k) for k in range(n)]),
             fps=fps)
    gpu = _gpu_available(cfg)
    # GPU: several processes so CPU-side noise/PNG work overlaps GPU work; CPU: one per ~3 cores
    workers = workers or (8 if gpu else max(1, min(6, (os.cpu_count() or 4) // 3)))   # 8: measured best on the 6900 XT
    log(f"scene: {len(scene.dots)} dots | path {traj.length:.0f} mm, {traj.duration:.1f} s "
        f"-> {n} frames @ {fps} fps | {'GPU' if gpu else 'CPU'} renderer, {workers} workers")

    if len(scene.dots) < 4:
        log(f"WARNING: only {len(scene.dots)} dots placed - tracking will fail. Small/curvy part? "
            "Try scene.dots.diameter_mm=3, part_spacing_mm=5, flat_tol_mm=0.3")

    t0 = time.time()
    done = 0
    # spawn, not fork: a forked child inherits the parent's EGL/Mesa driver state and deadlocks
    with ProcessPoolExecutor(workers, mp_context=mp.get_context("spawn"), initializer=_init_worker,
                             initargs=(cfg, str(out), traj)) as ex:
        for k, subs in ex.map(_render_frame, range(n), chunksize=2):
            done += 1
            if done % 25 == 0 or done == n:
                el = time.time() - t0
                log(f"  {done}/{n} frames  {el:.0f}s elapsed  ~{el / done * (n - done):.0f}s left")
    json.dump(dict(frames=n, path_mm=traj.length, seconds=time.time() - t0),
              open(out / "render_info.json", "w"), indent=1)
    return out


def _preview(out, a, b):
    both = np.concatenate([a, np.full((a.shape[0], 8), 128, a.dtype), b], axis=1)
    if both.dtype != np.uint8:
        both = (both >> 8).astype(np.uint8)
    cv2.imwrite(str(out / "preview_frame0.png"), both)
