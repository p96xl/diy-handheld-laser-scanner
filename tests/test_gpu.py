"""GPU renderer vs the CPU reference. Skipped where no OpenGL 4.3 (EGL) context exists."""
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from scansim import config
from scansim.geometry import Rig
from scansim.render import Renderer
from scansim.scene import build_scene
from scansim.trajectory import Trajectory

ROOT = Path(__file__).resolve().parents[1]


def _gl_ok():
    try:
        import moderngl
        moderngl.create_standalone_context(backend="egl", require=430).release()
        return True
    except Exception:  # noqa: BLE001
        return False


needs_gl = pytest.mark.skipif(not _gl_ok(), reason="no OpenGL 4.3 / EGL context")


@needs_gl
def test_gpu_matches_cpu_flux():
    from scansim.gl_render import GLRenderer
    cfg = config.load(None, ["camera.supersample=1"])
    rng = np.random.default_rng(cfg["seed"])
    rig = Rig.from_config(cfg)
    scene = build_scene(cfg, rng)
    traj = Trajectory(cfg, scene, rng)
    G, C = GLRenderer(cfg, rig, scene), Renderer(cfg, rig, scene)
    for k in (0, 20):
        T, las = traj.pose(k / cfg["camera"]["fps"]), rig.lasers_for(k)
        for ci in (0, 1):
            a = C._shade(ci, T, las)
            G.cams[ci]["acc"].use()
            G.cams[ci]["acc"].clear(0, 0, 0, 0)
            G._shade_gpu(ci, T, las, 1.0)
            b = np.frombuffer(G.cams[ci]["acc"].color_attachments[0].read(), np.float32).reshape(a.shape)
            import moderngl
            G.ctx.disable(moderngl.BLEND)
            hit = (a > 0) | (b > 0)
            bad = np.abs(a - b)[hit] > 0.02 * np.maximum(a[hit], 1e-3)
            assert bad.mean() < 0.01, f"k={k} cam{ci}: {bad.mean():.2%} of pixels differ >2%"   # edges only
            assert abs(b.sum() / a.sum() - 1) < 0.01


@needs_gl
def test_gpu_workers_do_not_deadlock(tmp_path):
    """Regression: forked workers inherited the parent's EGL state and hung forever (no frames)."""
    r = subprocess.run([str(ROOT / "sim"), "render", "--out", str(tmp_path / "r"), "--frames", "4",
                        "--set", "camera.renderer=gpu"], capture_output=True, text=True, timeout=120)
    assert r.returncode == 0, r.stderr
    assert len(list((tmp_path / "r" / "frames" / "cam0").glob("*.png"))) == 4
