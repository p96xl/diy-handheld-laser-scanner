"""Sanity checks for the geometry the whole sim rests on."""
import numpy as np

from scansim import config
from scansim.geometry import Rig, xform


def rig():
    return Rig.from_config(config.load())


def test_undistort_roundtrip():
    c = rig().cams[0]
    px = np.array([[0, 0], [1279, 799], [640, 400], [100.25, 700.75]])
    back, _ = c.project_cam(c.undistort_to_rays(px) * 300)
    assert np.abs(back - px).max() < 1e-6


def test_cameras_converge():
    r = rig()
    wd = config.load()["rig"]["converge_mm"]
    for c in r.cams:
        axis = c.T_rig_cam[:3, 2]
        p = c.center_rig + axis * (wd - c.center_rig[2]) / axis[2]
        assert abs(p[0]) < 1e-6 and abs(p[1]) < 1e-6


def test_triangulation_exact():
    """A point on a laser plane projected into a camera triangulates back to itself."""
    r = rig()
    las, cam = r.lasers[0], r.cams[0]
    P = las.origin + 380 * las.d + 40 * las.u
    px, _ = cam.project_rig(P[None])
    ray = xform(cam.T_rig_cam, cam.undistort_to_rays(px)) - cam.center_rig
    X, _ = las.intersect(cam.center_rig, ray)
    assert np.linalg.norm(X[0] - P) < 1e-6


def test_x_pattern_planes_avoid_cameras():
    r = rig()
    for las in r.lasers:
        for cam in r.cams:
            assert abs(las.n @ cam.center_rig - las.offset) > 20


def test_rig_serialisation():
    r = rig()
    r2 = Rig.from_dict(r.to_dict())
    assert np.allclose(r.cams[1].T_rig_cam, r2.cams[1].T_rig_cam)
    assert np.allclose(r.lasers[1].n, r2.lasers[1].n)


def test_pose_chain_stays_orthonormal():
    """Constant-velocity prediction chained over many frames must not drift off SO(3)."""
    from scansim.geometry import inv_T, make_T, orthonormalize, rodrigues
    rng = np.random.default_rng(0)
    a = make_T(rodrigues([0.1, 0.2, 0.3]), [1, 2, 3])
    b = a @ make_T(rodrigues(rng.normal(0, 0.01, 3)), rng.normal(0, 1, 3))
    for _ in range(300):
        a, b = b, orthonormalize(b @ (inv_T(a) @ b))
    R = b[:3, :3]
    assert np.abs(R.T @ R - np.eye(3)).max() < 1e-12
