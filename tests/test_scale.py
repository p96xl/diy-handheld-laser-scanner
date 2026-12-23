"""Any part size, any rig: the cover path and the auto pixel scaling."""
import numpy as np
import open3d as o3d
import pytest

from scansim import config as cfgmod
from scansim.coverpath import CoverPath, view_footprint_mm
from scansim.recon import resolve_scale


def _box_part(size):
    m = o3d.geometry.TriangleMesh.create_box(*size)
    m.translate((-size[0] / 2, -size[1] / 2, 0))
    m.compute_triangle_normals()
    return m


@pytest.mark.parametrize("size,conf", [((60, 40, 30), "config/rigs/mini.yaml"),
                                       ((200, 120, 90), None),
                                       ((2400, 1200, 1500), "config/rigs/large.yaml")])
def test_cover_path_stays_clear_and_faces_every_side(size, conf):
    cfg = cfgmod.load(conf, ["trajectory.mode=cover"])
    part = _box_part(size)
    S = cfg["rig"]["converge_mm"]
    cp = CoverPath(cfg, part, S, np.random.default_rng(0))
    rc = o3d.t.geometry.RaycastingScene()
    rc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(part))
    t = np.linspace(0, cp.duration, 400)
    P = np.array([cp.pose_base(x)[1] for x in t])
    Z = np.array([cp.pose_base(x)[0][:, 2] for x in t])
    d = rc.compute_signed_distance(o3d.core.Tensor(P.astype(np.float32))).numpy()
    assert d.min() > 0.4 * S                         # never closer than 0.4 x standoff, never inside
    assert P[:, 2].min() > 0                         # never under the table
    # the path looks at the part from all four sides and from above
    pos, dirs = cp.views
    for axis, sign in ((0, 1), (0, -1), (1, 1), (1, -1)):
        assert np.any(dirs[:, axis] * -sign > 0.5), (axis, sign)
    assert np.any(dirs[:, 2] < -0.5)
    # patches scale with the view, so a part 40x bigger doesn't need 1600x the viewpoints
    assert len(pos) < 60 * max(1, np.prod(np.array(size[:2]) / view_footprint_mm(cfg, S)))


def test_pixel_thresholds_follow_the_rig():
    ref = resolve_scale(cfgmod.load())["pipeline"]
    mini = resolve_scale(cfgmod.load("config/rigs/mini.yaml"))["pipeline"]
    large = resolve_scale(cfgmod.load("config/rigs/large.yaml"))["pipeline"]
    assert ref["px_scale"] == pytest.approx(1.0, abs=0.01) and ref["match_gate_px"] == 15
    assert mini["px_scale"] > 2.5 and mini["dot_area_px"][1] > 5 * ref["dot_area_px"][1]
    assert large["px_scale"] < 0.6 and large["match_gate_px"] >= 10
    assert mini["depth_range_mm"][0] < 220 < mini["depth_range_mm"][1]
    assert large["depth_range_mm"][0] < 700 < large["depth_range_mm"][1]
