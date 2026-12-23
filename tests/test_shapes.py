"""Hot shape detection: straight laser lines on a plane -> a plane from one frame; arcs on a cylinder."""
import numpy as np

from scansim.shapes import frame_planes, hot_segments, _merge_planes


def _string(p0, d, n, step, noise, rng):
    t = np.arange(n) * step
    return p0 + np.outer(t, d) + rng.normal(0, noise, (n, 3))


def _uv(n, x0=0.0):
    return np.c_[np.full(n, x0) + np.arange(n) * 0.7, np.arange(n, dtype=float)]


def test_two_lasers_on_one_plane_give_a_plane_from_one_frame():
    rng = np.random.default_rng(0)
    n = np.array([0.1, -0.2, 1.0]); n /= np.linalg.norm(n)
    u = np.cross(n, [1, 0, 0]); u /= np.linalg.norm(u)
    v = np.cross(n, u)
    c = np.array([5.0, -3.0, 380.0])
    A = _string(c - 15 * (u + v) / 1.414, (u + v) / 1.414, 80, 0.45, 0.05, rng)
    B = _string(c - 15 * (u - v) / 1.414 + 0.3 * u, (u - v) / 1.414, 80, 0.45, 0.05, rng)
    X = np.r_[A, B]
    segs = hot_segments(X, np.r_[_uv(80), _uv(80, 300)], np.r_[np.zeros(80, int), np.ones(80, int)], {}, 0.317)
    assert sum(s["kind"] == "line" for s in segs) >= 2
    pl = frame_planes(segs)
    assert pl and abs(abs(pl[0]["n"] @ n) - 1) < 1e-3


def test_curved_line_is_not_called_straight_and_arcs_are_found():
    rng = np.random.default_rng(1)
    th = np.linspace(0, 1.6, 120)
    R = 8.0
    X = np.c_[R * np.cos(th), R * np.sin(th), np.full(120, 380.0)] + rng.normal(0, 0.03, (120, 3))
    segs = hot_segments(X, _uv(120), np.zeros(120, int), {}, 0.317)
    assert not any(s["kind"] == "line" and s["length"] > 6 for s in segs)
    arcs = [s for s in segs if s["kind"] == "arc"]
    assert arcs and abs(arcs[0]["radius"] - R) < 0.3


def test_plane_merge_needs_several_frames():
    rng = np.random.default_rng(2)
    n = np.array([0, 0, 1.0])
    cands = [dict(k=k, n=n + rng.normal(0, 1e-3, 3), c=np.array([rng.uniform(-5, 5), rng.uniform(-5, 5), 0.0]),
                  rms=0.05, n_pts=100, view=np.array([0, 0, 300.0])) for k in range(2)]
    lines = [(k, np.c_[rng.uniform(-10, 10, (50, 2)) * [1, 0], np.zeros(50)] + [0, k, 0], np.array([1.0, 0, 0]), 0.05,
              np.array([0, 0, 300.0])) for k in range(2)]
    assert _merge_planes(cands, lines) == []                 # 2 frames: not enough to trust
