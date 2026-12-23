import numpy as np

from scansim.merge import kabsch, match_dots


def _rot(rng):
    q = rng.normal(size=4); q /= np.linalg.norm(q)
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def test_kabsch_exact():
    rng = np.random.default_rng(0)
    A = rng.uniform(-50, 50, (10, 3))
    R, t = _rot(rng), rng.normal(0, 20, 3)
    R2, t2 = kabsch(A, A @ R.T + t)
    assert np.allclose(R2, R, atol=1e-9) and np.allclose(t2, t, atol=1e-7)


def test_match_dots_finds_partial_overlap_without_ids():
    """Two scans see different but overlapping sets of the same stickers, shuffled, in different frames."""
    rng = np.random.default_rng(1)
    dots = rng.uniform(-90, 90, (90, 3))
    a = dots[:60]                                                   # scan A sees 60
    R, t = _rot(rng), rng.normal(0, 50, 3)
    b = dots[35:] @ R.T + t + rng.normal(0, 0.05, (55, 3))          # scan B sees 55, 25 shared, noisy
    b = b[rng.permutation(len(b))]
    T, n = match_dots(b, a)
    assert n >= 23
    back = (b - t) @ R                                               # B in A's frame (truth)
    assert np.abs(b @ T[:3, :3].T + T[:3, 3] - back).max() < 0.3


def test_match_dots_rejects_unrelated_sets():
    rng = np.random.default_rng(2)
    T, n = match_dots(rng.uniform(-90, 90, (40, 3)), rng.uniform(-90, 90, (40, 3)))
    assert n < 5
