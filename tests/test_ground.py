import numpy as np

from scansim.recon import remove_ground


# scanner positions: an orbit at 45 deg elevation around the part, plus a pass overhead
_a = np.linspace(0, 2 * np.pi, 60, endpoint=False)
ORBIT = np.r_[np.c_[270 * np.cos(_a), 270 * np.sin(_a), np.full(60, 300.0)], [[0, 0, 400]]]


def _box(rng, n, lo, hi):
    """Points on the surface of a box (top + 4 sides)."""
    lo, hi = np.array(lo, float), np.array(hi, float)
    p = rng.uniform(lo, hi, (n, 3))
    face = rng.integers(0, 5, n)
    p[face == 0, 2] = hi[2]
    p[face == 1, 0] = lo[0]
    p[face == 2, 0] = hi[0]
    p[face == 3, 1] = lo[1]
    p[face == 4, 1] = hi[1]
    return p


def test_table_under_a_part_is_removed_even_when_small():
    rng = np.random.default_rng(0)
    part = _box(rng, 60000, (-40, -40, 0), (40, 40, 120))
    table = np.c_[rng.uniform(-150, 150, (6000, 2)), rng.normal(0, 0.1, 6000)]   # ~9% of the cloud
    keep, ground, info = remove_ground(np.r_[part, table], scanner_at=ORBIT)
    assert info["found"] and abs(info["normal"][2]) > 0.99
    assert len(ground) >= 5900 and np.all(keep[:, 2] > 1.0)
    assert len(keep) > 0.97 * len(part)


def test_flat_top_of_a_part_is_not_ground():
    rng = np.random.default_rng(1)
    top = np.c_[rng.uniform(-80, 80, (40000, 2)), np.full(40000, 30.0)]          # big flat lid, no table
    sides = _box(rng, 200000, (-80, -80, 0), (80, 80, 30))
    pts = np.r_[top, sides]
    keep, ground, info = remove_ground(pts, scanner_at=ORBIT)
    # the lid must survive; at most a sliver at the very bottom of the sides (where a table would be) goes
    assert np.sum(np.abs(keep[:, 2] - 30.0) < 0.01) >= 40000          # the whole lid
    # with no table in view, the plane under the walls' bottom edge is where the table would be: losing the
    # lowest few mm of the walls there is expected (as on a real table); nothing higher may go
    assert len(ground) == 0 or ground[:, 2].max() < 8.0


def test_small_table_under_a_tall_part_is_found_not_a_tilted_slice():
    """A part standing on end: tall, with big flat faces, and only a few % of the cloud is table."""
    rng = np.random.default_rng(3)
    part = _box(rng, 600000, (-45, -75, 0), (45, 75, 195))          # ~5 pts/mm², like a real scan
    table = np.c_[rng.uniform(-150, 150, (12000, 2)), rng.normal(0, 0.1, 12000)]  # ~2%
    keep, ground, info = remove_ground(np.r_[part, table], scanner_at=ORBIT)
    assert info["found"] and info["normal"][2] > 0.999
    assert len(keep) > 0.98 * len(part)
