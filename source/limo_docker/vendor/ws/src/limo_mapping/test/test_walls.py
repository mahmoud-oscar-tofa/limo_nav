import math

import numpy as np

from limo_mapping.walls import OCC, Segment, drop_shadows, merge, straighten


def room(noise=0, seed=1):
    """A 4 x 3 m room (5 cm cells) with walls one or two cells wide that wander by a cell."""
    rng = np.random.default_rng(seed)
    g = np.full((70, 90), -1, np.int8)
    g[5:65, 5:85] = 0
    for c in range(5, 85):
        g[5 + (rng.random() < noise), c] = 100
        g[64 - (rng.random() < noise), c] = 100
    for r in range(5, 65):
        g[r, 5 + (rng.random() < noise)] = 100
        g[r, 84 - (rng.random() < noise)] = 100
    return g


def test_wandering_walls_become_four_straight_lines():
    out, segs = straighten(room(noise=0.4), 0.05)
    long = [s for s in segs if s.length > 2.5]
    assert len(long) == 4
    for s in long:                       # all axis aligned
        assert min(abs(math.sin(s.angle)), abs(math.cos(s.angle))) < 0.02
    rows = np.nonzero((out[:, 40] >= OCC))[0]
    assert len(rows) == 4                # top and bottom wall: two cells each, no stray cells


def test_specks_go_furniture_stays():
    g = room()
    g[30, 40] = 100                      # a stray return
    g[20:24, 20:24] = 100                # a box, 20 x 20 cm
    out, _ = straighten(g, 0.05)
    assert out[30, 40] == 0
    assert (out[20:24, 20:24] >= OCC).all()


def test_door_gap_stays_open_small_gap_closes():
    g = room()
    g[5, 30:48] = 0                      # 0.9 m door in the bottom wall
    g[5, 60:62] = 0                      # 10 cm gap: missed returns
    out, _ = straighten(g, 0.05)
    assert (out[4:7, 35:43] < OCC).all()
    assert (out[4:7, 60:62] >= OCC).any()


def test_merge_and_shadows():
    a, b = Segment(0, 0, 1, 0), Segment(1.2, 0.02, 2, 0.02)
    m = merge([a, b], tol=0.06, merge_gap=0.25)
    assert len(m) == 1 and abs(m[0].length - 2.0) < 0.05
    assert len(drop_shadows([Segment(0, 0, 3, 0), Segment(1, 0.1, 2, 0.1)])) == 1
    assert len(drop_shadows([Segment(0, 0, 3, 0), Segment(1, 0.4, 2, 0.4)])) == 2
