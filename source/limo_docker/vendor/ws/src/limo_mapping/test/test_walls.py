import math

import numpy as np

from limo_mapping.walls import OCC, Segment, drop_shadows, merge, only_walls, wall_points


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


def test_walls_stay_exactly_where_they_were_measured():
    g = room(noise=0.4)                  # the walls wander by a cell: no straight line is made of them
    assert (wall_points(g, 0.05) == g).all()


def test_a_wall_that_is_a_bit_askew_keeps_all_its_points():
    g = room()
    g[64, 5:85] = -1                     # the top wall: 3 deg off, 4 cells from one end to the other
    for c in range(5, 85):
        r = 60 + (c - 5) // 20
        g[r, c], g[r + 1:65, c] = 100, -1
    out = wall_points(g, 0.05)
    assert all(out[60 + (c - 5) // 20, c] == 100 for c in range(5, 85))


def test_gaps_stay_as_they_are():
    g = room()
    g[5, 30:48] = 0                      # 0.9 m door in the bottom wall
    g[5, 60:62] = 0                      # 10 cm the LiDAR never saw
    assert (wall_points(g, 0.05) == g).all()


def test_merge_and_shadows():
    a, b = Segment(0, 0, 1, 0), Segment(1.2, 0.02, 2, 0.02)
    m = merge([a, b], tol=0.06, merge_gap=0.25)
    assert len(m) == 1 and abs(m[0].length - 2.0) < 0.05
    assert len(drop_shadows([Segment(0, 0, 3, 0), Segment(1, 0.1, 2, 0.1)])) == 1
    assert len(drop_shadows([Segment(0, 0, 3, 0), Segment(1, 0.4, 2, 0.4)])) == 2


def test_only_what_looks_like_a_wall_is_one():
    bottom, left = Segment(0, 0, 4, 0), Segment(0, 0, 0, 3)
    jamb = Segment(4.3, 0, 4.8, 0)                              # beside a small gap
    slanted = Segment(3, 1, 3.4, 2.3)                           # 17 deg off: a row of tables
    double = Segment(0.25, 1, 0.25, 2)                          # a cupboard against the wall
    alone = Segment(2, 1.5, 2.6, 1.5)                           # 60 cm in the middle of the room
    assert only_walls([bottom, left, jamb, slanted, double, alone]) == [bottom, left, jamb]


def test_furniture_is_left_out_walls_stay():
    g = room()
    g[30:42, 30:50] = -1                 # a cupboard in the room, 1.0 x 0.6 m: only its sides are seen
    g[30, 30:50] = g[41, 30:50] = 100
    g[30:42, 30] = g[30:42, 49] = 100
    g[20:22, 20:22] = 100                # a table leg
    g[40, 70] = 100                      # a stray return
    clean = wall_points(g, 0.05)
    assert (clean[10:60, 10:80] == 0).all()
    assert (clean[5, 5:85] >= OCC).all() and (clean[5:65, 5] >= OCC).all()


def test_a_far_wall_of_single_cells_stays():
    g = room()
    g[64, 5:85] = 0
    g[64, 5:85:3] = 100                  # the top wall seen from afar: one cell in three, 15 cm apart
    out = wall_points(g, 0.05)
    assert (out[64, 5:85:3] >= OCC).all()


def test_an_empty_map_has_no_walls():
    assert (wall_points(np.full((20, 20), -1, np.int8), 0.05) == -1).all()
