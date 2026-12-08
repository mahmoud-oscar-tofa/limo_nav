"""live_map / bump_guard logic without ROS:  python3 -m pytest test/  (from source/limo_nav2)."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from live_map_core import (Grid, LiveGrid, clearing_ranges, front_points, move_into,  # noqa: E402
                           scan_progress)

RES = 0.05


def room(box=True):
    """6 x 4 m room (walls), origin (0, 0), a box face at x = 3.0 m across y 1.5..2.5 m."""
    g = Grid(RES, 0.0, 0.0, 120, 80)
    data = np.zeros((80, 120), dtype=np.int8)
    data[0, :] = data[-1, :] = 100
    data[:, 0] = data[:, -1] = 100
    if box:
        data[30:50, 60] = 100           # x = 3.0 .. 3.05, y = 1.5 .. 2.5
    return g, data


def cast(data, g, lx, ly, angles):
    """Ranges a perfect LiDAR at (lx, ly) would measure in this grid."""
    out = []
    for a in angles:
        for s in np.arange(0.0, 10.0, RES / 4):
            c = g.cell(lx + math.cos(a) * s, ly + math.sin(a) * s)
            if c is None or data[c] >= 65:
                out.append(s)
                break
    return np.array(out)


def test_moved_box_becomes_free_after_enough_scans():
    g, with_box = room(box=True)
    _, without = room(box=False)
    live = LiveGrid(votes=10)
    live.set_map(g, with_box)
    angles = np.linspace(-0.4, 0.4, 60)
    ranges = cast(without, g, 1.0, 2.0, angles)      # the box is gone: beams reach the far wall
    for i in range(9):
        live.add_scan(1.0, 2.0, angles, ranges)
    assert not live.freed().any()                     # 9 scans: not yet
    assert live.add_scan(1.0, 2.0, angles, ranges)    # the 10th changes it
    freed = live.freed()
    assert freed[35:45, 60].all()                     # the middle of the box face is free
    assert not freed[:, -1].any()                     # the far wall, where the beams end, is not
    assert (live.live()[35:45, 60] == 0).all()


def test_box_still_there_keeps_its_cells():
    g, with_box = room(box=True)
    live = LiveGrid(votes=3)
    live.set_map(g, with_box)
    angles = np.linspace(-0.4, 0.4, 60)
    ranges = cast(with_box, g, 1.0, 2.0, angles)      # beams end on the box
    for _ in range(20):
        live.add_scan(1.0, 2.0, angles, ranges)
    assert not live.freed()[30:50, 60].any()


def test_a_beam_ending_on_a_freed_cell_brings_it_back():
    g, with_box = room(box=True)
    _, without = room(box=False)
    live = LiveGrid(votes=2)
    live.set_map(g, with_box)
    angles = np.linspace(-0.2, 0.2, 30)
    for _ in range(3):
        live.add_scan(1.0, 2.0, angles, cast(without, g, 1.0, 2.0, angles))
    assert live.freed()[38:42, 60].all()
    live.add_scan(1.0, 2.0, angles, cast(with_box, g, 1.0, 2.0, angles))   # the box is back
    assert not live.freed()[38:42, 60].any()


def test_grazing_beams_do_not_erase_a_wall():
    """Beams nearly parallel to the bottom wall, seen 4 cm off (localization error): they cross the
    wall's cells lengthwise and end on it. The wall must stay."""
    g, data = room(box=False)
    live = LiveGrid(votes=3)
    live.set_map(g, data)
    angles = np.linspace(-0.25, -0.1, 20)
    ranges = cast(data, g, 1.0, 0.45, angles) + 0.0
    for _ in range(10):
        live.add_scan(1.0, 0.41, angles, ranges)      # the pose is off by 4 cm
    assert not live.freed()[0, :].any()


def test_virtual_walls_are_lethal_and_only_cleared_on_request():
    g, data = room(box=False)
    live = LiveGrid(votes=1)
    live.set_map(g, data)
    live.add_virtual([(2.02, 2.02), (2.02, 2.07)])
    angles = np.linspace(-0.3, 0.3, 40)
    for _ in range(5):
        live.add_scan(1.0, 2.0, angles, cast(data, g, 1.0, 2.0, angles))   # beams pass over it
    assert live.live()[40, 40] == 100 and live.live()[41, 40] == 100
    v = live.virtual_only()
    assert v[40, 40] == 100 and (v == -1).sum() == v.size - 2
    assert live.clear_virtual() == 2
    assert live.live()[40, 40] == 0


def test_votes_follow_the_map_when_it_grows():
    g, data = room(box=True)
    live = LiveGrid(votes=1)
    live.set_map(g, data)
    angles = np.linspace(-0.2, 0.2, 30)
    _, without = room(box=False)
    live.add_scan(1.0, 2.0, angles, cast(without, g, 1.0, 2.0, angles))
    assert live.freed()[38:42, 60].all()
    bigger = Grid(RES, -1.0, -0.5, 160, 100)          # grown by 1 m left and 0.5 m down
    data2 = np.full((100, 160), -1, dtype=np.int8)
    data2[10:90, 20:140] = data
    live.set_map(bigger, data2)
    assert live.freed()[48:52, 80].all()              # same place in the world


def test_move_into_without_overlap_is_empty():
    a = Grid(RES, 0, 0, 10, 10)
    b = Grid(RES, 100, 100, 10, 10)
    assert not move_into(np.ones((10, 10), dtype=np.uint8), a, b).any()


def test_clearing_ranges_turns_only_long_runs_into_inf():
    r = [1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 2.0, math.inf, math.nan, 0.01, 0.0, 0.0, 3.0]
    out = clearing_ranges(r, 0.03, 12.0, min_run=5)
    assert out[1] == 0.0                              # a single dropout stays 0.0
    assert np.isinf(out[3:9]).all()                   # 6 in a row: open space
    assert out[9] == 2.0 and out[15] == 3.0
    assert np.isinf(out[10:15]).all()                 # inf, nan, below range_min, 0.0: 5 in a row


def test_scan_progress():
    n = 101
    a0, inc = -0.5, 0.01
    angles = a0 + inc * np.arange(n)
    wall = 2.0 / np.cos(angles)                       # a wall 2 m ahead
    nearer = 1.8 / np.cos(angles)
    assert abs(scan_progress(wall, nearer, a0, inc, 0.5, 0.03, 12.0) - 0.2) < 0.03
    assert abs(scan_progress(wall, wall, a0, inc, 0.5, 0.03, 12.0)) < 1e-9
    blank = np.zeros(n)
    assert scan_progress(wall, blank, a0, inc, 0.5, 0.03, 12.0) is None   # nothing to compare


def test_front_points():
    pts = front_points(0.19, 0.12, depth=0.05, spacing=0.04)
    assert len(pts) == 14
    assert min(y for _, y in pts) == -0.12 and max(y for _, y in pts) == 0.12
    assert {x for x, _ in pts} == {0.19, 0.24}


def test_scan_progress_after_turning_in_place():
    """Turning on the spot in front of a wall is no progress, once the turn is accounted for."""
    n, a0, inc = 263, -1.919862, 0.0146461
    angles = a0 + inc * np.arange(n)

    def wall(dist, yaw):          # a wall at x = dist (world), robot at the origin heading yaw
        rel = angles + yaw
        r = np.where(np.cos(rel) > 0.2, dist / np.maximum(np.cos(rel), 1e-9), 0.0)
        return r
    before, after = wall(1.0, 0.0), wall(1.0, 0.3)
    naive = scan_progress(before, after, a0, inc, 0.5, 0.03, 12.0)
    fixed = scan_progress(before, after, a0, inc, 0.5, 0.03, 12.0, turned=0.3)
    assert abs(naive) > 0.02                       # without it a turn looks like moving
    assert abs(fixed) < 0.01
