import math

import numpy as np

from limo_mapping.frontier import Grid, choose, dilate, find, path_lengths

RES = 0.05


def room(width_m=4.0, height_m=3.0, margin_m=1.0):
    """A grid with a known, walled room (free inside, walls 1 cell thick) and unknown around it."""
    w, h = round((width_m + 2 * margin_m) / RES), round((height_m + 2 * margin_m) / RES)
    cells = np.full((h, w), -1, dtype=np.int16)
    m = round(margin_m / RES)
    rw, rh = round(width_m / RES), round(height_m / RES)
    cells[m:m + rh, m:m + rw] = 100
    cells[m + 1:m + rh - 1, m + 1:m + rw - 1] = 0
    return cells, m, rw, rh


def grid_of(cells):
    return Grid(RES, 0.0, 0.0, cells.shape[1], cells.shape[0], cells.ravel())


def centre(m, rw, rh):
    return (m + rw / 2) * RES, (m + rh / 2) * RES


def test_closed_room_has_no_frontier():
    cells, m, rw, rh = room()
    assert find(grid_of(cells), *centre(m, rw, rh)) == []


def test_door_into_the_unknown_is_a_frontier():
    cells, m, rw, rh = room()
    door = slice(m + rh // 2 - 8, m + rh // 2 + 8)              # 0.8 m wide, in the right wall
    cells[door, m + rw - 1] = 0
    found = find(grid_of(cells), *centre(m, rw, rh))
    assert len(found) == 1
    f = found[0]
    assert abs(f.cx - (m + rw - 0.5) * RES) < 0.1                # the frontier is the doorway
    assert math.isfinite(f.path) and f.x <= f.cx + 1e-6          # the robot stands at or inside the door
    assert abs(f.yaw) < math.radians(10)                         # facing out, into the unknown


def test_gap_narrower_than_the_robot_is_not_reachable():
    cells, m, rw, rh = room()
    gap = slice(m + rh // 2 - 2, m + rh // 2 + 2)                # 0.2 m: the LiDAR sees through, the robot does not fit
    cells[gap, m + rw - 1] = 0
    cells[gap, m + rw - 1 - 12:m + rw - 1] = 0
    # a narrow corridor leading to the gap, walled on both sides
    cells[m + rh // 2 - 3, m + rw - 13:m + rw] = 100
    cells[m + rh // 2 + 2, m + rw - 13:m + rw] = 100
    assert find(grid_of(cells), *centre(m, rw, rh), robot_radius=0.22) == []


def test_small_frontiers_are_ignored_and_blacklist_works():
    cells, m, rw, rh = room()
    cells[m + 10:m + 13, m + rw - 1] = 0                       # 0.15 m crack
    g, (x, y) = grid_of(cells), centre(m, rw, rh)
    assert find(g, x, y, min_size=0.3) == []
    cells[m + rh // 2 - 8:m + rh // 2 + 8, m + rw - 1] = 0     # and a real door
    g = grid_of(cells)
    door = find(g, x, y, min_size=0.3)
    assert len(door) == 1
    assert find(g, x, y, blacklist=[(door[0].cx, door[0].cy)]) == []


def test_full_takes_the_nearest_fast_the_biggest_per_metre():
    cells, m, rw, rh = room(width_m=6.0)
    cells[m + rh // 2 - 4:m + rh // 2 + 4, m] = 0               # small door, left wall (0.4 m)
    cells[m + 2:m + rh - 2, m + rw - 1] = 0                     # big opening, right wall (2.6 m)
    x, y = (m + 20) * RES, (m + rh / 2) * RES                   # robot near the left wall
    found = find(grid_of(cells), x, y, min_size=0.3)
    assert len(found) == 2
    assert choose(found, 'full').cx < x                         # nearest: the small door on the left
    assert choose(found, 'fast').cx > x                         # most per metre: the big opening


def test_path_lengths_and_dilate():
    passable = np.ones((5, 5), dtype=bool)
    passable[1:4, 2] = False
    seeds = np.zeros_like(passable)
    seeds[2, 0] = True
    d = path_lengths(passable, seeds, 1.0)
    assert d[2, 4] == 8.0                                       # around the wall (4-connected)
    assert np.isinf(d[2, 2])
    m = np.zeros((5, 5), dtype=bool)
    m[2, 2] = True
    assert dilate(m, 1).sum() == 9 and not dilate(m, 1)[0, 0]


def test_speckle_is_no_frontier():
    """Single unknown cells and thin unknown lines inside free space (LiDAR rays fanning out far
    away) are no frontier; a real unknown area next to them still is."""
    cells = np.zeros((60, 60), dtype=np.int16)
    cells[0, :] = cells[-1, :] = cells[:, 0] = cells[:, -1] = 100
    cells[10:50:3, 10:50:3] = -1          # speckle
    cells[30, 12:48] = -1                 # a thin line of unknown cells
    g = Grid(0.05, 0.0, 0.0, 60, 60, cells.ravel())
    assert find(g, 1.5, 1.0) == []
    cells[20:40, 45:59] = -1              # a real unknown area by the right wall
    g = Grid(0.05, 0.0, 0.0, 60, 60, cells.ravel())
    fs = find(g, 1.5, 1.0)
    assert len(fs) == 1 and fs[0].cx > 2.0


def disc(radius_cells, sector_deg=360, size=80):
    """What the robot knows after one scan: free within radius, in front (+x) within +-sector/2."""
    cells = np.full((size, size), -1, dtype=np.int16)
    rr, cc = np.mgrid[0:size, 0:size]
    c = size // 2
    angle = np.degrees(np.arctan2(rr - c, cc - c))
    cells[((rr - c) ** 2 + (cc - c) ** 2 <= radius_cells ** 2) & (np.abs(angle) <= sector_deg / 2)] = 0
    cells[(rr - c) ** 2 + (cc - c) ** 2 <= 4] = 0                  # where the robot stands
    return grid_of(cells), (c + 0.5) * RES, (c + 0.5) * RES


def test_frontier_all_around_the_robot_comes_in_pieces_facing_out():
    """At the start the robot knows only a disc around itself: one frontier all around it, without a
    direction (the old goal: where the robot already stands, reached again and again). In pieces each
    has its own middle and faces out."""
    for radius in (10, 18, 30):                                    # 0.5, 0.9, 1.5 m: short ones too
        g, x, y = disc(radius)
        whole = find(g, x, y, piece=0)                             # not split: the old behaviour
        assert len(whole) == 1 and abs(whole[0].yaw) < 1e-9        # atan2(0, 0): no direction
        found = find(g, x, y)
        assert len(found) >= 3, radius
        for f in found:
            out = math.atan2(f.cy - y, f.cx - x)                   # from the robot to the piece
            assert abs(math.remainder(f.yaw - out, 2 * math.pi)) < math.radians(60), (radius, f)
        assert len({round(math.degrees(f.yaw) / 45) % 8 for f in found}) >= 3


def test_one_scan_at_the_start_turns_the_robot_to_look_behind():
    """After one scan (LiDAR: 220 degrees in front) the pieces include ones facing backwards."""
    g, x, y = disc(30, sector_deg=220)
    found = find(g, x, y)
    assert len(found) >= 3
    assert any(abs(f.yaw) > math.radians(100) for f in found)       # behind the robot
    assert all(math.isfinite(f.path) for f in found)


def test_short_frontiers_are_not_split():
    cells, m, rw, rh = room(width_m=6.0)
    cells[m + 2:m + rh - 2, m + rw - 1] = 0                       # 2.6 m opening: one frontier
    assert len(find(grid_of(cells), *centre(m, rw, rh))) == 1
