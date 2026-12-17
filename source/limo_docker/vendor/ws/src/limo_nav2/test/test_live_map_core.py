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


def test_noise_is_cleaned_from_the_map():
    g, data = room(box=False)
    data[40, 30] = 100              # a stray return in the middle of the room
    data[20, 80] = -1               # a gap between beams
    data[10:13, 10:13] = 100        # a real (3 x 3) post
    live = LiveGrid()
    live.set_map(g, data)
    out = live.live()
    assert out[40, 30] == 0 and out[20, 80] == 0
    assert (out[10:13, 10:13] == 100).all()
    assert (out[0, :] == 100).all()  # walls stay


def test_new_object_is_added_and_removed_again():
    g, empty = room(box=False)
    _, with_box = room(box=True)
    live = LiveGrid(add_votes=4)
    live.set_map(g, empty)           # mapped without the box
    angles = np.linspace(-0.4, 0.4, 60)
    on_box = cast(with_box, g, 1.0, 2.0, angles)
    changed = [live.add_scan(1.0, 2.0, angles, on_box) for _ in range(2)]
    assert changed == [False, True]  # 2 scans: +2 each -> 4
    assert (live.live()[35:45, 60] == 100).all()
    free = cast(empty, g, 1.0, 2.0, angles)        # the box is taken away again
    for _ in range(5):
        live.add_scan(1.0, 2.0, angles, free)
    assert not live.added().any()
    assert (live.live()[35:45, 60] == 0).all()


def test_wall_hits_do_not_thicken_walls():
    g, data = room(box=False)
    live = LiveGrid(add_votes=1)
    live.set_map(g, data)
    angles = np.linspace(-0.4, 0.4, 60)
    ranges = cast(data, g, 1.0, 2.0, angles) - 0.06   # localization 6 cm off: ends in front of the wall
    for _ in range(5):
        live.add_scan(1.0, 2.0, angles, ranges)
    assert not live.added().any()


def test_low_obstacle_from_depth_stays_until_floor_seen():
    g, data = room(box=False)
    live = LiveGrid(votes=1, low_votes=2)
    live.set_map(g, data)
    stick = [(2.0, y) for y in np.arange(1.7, 2.3, 0.02)]
    assert live.add_low(stick, [])                  # +2: marked at once
    r, c = g.cell(2.0, 2.0)
    assert live.live()[r, c] == 100 and live.virtual_only()[r, c] == 100
    angles = np.linspace(-0.4, 0.4, 60)            # the LiDAR passes over it: still there
    for _ in range(5):
        live.add_scan(1.0, 2.0, angles, cast(data, g, 1.0, 2.0, angles))
    assert live.live()[r, c] == 100
    live.add_low([], stick)                         # floor seen: 2 -> 1, gone
    assert live.live()[r, c] == 0
    live.add_low(stick, [])
    assert live.clear_low() > 0 and live.live()[r, c] == 0


def test_no_low_obstacle_under_the_robot():
    g, data = room(box=False)
    live = LiveGrid(low_votes=2)
    live.set_map(g, data)
    live.add_low([(2.0, 2.0), (2.1, 2.0), (3.0, 2.0)], [])
    live.free_robot(2.0, 2.0, 0.22)
    assert not live.low_cells()[g.cell(2.0, 2.0)] and not live.low_cells()[g.cell(2.1, 2.0)]
    assert live.low_cells()[g.cell(3.0, 2.0)]


def test_where_it_drove_stays_floor():
    g, data = room(box=False)
    live = LiveGrid(low_votes=2)
    live.set_map(g, data)
    for x in np.arange(1.0, 2.0, 0.05):             # drove along y = 2 from x = 1 to 2
        live.free_robot(x, 2.0, 0.22)
    data[35:46, 30] = 100                            # later the map puts a wall across it at x = 1.5 ...
    live.set_map(g, data)
    for _ in range(3):                               # ... and the camera something low at (1.2, 2.0)
        live.add_low([(1.2, 2.0)], [])
    out = live.live(robot=(5.0, 2.0))
    assert out[g.cell(1.5, 2.0)] == 0 and out[g.cell(1.2, 2.0)] == 0
    for _ in range(3):                               # 0.5 m beside the track: still an obstacle
        live.add_low([(1.2, 2.5)], [])
    assert live.live(robot=(5.0, 2.0))[g.cell(1.2, 2.5)] == 100
    live.add_virtual([(1.5, 2.0)])                   # a virtual wall wins
    assert live.live(robot=(5.0, 2.0))[g.cell(1.5, 2.0)] == 100


def test_edits_survive_a_restart():
    g = Grid(0.05, 0.0, 0.0, 40, 40)
    data = np.zeros((40, 40), np.int8)
    data[20, :] = 100
    a = LiveGrid(votes=3)
    a.set_map(g, data.ravel())
    a.votes[20, 5] = 3                   # seen through 3 times: freed
    a.hits[5, 30] = a.add_votes          # new obstacle
    edits = a.export_edits()
    assert len(edits['freed']) == 1 and len(edits['added']) == 1
    b = LiveGrid(votes=3)
    b.set_map(g, data.ravel())
    assert b.import_edits(edits) == 2
    out = b.live()
    assert out[20, 5] == 0 and out[5, 30] == 100


def test_thin_legs_stay_until_the_lidar_sees_through_them():
    g, raw = room(box=False)
    raw[40, 40] = 100                                           # one cell: a leg, or a stray return
    raw[2, 50] = 100                                            # next to the wall: its ragged edge
    _, tidy = room(box=False)                                   # a tidied map may have lost both
    live = LiveGrid(votes=3)
    live.set_map(g, tidy, raw)
    assert live.live()[40, 40] == 100 and live.live()[2, 50] == 0
    angles = np.linspace(-0.4, 0.4, 60)
    for _ in range(3):                                          # it was a stray return
        live.add_scan(1.0, 2.0, angles, cast(tidy, g, 1.0, 2.0, angles))
    assert live.live()[40, 40] == 0


def test_a_thin_leg_counts_although_most_beams_miss_it():
    g, empty = room(box=False)
    live = LiveGrid(add_votes=4)
    live.set_map(g, empty)
    angles = np.linspace(-0.02, 0.02, 9)                        # all through the cell at (3.0, 2.0)
    ranges = cast(empty, g, 1.0, 2.02, angles)
    ranges[4] = 2.02                                            # one of them hits the leg
    for _ in range(2):
        live.add_scan(1.0, 2.02, angles, ranges)
    assert live.live()[g.cell(3.02, 2.02)] == 100


def test_scattered_returns_around_a_leg_are_an_obstacle():
    g, empty = room(box=False)
    live = LiveGrid()
    live.set_map(g, empty)
    angles = np.linspace(-0.3, 0.3, 61)
    leg = [(2.0, 2.0), (2.03, 2.04), (1.98, 2.06), (2.04, 1.97), (2.01, 2.02)]     # a little off every time
    for i, (x, y) in enumerate(leg):
        ranges = cast(empty, g, 1.0, 2.0, angles)
        a = math.atan2(y - 2.0, x - 1.0)
        b = int(np.argmin(abs(angles - a)))
        ranges[b] = math.hypot(x - 1.0, y - 2.0)                   # one beam of the scan hits the leg
        live.add_scan(1.0, 2.0, angles, ranges)
        if i == 0:
            assert not live.clusters().any()                      # one return is no obstacle
    assert live.live()[g.cell(2.0, 2.0)] == 100
    assert live.virtual_only()[g.cell(2.0, 2.0)] == 100            # the controller avoids it too
    unknown = LiveGrid()
    unknown.set_map(g, np.full_like(empty, -1))
    assert unknown.live((1.0, 1.0), robot_radius=0.2)[g.cell(1.0, 1.0)] == 0       # its own spot is floor
    assert unknown.live((1.0, 1.0), robot_radius=0.2)[g.cell(2.0, 1.0)] == -1      # the rest stays unknown
    robot = (2.1, 2.0)                                             # the robot stands there: never shut in
    assert live.live(robot, robot_radius=0.2)[g.cell(2.0, 2.0)] == 0
    assert live.virtual_only(robot=robot, robot_radius=0.2)[g.cell(2.0, 2.0)] == -1
    for _ in range(live.stray_decay * live.stray_max):             # nothing there any more: it fades
        live.add_scan(1.0, 2.0, angles, cast(empty, g, 1.0, 2.0, angles))
    assert not live.clusters().any()


def test_chairs_the_camera_saw_are_obstacles():
    g, data = room(box=False)
    live = LiveGrid()
    live.set_map(g, data)
    live.things = [(3.0, 2.0, 0.25)]
    assert live.live()[g.cell(3.1, 2.1)] == 100 and live.live()[g.cell(3.4, 2.0)] == 0
    assert live.live(robot=(3.2, 2.0))[g.cell(3.1, 2.0)] == 0   # the robot stands next to it: it can leave


def test_pushing_leaves_only_walls_and_what_did_not_move_lethal():
    g, data = room(box=True)
    walls = data >= 65
    walls[30:50, 60] = False                                    # the box is not a wall
    live = LiveGrid()
    live.set_map(g, data, walls=walls)
    assert live.live()[40, 60] == 100
    out = live.live(push=True)
    assert out[40, 60] == 99 and out[0, 60] == 100
    near = live.virtual_only(push=True)
    assert near[40, 60] == -1 and near[0, 60] == 100
    live.add_virtual([(3.02, 2.02)])                            # pushed, and it did not move
    assert live.live(push=True)[40, 60] == 100 and live.virtual_only(push=True)[40, 60] == 100


def test_gaps_between_poles_are_closed_doors_are_not():
    g, data = room(box=False)
    for r, c in ((30, 30), (30, 38), (38, 30), (38, 38)):       # the legs of a chair, 0.4 m apart
        data[r:r + 2, c:c + 2] = 100                            # (one lone cell would count as noise)
    data[1:33, 80] = data[47:79, 80] = 100                      # a wall with a door of 0.7 m
    live = LiveGrid(min_gap=0.5)
    live.set_map(g, data)
    out = live.live()
    assert (out[30, 30:40] == 100).all() and (out[30:40, 30] == 100).all()
    assert (out[33:47, 80] == 0).all()
    assert (out[20, 5:75] == 0).all()                           # open floor stays open
    inside = live.live(robot=(34.5 * RES, 30.5 * RES))          # the robot stands between two legs
    assert inside[30, 34] == 0
    live.min_gap = 0.0
    assert live.live()[30, 34] == 0


def test_noise_specks_do_not_close_the_floor():
    g, data = room(box=False)
    data[10:70:6, 10:110:6] = 100                               # lone specks 0.3 m apart all over the floor
    for dc in (9, 10, 11):                                      # unknown above each: clean() keeps them
        data[9:70:6, dc:dc + 100:6] = -1
    live = LiveGrid(min_gap=0.5)
    live.set_map(g, data)
    out = live.live()
    assert out[13, 13] == 0 and out[10, 13] == 0                # between them: still floor


def test_floor_the_camera_saw_is_cheaper_to_plan_over():
    g, data = room(box=False)
    live = LiveGrid(low_votes=2)
    live.set_map(g, data)
    live.add_low([], [(2.0, 2.0)])
    seen, other = g.cell(2.0, 2.0), g.cell(4.0, 2.0)
    out = live.live(unseen=10)
    assert out[seen] == 0 and out[other] == 10
    assert live.live()[other] == 0                  # unseen 0: as before


def test_trouble_zones_are_lethal_grow_and_are_kept():
    g, data = room(box=False)
    live = LiveGrid()
    live.set_map(g, data)
    live.free_robot(3.0, 2.0, 0.2)                  # it drove there: floor for good...
    assert live.add_trouble(3.0, 2.0) == 0.35
    assert live.live()[g.cell(3.0, 2.0)] == 100     # ...but not where it got stuck
    assert live.virtual_only()[g.cell(3.2, 2.0)] == 100
    assert live.live(robot=(3.0, 2.0))[g.cell(3.0, 2.0)] == 0     # standing in it: it can leave
    assert live.add_trouble(3.1, 2.0) == 0.45       # stuck there again: bigger
    other = LiveGrid()
    other.set_map(g, data)
    other.import_edits(live.export_edits())
    assert len(other.trouble) == 1 and other.live()[g.cell(3.0, 2.0)] == 100
    assert live.clear_virtual() == 1 and live.live()[g.cell(3.0, 2.0)] == 0
