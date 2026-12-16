import math

import numpy as np

from limo_mapping.join_maps import join_objects
from limo_mapping.relocalize_core import scan_points, transform
from limo_mapping.sessions_core import (FAR, FitCheck, JumpDetector, Layer, compose, invert, is_far, match_layers,
                                        merge, moved, part_of, read_map, same_place, write_map)
from test_relocalize import RES, l_room, raycast


def test_transforms_undo_each_other():
    t = (1.0, -2.0, 0.7)
    assert np.allclose(compose(t, invert(t)), (0, 0, 0))
    assert np.allclose(compose((1.0, 0.0, math.pi / 2), (1.0, 0.0, 0.0)), (1.0, 1.0, math.pi / 2))
    assert is_far(FAR + 3.0) and not is_far(20.0)


def test_jump_is_noticed_driving_is_not():
    g = l_room()
    scan = lambda pose, seed: scan_points(*raycast(g, pose, seed=seed), 0.05, 8.0)      # noqa: E731
    d = JumpDetector(hold=1.0)
    for i in range(5):                                          # driving: the odometry explains the scans
        pose = (1.5 + 0.1 * i, 3.5, 0.0)
        assert d.update(scan(pose, i), pose, 0.5 * i) is None
    odom = (1.9, 3.5, 0.0)                                      # carried away: the odometry did not notice
    there = (6.0, 1.2, 2.0)
    assert d.update(scan(there, 10), odom, 2.5) is None         # one bad scan is no jump
    before = d.update(scan(there, 11), odom, 3.6)
    assert before == 2.0                                        # the last scan that was still good
    assert not d.settled(3.7)
    d.update(scan(there, 12), odom, 4.0)
    assert d.settled(4.7)


def test_merge_keeps_both_and_the_newer_one_wins():
    base = Layer(np.zeros((10, 10), np.int8), RES, 0.0, 0.0)
    base.grid[5, 5] = 100
    live = Layer(np.full((10, 10), -1, np.int8), RES, 0.0, 0.0)
    live.grid[0, 0] = 0                                         # lands on base's obstacle: gone by now
    live.grid[0, 9] = 100                                       # beyond the edge of base
    m = merge(base, live, (5 * RES, 5 * RES, 0.0))
    assert m.grid.shape == (15, 15)
    assert m.grid[5, 5] == 0 and m.grid[5, 14] == 100 and m.grid[0, 0] == 0 and m.grid[14, 0] == -1


def test_two_halves_of_a_room_are_joined():
    g = l_room()
    a = Layer(g.copy(), RES, 0.0, 0.0)
    a.grid[:, 85:] = -1
    b = Layer(np.rot90(g[:, 10:]).copy(), RES, 3.0, -2.0)       # turned by 90 degrees, with its own origin
    b.grid[:15] = -1                                            # and without its far end
    t, score = match_layers(a, b)
    assert t is not None and score >= 0.5
    assert abs(math.remainder(t[2], math.pi / 2)) < math.radians(3)      # the walls line up


def test_a_map_without_walls_is_not_joined():
    other = np.zeros((50, 50), np.int8)
    t, _ = match_layers(Layer(l_room(), RES, 0.0, 0.0), Layer(other, RES, 0.0, 0.0))
    assert t is None


def test_saved_map_reads_back(tmp_path):
    raw = moved(Layer(l_room(), RES, 0.0, 0.0), (-1.0, 2.0, 0.0))
    path = str(tmp_path / 'room')
    write_map(path, raw, raw)
    for _ in range(2):                                          # .raw.npz, then the picture alone
        got = read_map(path)
        assert (got.grid == raw.grid).all() and (got.ox, got.oy) == (-1.0, 2.0)
        (tmp_path / 'room.raw.npz').unlink(missing_ok=True)


def test_objects_of_both_maps_without_doubles():
    a = [{'id': 'chair_2', 'class': 'chair', 'x': 1.0, 'y': 1.0}]
    b = [{'id': 'chair_1', 'class': 'chair', 'x': 0.1, 'y': 0.0}, {'id': 'chair_2', 'class': 'chair', 'x': 4.0, 'y': 0.0},
         {'id': 'cup_1', 'class': 'cup', 'x': 0.0, 'y': 0.0}]
    got = join_objects(a, b, (1.0, 1.0, 0.0))
    assert [(o['id'], o['x'], o['y']) for o in got] == [('chair_2', 1.0, 1.0), ('chair_3', 5.0, 1.0), ('cup_1', 1.0, 1.0)]


def test_a_pose_that_goes_wrong_bit_by_bit_is_noticed():
    live = Layer(l_room(), RES, 0.0, 0.0)
    scan = lambda pose, seed: scan_points(*raycast(l_room(), pose, seed=seed), 0.05, 8.0)      # noqa: E731
    c = FitCheck()
    for i in range(4):
        pose = (2.0 + 0.2 * i, 3.5, 0.1 * i)
        score, lost = c.update(live, scan(pose, i), pose)
        assert score > 0.5 and not lost
    believed, got = (2.6, 3.5, 0.3), []
    for i in range(1, 9):                       # turned by hand, 6 degrees at a time: SLAM did not notice
        real = (2.6, 3.5, 0.3 + math.radians(6 * i))
        got.append(c.update(live, scan(real, 10 + i), believed))
    assert any(lost for _, lost in got) and got[-1][0] < 0.3


def test_new_ground_is_not_lost():
    known = l_room()
    known[:, 40:] = -1                          # only the left 2 m are mapped, the robot looks to the right
    pose = (1.9, 3.0, 0.0)
    pts = scan_points(*raycast(l_room(), pose), 0.05, 8.0)
    c = FitCheck()
    assert not any(c.update(Layer(known, RES, 0.0, 0.0), pts, pose)[1] for _ in range(5))


def test_beams_through_a_wall_do_not_fit():
    g = l_room()
    walls = Layer(np.where(g >= 65, g, -1).astype(np.int8), RES, 0.0, 0.0)      # the walls, all else unknown
    real, believed = (2.6, 3.5, 0.3), (2.6, 3.5, 0.3 + math.radians(40))
    pts = scan_points(*raycast(g, real), 0.05, 8.0)
    c = FitCheck()
    assert c.fit(walls, pts, real) > 0.5
    assert c.fit(walls, pts, believed) < 0.3


def test_the_map_to_compare_with_is_kept_for_a_while():
    room, c = Layer(l_room(), RES, 0.0, 0.0), FitCheck(keep=10.0)
    pose = (2.6, 3.5, 0.3)
    pts = scan_points(*raycast(l_room(), pose), 0.05, 8.0)
    c.update(room, pts, pose, now=0.0)
    newer = Layer(l_room(), RES, 0.0, 0.0)
    c.update(newer, pts, pose, now=5.0)
    assert c.trusted is room                    # a slow error cannot draw itself into it within seconds
    c.update(newer, pts, pose, now=11.0)
    assert c.trusted is newer


def drawn_twice(room, t):
    """room, and once more at t on top of it: what SLAM makes of a pose that is wrong by t."""
    twice = Layer(room.grid.copy(), RES, 0.0, 0.0)
    c, r = np.floor(transform(room.occupied(), *t) / RES).astype(int).T
    ok = (c >= 0) & (c < 140) & (r >= 0) & (r < 100)
    twice.grid[r[ok], c[ok]] = 100
    return twice


def test_a_room_drawn_twice_is_noticed_and_the_right_pose_is_found():
    room, c = Layer(l_room(), RES, 0.0, 0.0), FitCheck()
    real, believed = (2.6, 3.5, 0.3), (2.6, 3.5, 0.3 + math.radians(10))
    pts = scan_points(*raycast(l_room(), real), 0.05, 8.0)
    assert c.update(room, pts, real)[0] > 0.5
    newest = drawn_twice(room, compose(believed, invert(real)))         # the scan does fit this one
    assert [c.update(newest, pts, believed)[1] for _ in range(3)] == [False, False, True]
    assert same_place((c.near.x, c.near.y, c.near.yaw), real, 0.15, math.radians(4))


def test_a_map_that_slam_moved_is_not_lost():
    room, c = Layer(l_room(), RES, 0.0, 0.0), FitCheck()
    pose = (2.6, 3.5, 0.3)
    pts = scan_points(*raycast(l_room(), pose), 0.05, 8.0)
    c.update(room, pts, pose)
    shifted = moved(room, (0.3, 0.3, 0.0))                              # a loop was closed
    for _ in range(4):
        score, lost = c.update(shifted, pts, (2.9, 3.8, 0.3))
        assert score > 0.5 and not lost


def test_parts_are_told_apart():
    assert [part_of(x) for x in (-20.0, 30.0, FAR - 8.0, FAR + 3.0, 2 * FAR + 40.0)] == [0, 0, 1, 1, 2]
