import math

import numpy as np

from limo_mapping.relocalize_core import (MapModel, Verdict, global_search, local_search, map_landmarks,
                                          scan_landmarks, scan_points)

RES = 0.05


def raycast(grid, pose, n=263, fov=math.radians(220), max_r=8.0, drop=0.12, seed=0):
    """A LIMO-like scan of grid (cells, origin 0,0) from pose: ranges, angle_min, angle_inc."""
    rng = np.random.default_rng(seed)
    x, y, yaw = pose
    a0, inc = -fov / 2, fov / (n - 1)
    ranges = []
    for i in range(n):
        a = yaw + a0 + i * inc
        r = 0.0
        for k in range(1, int(max_r / 0.01)):
            px, py = x + k * 0.01 * math.cos(a), y + k * 0.01 * math.sin(a)
            c, rr = int(px / RES), int(py / RES)
            if not (0 <= rr < grid.shape[0] and 0 <= c < grid.shape[1]):
                break
            if grid[rr, c] >= 65:
                r = k * 0.01 + rng.normal(0, 0.01)
                break
        ranges.append(0.0 if rng.random() < drop else r)
    return ranges, a0, inc


def l_room():
    """An L-shaped room with a box: one place fits."""
    g = np.zeros((100, 140), np.int8)
    g[0, :] = g[-1, :] = 100
    g[:, 0] = g[:, -1] = 100
    g[50:, 80:] = -1
    g[50, 80:] = 100
    g[50:, 80] = 100
    g[20:26, 30:36] = 100
    return g


def test_global_search_finds_the_pose():
    g = l_room()
    model = MapModel(g, RES, 0.0, 0.0)
    truth = (2.3, 3.6, math.radians(-70))
    ranges, a0, inc = raycast(g, truth)
    pts = scan_points(ranges, a0, inc, 0.05, 8.0)
    best, other = global_search(model, pts)
    assert math.hypot(best.x - truth[0], best.y - truth[1]) < 0.1
    assert abs(math.atan2(math.sin(best.yaw - truth[2]), math.cos(best.yaw - truth[2]))) < math.radians(3)
    assert Verdict().accept_global(best, other)


def test_a_few_cm_off_fits_clearly_worse():
    g = l_room()
    model, truth = MapModel(g, RES, 0.0, 0.0), (2.3, 3.6, math.radians(-70))
    ranges, a0, inc = raycast(g, truth)
    pts = scan_points(ranges, a0, inc, 0.05, 8.0)
    off = (truth[0] - 0.08, truth[1] + 0.08, truth[2])
    assert model.score(pts, truth) - model.score(pts, off) > 0.2
    best = local_search(model, pts, off)
    assert math.hypot(best.x - truth[0], best.y - truth[1]) < 0.08


def test_symmetric_room_is_ambiguous():
    g = np.zeros((80, 80), np.int8)
    g[0, :] = g[-1, :] = 100
    g[:, 0] = g[:, -1] = 100                  # a square: four poses fit equally
    model = MapModel(g, RES, 0.0, 0.0)
    ranges, a0, inc = raycast(g, (2.0, 2.0, 0.3))
    best, other = global_search(model, scan_points(ranges, a0, inc, 0.05, 8.0))
    assert not Verdict().accept_global(best, other)


def test_wrong_estimate_is_corrected_right_one_kept():
    g = l_room()
    model = MapModel(g, RES, 0.0, 0.0)
    truth = (5.0, 1.5, math.radians(30))
    ranges, a0, inc = raycast(g, truth)
    pts = scan_points(ranges, a0, inc, 0.05, 8.0)
    v = Verdict()
    right = model.score(pts, truth)
    assert not v.correct(right, local_search(model, pts, truth))
    wrong = (5.4, 1.2, math.radians(45))
    found = local_search(model, pts, wrong, xy=0.5, ang=math.radians(20))
    assert v.correct(model.score(pts, wrong), found)
    assert math.hypot(found.x - truth[0], found.y - truth[1]) < 0.1


LEGS = [(2.6, 3.0), (3.3, 2.9), (3.0, 1.2), (2.0, 3.4)]       # m: chair legs, no two pairs alike


def legs_room():
    """A square room (its walls fit four ways round) with four chair legs of 10 cm."""
    g = np.zeros((80, 80), np.int8)
    g[0, :] = g[-1, :] = 100
    g[:, 0] = g[:, -1] = 100
    for x, y in LEGS:
        r, c = int(y / RES), int(x / RES)
        g[r:r + 2, c:c + 2] = 100
    return g


def test_legs_are_landmarks_walls_are_not():
    g = legs_room()
    found = map_landmarks(g, RES, 0.0, 0.0)
    assert len(found) == len(LEGS)
    for x, y in LEGS:
        assert min(math.dist((x + RES, y + RES), f) for f in found) < 0.05
    ranges, a0, inc = raycast(g, (2.0, 2.0, 0.3))
    marks = scan_landmarks(scan_points(ranges, a0, inc, 0.05, 8.0))
    assert len(marks) >= 3                      # those in view; never a piece of a wall


def test_the_legs_tell_a_square_room_apart():
    g = legs_room()
    model, truth = MapModel(g, RES, 0.0, 0.0), (2.0, 2.0, 0.3)
    ranges, a0, inc = raycast(g, truth)
    best, other = global_search(model, scan_points(ranges, a0, inc, 0.05, 8.0))
    assert math.hypot(best.x - truth[0], best.y - truth[1]) < 0.1
    assert abs(math.atan2(math.sin(best.yaw - truth[2]), math.cos(best.yaw - truth[2]))) < math.radians(3)
    assert Verdict().accept_global(best, other)
