"""depth_obstacles logic without ROS:  python3 -m pytest test/  (from source/limo_nav2)."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from depth_obstacles_core import (back_project, classify, depth_array, fit_floor, freeness,  # noqa: E402
                                  holes, overhead, rotation)

W, H, HFOV = 640, 480, 1.24
FX = FY = W / 2 / math.tan(HFOV / 2)
CX, CY = W / 2, H / 2
CAM = np.array([0.17, 0.0, 0.19])                 # the LIMO's camera on base_footprint
OPTICAL = rotation(-0.5, 0.5, -0.5, 0.5)          # optical frame (z forward, x right, y down) -> robot


def render(boxes=(), pitch=0.0, noise=0.0, seed=0):
    """Depth image of a flat floor and boxes ((x0, x1), (y0, y1), (z0, z1)), robot frame. pitch: the
    camera tilted down by this much (rad), as when the robot brakes."""
    v, u = np.mgrid[0:H, 0:W]
    rays = np.stack([(u - CX) / FX, (v - CY) / FY, np.ones((H, W))], axis=-1)
    tilt = np.array([[math.cos(pitch), 0, math.sin(pitch)], [0, 1, 0], [-math.sin(pitch), 0, math.cos(pitch)]])
    d = rays @ (tilt @ OPTICAL).T                  # ray directions in the robot frame (per unit optical z)
    best = np.full((H, W), np.inf)
    with np.errstate(divide='ignore', invalid='ignore'):
        t = np.where(d[..., 2] < 0, -CAM[2] / d[..., 2], np.inf)
        best = np.minimum(best, t)
        for (x0, x1), (y0, y1), (z0, z1) in boxes:
            lo = (np.array([x0, y0, z0]) - CAM) / d
            hi = (np.array([x1, y1, z1]) - CAM) / d
            tmin = np.nanmax(np.minimum(lo, hi), axis=-1)
            tmax = np.nanmin(np.maximum(lo, hi), axis=-1)
            hit = (tmax >= tmin) & (tmin > 0)
            best = np.where(hit, np.minimum(best, tmin), best)
    best[~np.isfinite(best) | (best > 10)] = 0.0
    best = best * (1 + np.random.default_rng(seed).normal(0, noise, best.shape)) if noise else best
    return best.astype(np.float32)


def points(depth):
    pts = back_project(depth, FX, FY, CX, CY, 3, 0.25, 2.5)
    return pts @ (OPTICAL).T + CAM


def stick(x=1.0, high=0.04):
    return ((x, x + 0.04), (-0.3, 0.3), (0.0, high))


def black_patch(depth, x0, x1, y0, y1):
    """depth (nan where none) with no depth where the floor is between x0..x1, y0..y1: something black."""
    d = depth.copy()
    d[d <= 0] = np.nan
    v, u = np.mgrid[0:H, 0:W]
    robot = np.stack([(u - CX) * d / FX, (v - CY) * d / FY, d], axis=-1) @ OPTICAL.T + CAM
    with np.errstate(invalid='ignore'):
        d[(robot[..., 0] >= x0) & (robot[..., 0] <= x1) & (np.abs(robot[..., 1]) <= max(abs(y0), abs(y1)))] = np.nan
    return d


def test_no_depth_where_the_floor_should_be_is_a_black_thing():
    clean = black_patch(render(), 0, 0, 0, 0)
    found, _ = holes(clean, FX, FY, CX, CY, 3, OPTICAL, CAM)
    assert len(found) == 0                          # the sky and the far floor are no holes
    found, (pts, cols) = holes(black_patch(render(), 0.8, 0.9, -0.1, 0.1), FX, FY, CX, CY, 3, OPTICAL, CAM)
    assert len(found) and np.all(np.abs(found[:, 0] - 0.85) < 0.1) and np.all(np.abs(found[:, 1]) < 0.15)
    assert len(pts) == len(cols)


def test_depth_array_decodes_both_encodings():
    m = np.array([[1.5, 0.0], [np.nan, 2.0]], dtype=np.float32)
    a = depth_array(m.tobytes(), '32FC1', 2, 2, 8)
    assert a[0, 0] == 1.5 and np.isnan(a[0, 1]) and np.isnan(a[1, 0])
    mm = np.array([[1500, 0], [0, 2000]], dtype=np.uint16)
    b = depth_array(mm.tobytes(), '16UC1', 2, 2, 4)
    assert abs(b[1, 1] - 2.0) < 1e-6 and np.isnan(b[0, 1])


def test_flat_floor_has_no_obstacles():
    pts = points(render())
    obstacles, low, floor = classify(pts, fit_floor(pts))
    assert len(obstacles) == 0 and len(low) == 0
    assert len(floor) > 100


def test_stick_is_low_and_in_its_place():
    pts = points(render([stick(1.0)]))
    obstacles, low, _ = classify(pts, fit_floor(pts))
    assert len(low) >= 8                           # across the 0.6 m
    assert np.all(np.abs(low[:, 0] - 1.02) < 0.06)
    assert np.all(np.abs(low[:, 1]) < 0.35)


def test_box_the_lidar_sees_is_an_obstacle_but_not_low():
    box = ((1.0, 1.4), (-0.2, 0.2), (0.0, 0.4))
    pts = points(render([box]))
    obstacles, low, _ = classify(pts, fit_floor(pts))
    assert len(obstacles) >= 4 and len(low) == 0


def test_tilted_camera_does_not_turn_the_floor_into_obstacles():
    for pitch in (math.radians(2.0), math.radians(-2.0)):
        pts = points(render([stick(1.2)], pitch=pitch))
        _, low_fit, _ = classify(pts, fit_floor(pts))
        _, low_raw, _ = classify(pts)
        assert 4 <= len(low_fit) <= 20              # the stick, and only the stick
        assert not 4 <= len(low_raw) <= 20           # without the fit: far floor as obstacles, or no stick


def test_noisy_depth_gives_no_false_obstacles():
    pts = points(render(noise=0.004, seed=3))        # 0.4 % of the distance, like the real camera
    _, low, _ = classify(pts, fit_floor(pts))
    assert len(low) == 0


def test_stick_far_away_is_seen():
    for x in (1.0, 1.5, 1.8):
        pts = points(render([stick(x)]))
        _, low, _ = classify(pts, fit_floor(pts))
        assert len(low) >= 6, (x, len(low))


def test_noisier_depth_far_out_gives_few_false_cells():
    pts = points(render(noise=0.006, seed=5))       # 0.6 %: 1.2 cm at 2 m
    _, low, _ = classify(pts, fit_floor(pts))
    assert len(low) <= 2


def test_box_face_far_away_with_noise_is_not_low():
    """On the robot (Dabai DC1): a case 1.8 m ahead in front of a wall gave 1-3 "low" cells per frame
    on its face, 0.18-0.23 m high, which piled up in the map. Depth noise (2 % there) spreads the face
    over neighbouring cells; the ones with only upper points looked like an overhang the LiDAR misses.
    Judged only by their own cell, these frames give about 3 such cells each."""
    box = ((1.8, 2.2), (-0.2, 0.2), (0.0, 0.30))
    wall = ((2.6, 2.7), (-3.0, 3.0), (0.0, 1.5))
    for seed in range(10):
        pts = points(render([box, wall], noise=0.02, seed=seed))
        obstacles, low, _ = classify(pts, fit_floor(pts))
        assert len(obstacles) > 0
        assert len(low) == 0, (seed, low)


def test_stick_next_to_nothing_is_still_low_with_noise():
    for seed in range(3):
        pts = points(render([stick(1.2)], noise=0.005, seed=seed))
        _, low, _ = classify(pts, fit_floor(pts))
        assert len(low) >= 4 and np.all(np.abs(low[:, 0] - 1.22) < 0.1)


def patch(x0, x1, y0, y1, z, step=0.01):
    """Points of a flat patch at height z."""
    xs, ys = np.meshgrid(np.arange(x0, x1, step), np.arange(y0, y1, step))
    return np.stack([xs.ravel(), ys.ravel(), np.full(xs.size, z)], axis=1)


def test_a_table_top_with_nothing_below_is_overhead_a_wall_is_not():
    table = patch(1.0, 1.1, -0.3, 0.3, 0.72)
    wall = np.concatenate([patch(1.5, 1.52, 0.5, 0.8, z) for z in np.arange(0.0, 0.9, 0.05)])
    cells = overhead(np.concatenate([table, wall]))
    assert len(cells) and np.all(cells[:, 0] < 1.2)        # only the table's edge


def test_freeness_is_red_where_something_stands_close():
    pts = np.concatenate([patch(0.5, 0.55, -0.1, 0.1, 0.1), patch(1.4, 1.45, -0.1, 0.1, 0.0)])
    cols = np.where(np.arange(len(pts)) < len(patch(0.5, 0.55, -0.1, 0.1, 0.1)), 100, 500)
    bins = freeness(pts, cols, 640, bins=4)
    assert bins[0] is not None and bins[0] < 0.4           # a box 0.5 m ahead
    assert bins[3] == 1.0                                  # only floor
    assert bins[1] is None                                 # no depth there
