"""The parts of depth_obstacles that need no ROS: depth image -> points on the robot -> obstacle cells.

Robot frame (base_footprint): x forward, y left, z up, z = 0 on the floor.
"""
import math

import numpy as np


def depth_array(data, encoding, width, height, step):
    """sensor_msgs/Image data as metres (float32, nan where there is no depth)."""
    if encoding == '32FC1':
        a = np.frombuffer(bytes(data), dtype=np.float32).reshape(height, step // 4)[:, :width].copy()
    elif encoding in ('16UC1', 'mono16'):
        a = np.frombuffer(bytes(data), dtype=np.uint16).reshape(height, step // 2)[:, :width] / np.float32(1000.0)
        a = a.astype(np.float32)
    else:
        raise ValueError(f'depth encoding {encoding} not supported (32FC1 or 16UC1)')
    a[~np.isfinite(a) | (a <= 0.0)] = np.nan
    return a


def back_project(depth, fx, fy, cx, cy, stride, near, far):
    """Points (N, 3) in the camera's optical frame (z forward, x right, y down) of every stride-th pixel."""
    d = depth[::stride, ::stride]
    v, u = np.mgrid[0:depth.shape[0]:stride, 0:depth.shape[1]:stride]
    ok = np.isfinite(d) & (d >= near) & (d <= far)
    z = d[ok]
    return np.stack([(u[ok] - cx) * z / fx, (v[ok] - cy) * z / fy, z], axis=1)


def rotation(x, y, z, w):
    """3x3 rotation matrix of a quaternion."""
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def fit_floor(points, band=0.04, tight=0.015, max_tilt=math.radians(3.0), max_offset=0.03, min_points=300):
    """The floor as z = a x + b y + c, fitted to the points near z = 0. The camera is never mounted
    perfectly and the robot rocks on its wheels when it brakes: at 2 m, 1 degree is 3.5 cm. Fitted
    twice (the second time only to the points close to the first fit, so a low object does not lift
    it). (0, 0, 0) when there is too little floor in view or the fit is implausible."""
    def fit(keep):
        if keep.sum() < min_points:
            return None
        q = points[keep]
        A = np.stack([q[:, 0], q[:, 1], np.ones(len(q))], axis=1)
        return np.linalg.lstsq(A, q[:, 2], rcond=None)[0]

    x, y, z = points[:, 0], points[:, 1], points[:, 2]
    first = fit(np.abs(z) < band)
    if first is None:
        return 0.0, 0.0, 0.0
    second = fit(np.abs(z - (first[0] * x + first[1] * y + first[2])) < tight)
    if second is None:
        return 0.0, 0.0, 0.0
    a, b, c = second
    if math.hypot(a, b) > math.tan(max_tilt) or abs(c) > max_offset:
        return 0.0, 0.0, 0.0
    return float(a), float(b), float(c)


def classify(points, floor=(0.0, 0.0, 0.0), cell=0.05, min_height=0.015, height_per_m=0.006, max_height=0.28,
             floor_tolerance=0.012, lidar_height=0.116, lidar_band=0.03, min_range=0.2, max_range=2.0,
             min_points=4):
    """Cells (centre x, y and the highest point) of a grid on the floor:
      obstacles  something between min_height (+ height_per_m per m away: depth noise grows with
                 the distance) and max_height over the floor, in at least min_points points
      low        obstacles with no point near the LiDAR's height in their cell or the 8 around it:
                 the LiDAR does not see them. The neighbours count too because a wall or a box face
                 the LiDAR sees spreads over two cells with depth noise (2 cm at 2 m): the cell
                 that gets only its upper points would otherwise be "low" (a phantom in the map)
      floor      cells that show only floor (at least min_points points)
    Each an (N, 3) array."""
    a, b, c = floor
    x, y = points[:, 0], points[:, 1]
    h = points[:, 2] - (a * x + b * y + c)
    dist = np.hypot(x, y)
    inside = (dist >= min_range) & (dist <= max_range)
    tol = floor_tolerance + height_per_m * dist
    is_obst = inside & (h >= min_height + height_per_m * dist) & (h <= max_height)
    is_floor = inside & (np.abs(h) <= tol)
    ix = np.floor(x / cell).astype(np.int64)
    iy = np.floor(y / cell).astype(np.int64)
    key = (ix + 100000) * 200000 + (iy + 100000)

    def cells(mask):
        k, inv, n = np.unique(key[mask], return_inverse=True, return_counts=True)
        top = np.full(len(k), -np.inf)
        np.maximum.at(top, inv, h[mask])
        lidar = np.zeros(len(k), dtype=bool)
        np.logical_or.at(lidar, inv, np.abs(h[mask] - lidar_height) <= lidar_band)
        return k, n, top, lidar

    ok, on, otop, olidar = cells(is_obst)
    keep = on >= min_points
    ok, otop, olidar = ok[keep], otop[keep], olidar[keep]
    fk, fn, _, _ = cells(is_floor)
    fk = fk[(fn >= min_points) & ~np.isin(fk, ok)]

    def centres(k, z):
        cx = (k // 200000 - 100000 + 0.5) * cell
        cy = (k % 200000 - 100000 + 0.5) * cell
        return np.stack([cx, cy, z], axis=1) if len(k) else np.zeros((0, 3))

    # cells with a point at the LiDAR's height (any point, not only the ones that make obstacles)
    seen = np.unique(key[inside & (np.abs(h - lidar_height) <= lidar_band)])
    seen_near = olidar.copy()
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            seen_near |= np.isin(ok + dx * 200000 + dy, seen)
    obstacles = centres(ok, otop)
    return obstacles, obstacles[~seen_near], centres(fk, np.zeros(len(fk)))
