"""Frontiers on an occupancy grid: where known free space meets the unknown, and which of them the
robot can actually get to. Plain numpy, so it can be tested without ROS.

A frontier counts only if a path to a spot near it exists through known free space that is at least
the robot's radius away from every wall (walls grown by the radius). So a room seen through a gap the
robot does not fit through, or through a window, is not "reachable" and is never chosen.

A frontier longer than 2 x piece, or one without a clear direction (it bends around the robot: at the
start, unknown behind it where the LiDAR does not see), is split into angle sectors around its own
centre, each with its own middle and direction. Otherwise such a frontier has its middle next to the
robot and no direction at all: a goal where the robot already stands, reached at once, chosen again
and again.
"""
import math
from collections import deque
from dataclasses import dataclass

import numpy as np

FREE_MAX, OCC_MIN = 25, 65      # occupancy percent: <= 25 free, >= 65 occupied (Nav2 map server thresholds)


@dataclass
class Frontier:
    x: float            # where the robot should stand (map frame, m)
    y: float
    yaw: float          # facing the frontier: the LiDAR only sees forward (-110° to +110°)
    size: float         # length of the frontier (m)
    path: float         # path length from the robot to the standing point (m)
    cx: float           # middle of the frontier itself
    cy: float


class Grid:
    """An occupancy grid as nav_msgs/OccupancyGrid has it: row j is y, column i is x, -1 unknown."""

    def __init__(self, res, ox, oy, width, height, data):
        self.res, self.ox, self.oy = float(res), float(ox), float(oy)
        self.w, self.h = int(width), int(height)
        self.cells = np.asarray(data, dtype=np.int16).reshape(self.h, self.w)
        self.unknown = self.cells < 0
        self.free = (self.cells >= 0) & (self.cells <= FREE_MAX)
        self.occupied = self.cells >= OCC_MIN
        self._open_unknown = None

    @property
    def open_unknown(self):
        """Unknown cells that belong to a real unknown area: at least 5 of the 3x3 cells around them
        (themselves included) unknown. Far from the robot the LiDAR rays fan out and leave single
        unknown cells and thin lines between free ones; those are no frontier."""
        if self._open_unknown is None:
            u = self.unknown.astype(np.int8)
            count = sum(shifted(u, dr, dc) for dr in (-1, 0, 1) for dc in (-1, 0, 1))
            self._open_unknown = self.unknown & (count >= 5)
        return self._open_unknown

    @property
    def seen_free(self):
        """Free cells and the speckle among them (unknown cells that are not open_unknown)."""
        return self.free | (self.unknown & ~self.open_unknown)

    def cell(self, x, y):
        """(row, col) of a point, or None outside the grid."""
        r, c = int((y - self.oy) // self.res), int((x - self.ox) // self.res)
        return (r, c) if 0 <= r < self.h and 0 <= c < self.w else None

    def xy(self, r, c):
        return self.ox + (c + 0.5) * self.res, self.oy + (r + 0.5) * self.res

    def known_area(self):
        """m² that are known (free or occupied)."""
        return float((~self.unknown).sum()) * self.res ** 2


def dilate(mask, r):
    """Grow a boolean mask by r cells (a square: a bit more than a disc, so on the safe side)."""
    if r <= 0:
        return mask.copy()
    p = np.pad(mask, r)
    rows = np.zeros_like(p)
    for k in range(-r, r + 1):
        rows |= np.roll(p, k, axis=0)
    out = np.zeros_like(p)
    for k in range(-r, r + 1):
        out |= np.roll(rows, k, axis=1)
    return out[r:-r, r:-r]


def shifted(mask, dr, dc):
    """mask moved by (dr, dc) cells, padded with False."""
    out = np.zeros_like(mask)
    h, w = mask.shape
    out[max(dr, 0):h + min(dr, 0), max(dc, 0):w + min(dc, 0)] = mask[max(-dr, 0):h - max(dr, 0), max(-dc, 0):w - max(dc, 0)]
    return out


def path_lengths(passable, seeds, res):
    """Path length (m) from the seed cells through passable cells (4-connected wavefront); inf where
    the robot cannot get to."""
    dist = np.full(passable.shape, np.inf, dtype=np.float32)
    front = seeds & passable
    dist[front] = 0.0
    step = 0
    while front.any():
        step += 1
        grown = shifted(front, 1, 0) | shifted(front, -1, 0) | shifted(front, 0, 1) | shifted(front, 0, -1)
        front = grown & passable & np.isinf(dist)
        dist[front] = step * res
    return dist


def clusters(mask):
    """8-connected groups of True cells, as lists of (row, col)."""
    left = set(zip(*np.nonzero(mask)))
    groups = []
    while left:
        start = left.pop()
        group, todo = [start], deque([start])
        while todo:
            r, c = todo.popleft()
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    n = (r + dr, c + dc)
                    if n in left:
                        left.remove(n)
                        group.append(n)
                        todo.append(n)
        groups.append(group)
    return groups


def outward(rows, cols, grid, unknown):
    """Per frontier cell: the sum of its steps to unknown neighbours (row, col), and their number."""
    vr = np.zeros(len(rows))
    vc = np.zeros(len(rows))
    hits = np.zeros(len(rows))
    for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        rr, cc = rows + dr, cols + dc
        inside = (rr >= 0) & (rr < grid.h) & (cc >= 0) & (cc < grid.w)
        hit = np.zeros_like(inside)
        hit[inside] = unknown[rr[inside], cc[inside]]
        vr, vc, hits = vr + dr * hit, vc + dc * hit, hits + hit
    return vr, vc, hits


def pieces(group, grid, unknown, piece):
    """A frontier (list of cells) as it is, or in angle sectors around its centre: about one per piece
    m when longer than 2 x piece, at least 4 when it bends around known space (the steps into the
    unknown cancel out and point away from its centre: around the robot; not a pocket of unknown,
    where they point towards it and the middle of the pocket is a good goal)."""
    if piece <= 0:
        return [group]
    rows = np.array([g[0] for g in group])
    cols = np.array([g[1] for g in group])
    size = len(group) * grid.res
    n = math.ceil(size / piece) if size > 2 * piece else 1
    vr, vc, hits = outward(rows, cols, grid, unknown)
    undirected = hits.sum() and math.hypot(vr.sum(), vc.sum()) < 0.5 * hits.sum()
    if undirected and (vr * (rows - rows.mean()) + vc * (cols - cols.mean())).sum() > 0:
        n = max(n, 4)
    if n == 1:
        return [group]
    angle = np.arctan2(rows - rows.mean(), cols - cols.mean())
    sector = np.floor((angle + math.pi) / (2 * math.pi / n)).astype(int) % n
    return [[group[i] for i in np.nonzero(sector == s)[0]] for s in range(n) if (sector == s).any()]


def find(grid, x, y, robot_radius=0.22, min_size=0.3, approach=0.6, blacklist=(), blacklist_radius=0.5,
         piece=2.0):
    """Reachable frontiers, longer than min_size m, as Frontier objects (not sorted); long ones in
    pieces (see pieces()).

    approach: how far from the frontier the robot may stand (m); the standing point is the reachable
    cell closest to the frontier's middle, within that distance."""
    r_cells = max(1, math.ceil(robot_radius / grid.res))
    free = grid.seen_free
    passable = free & ~dilate(grid.occupied, r_cells)
    here = grid.cell(x, y)
    if here is None:
        return []
    seeds = np.zeros_like(passable)
    near = max(r_cells * 3, 1)      # the robot itself may stand closer to a wall than its radius
    seeds[max(here[0] - near, 0):here[0] + near + 1, max(here[1] - near, 0):here[1] + near + 1] = True
    seeds &= passable
    if not seeds.any():
        return []
    dist = path_lengths(passable, seeds, grid.res)

    unknown = grid.open_unknown
    unknown_next = (shifted(unknown, 1, 0) | shifted(unknown, -1, 0) |
                    shifted(unknown, 0, 1) | shifted(unknown, 0, -1))
    edge = free & unknown_next
    k = max(1, math.ceil(approach / grid.res))
    found = []
    for whole in clusters(edge):
        if len(whole) * grid.res < min_size:
            continue
        for group in pieces(whole, grid, unknown, piece):
            f = _frontier(grid, group, dist, unknown, k, blacklist, blacklist_radius)
            if f is not None:
                found.append(f)
    return found


def _frontier(grid, group, dist, unknown, k, blacklist, blacklist_radius):
    """One frontier (or piece): its middle, the direction of the unknown, where the robot stands."""
    size = len(group) * grid.res
    rows = np.array([g[0] for g in group])
    cols = np.array([g[1] for g in group])
    mid = int(np.argmin((rows - rows.mean()) ** 2 + (cols - cols.mean()) ** 2))
    cx, cy = grid.xy(rows[mid], cols[mid])
    if any(math.dist((cx, cy), b) < blacklist_radius for b in blacklist):
        return None
    vr, vc, _ = outward(rows, cols, grid, unknown)             # facing the unknown
    facing = math.atan2(vr.sum(), vc.sum())
    # try the middle first, then cells spread along the frontier
    order = [mid] + list(np.linspace(0, len(group) - 1, num=min(len(group), 8), dtype=int))
    for i in order:
        r, c = rows[i], cols[i]
        r0, r1, c0, c1 = max(r - k, 0), min(r + k + 1, grid.h), max(c - k, 0), min(c + k + 1, grid.w)
        window = dist[r0:r1, c0:c1]
        ok = np.isfinite(window)
        if not ok.any():
            continue
        # as close to the frontier as the robot can get: straight in front of an opening
        rr, cc = np.mgrid[r0:r1, c0:c1]
        gap = np.where(ok, (rr - r) ** 2 + (cc - c) ** 2, np.inf)
        wr, wc = np.unravel_index(np.argmin(gap), window.shape)
        gx, gy = grid.xy(r0 + wr, c0 + wc)
        return Frontier(gx, gy, facing, size, float(window[wr, wc]), cx, cy)
    return None


def choose(frontiers, mode):
    """full: the nearest one (a sweep that leaves nothing behind); fast: the most new map per metre
    driven (big openings first)."""
    if not frontiers:
        return None
    if mode == 'fast':
        return max(frontiers, key=lambda f: f.size / (f.path + 1.0))
    return min(frontiers, key=lambda f: (f.path, -f.size))
