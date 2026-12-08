"""The parts of live_map and bump_guard that need no ROS: grids, ray votes, scan comparison.

Grids are numpy arrays indexed [row, col] = [y, x] like nav_msgs/OccupancyGrid data (-1 unknown,
0..100 occupied probability). Map origins are assumed unrotated (slam_toolbox's are).
"""
import math

import numpy as np

OCCUPIED = 65          # like Nav2's static layer: from this value up a cell is an obstacle


class Grid:
    """Geometry of an OccupancyGrid: resolution, origin (m) and size (cells)."""

    def __init__(self, resolution, origin_x, origin_y, width, height):
        self.res, self.ox, self.oy = float(resolution), float(origin_x), float(origin_y)
        self.width, self.height = int(width), int(height)

    def same(self, other):
        return other is not None and (self.res, self.ox, self.oy, self.width, self.height) == \
            (other.res, other.ox, other.oy, other.width, other.height)

    def cell(self, x, y):
        """(row, col) of a point, or None outside the grid."""
        col, row = math.floor((x - self.ox) / self.res), math.floor((y - self.oy) / self.res)
        if 0 <= col < self.width and 0 <= row < self.height:
            return row, col
        return None

    def shift_from(self, old):
        """(rows, cols) by which a cell of old moves in this grid; None if the resolution differs."""
        if old is None or abs(old.res - self.res) > 1e-9:
            return None
        return round((old.oy - self.oy) / self.res), round((old.ox - self.ox) / self.res)


def move_into(values, old, new, fill=0):
    """values (shaped like old) copied into an array shaped like new, at the same places in the world."""
    out = np.full((new.height, new.width), fill, dtype=values.dtype)
    shift = new.shift_from(old)
    if shift is None:
        return out
    dr, dc = shift
    r0, c0 = max(0, dr), max(0, dc)
    r1, c1 = min(new.height, old.height + dr), min(new.width, old.width + dc)
    if r1 > r0 and c1 > c0:
        out[r0:r1, c0:c1] = values[r0 - dr:r1 - dr, c0 - dc:c1 - dc]
    return out


class LiveGrid:
    """slam_toolbox's map, minus the obstacles the LiDAR now sees through, plus virtual walls.

    votes: scans in which a beam passed through an occupied cell (thin crossing, the beam ending at
    least `beyond` m further on) before the cell counts as gone. A beam ending on the cell resets it.
    """

    def __init__(self, votes=10, beyond=0.3, max_crossing=0.15, max_trace=4.0):
        self.need, self.beyond, self.max_crossing, self.max_trace = votes, beyond, max_crossing, max_trace
        self.grid = None
        self.base = None              # the map from slam_toolbox
        self.votes = None
        self.virtual = []             # (x, y) of virtual wall points, map frame

    # -------------------------------------------------- input

    def set_map(self, grid, data):
        data = np.asarray(data, dtype=np.int8).reshape(grid.height, grid.width)
        if self.grid is None:
            self.votes = np.zeros((grid.height, grid.width), dtype=np.uint8)
        elif not grid.same(self.grid):
            self.votes = move_into(self.votes, self.grid, grid)
        self.grid, self.base = grid, data

    def add_virtual(self, points):
        self.virtual.extend((float(x), float(y)) for x, y in points)

    def clear_virtual(self):
        n = len(self.virtual)
        self.virtual = []
        return n

    def add_scan(self, lx, ly, angles, ranges):
        """One scan: laser at (lx, ly) in the map, beam directions (map frame, rad) and ranges (m) of
        the beams with a return. Returns True if the set of freed cells changed."""
        if self.grid is None or len(ranges) == 0:
            return False
        g = self.grid
        before = self.freed()
        angles, ranges = np.asarray(angles, dtype=float), np.asarray(ranges, dtype=float)
        step = g.res / 2
        n_samples = int(self.max_trace / step) + 1
        s = np.arange(n_samples) * step
        reach = np.minimum(ranges - self.beyond, self.max_trace)       # trace no further than this
        valid = s[None, :] <= reach[:, None]
        px = lx + np.cos(angles)[:, None] * s[None, :]
        py = ly + np.sin(angles)[:, None] * s[None, :]
        cols = np.floor((px - g.ox) / g.res).astype(np.int64)
        rows = np.floor((py - g.oy) / g.res).astype(np.int64)
        inside = valid & (cols >= 0) & (cols < g.width) & (rows >= 0) & (rows < g.height)
        occ = np.zeros(valid.shape, dtype=bool)
        occ[inside] = self.base[rows[inside], cols[inside]] >= OCCUPIED

        # runs of occupied samples along each beam: thin ones, fully passed, get a vote
        edges = np.diff(np.pad(occ.astype(np.int8), ((0, 0), (1, 1))), axis=1)
        starts, ends = np.argwhere(edges == 1), np.argwhere(edges == -1)
        if len(starts):
            n_valid = valid.sum(axis=1)
            beam, a, b = starts[:, 0], starts[:, 1], ends[:, 1]
            keep = ((b - a) * step <= self.max_crossing) & (b < n_valid[beam])
            mark = np.zeros((occ.shape[0], occ.shape[1] + 1), dtype=np.int32)
            np.add.at(mark, (beam[keep], a[keep]), 1)
            np.add.at(mark, (beam[keep], b[keep]), -1)
            passed = (np.cumsum(mark, axis=1)[:, :-1] > 0) & occ
            if passed.any():
                flat = np.unique(rows[passed] * g.width + cols[passed])
                v = self.votes.reshape(-1)
                v[flat] = np.minimum(v[flat].astype(np.int32) + 1, 255).astype(np.uint8)

        # where a beam ends, something is there: those cells (and their neighbours) are not gone
        ex = lx + np.cos(angles) * ranges
        ey = ly + np.sin(angles) * ranges
        ec = np.floor((ex - g.ox) / g.res).astype(np.int64)
        er = np.floor((ey - g.oy) / g.res).astype(np.int64)
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                r, c = er + dr, ec + dc
                ok = (c >= 0) & (c < g.width) & (r >= 0) & (r < g.height)
                self.votes[r[ok], c[ok]] = 0
        return not np.array_equal(before, self.freed())

    # -------------------------------------------------- output

    def freed(self):
        """Cells occupied in the map that the LiDAR now sees through (bool array)."""
        if self.grid is None:
            return None
        return (self.votes >= self.need) & (self.base >= OCCUPIED)

    def virtual_cells(self):
        if self.grid is None:
            return []
        cells = (self.grid.cell(x, y) for x, y in self.virtual)
        return [c for c in cells if c is not None]

    def live(self):
        """The map to plan on (int8 array)."""
        out = self.base.copy()
        out[self.freed()] = 0
        for r, c in self.virtual_cells():
            out[r, c] = 100
        return out

    def virtual_only(self):
        """Unknown everywhere except the virtual walls (for the local costmap's static layer)."""
        out = np.full((self.grid.height, self.grid.width), -1, dtype=np.int8)
        for r, c in self.virtual_cells():
            out[r, c] = 100
        return out


def clearing_ranges(ranges, range_min, range_max, min_run=5):
    """A scan for clearing only: runs of at least min_run beams without a return (0.0, below
    range_min, inf or nan) become inf (= free up to the costmap's raytrace range); everything else
    is kept as it is."""
    r = np.asarray(ranges, dtype=float)
    none = ~(np.isfinite(r) & (r >= range_min) & (r <= range_max))
    edges = np.diff(np.pad(none.astype(np.int8), 1))
    out = r.copy()
    for a, b in zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)):
        if b - a >= min_run:
            out[a:b] = math.inf
    return out


def scan_progress(old, new, angle_min, increment, sector, range_min, range_max, turned=0.0, min_beams=15):
    """How far the robot came closer to what is ahead between two scans (m): the median change over the
    beams within +-sector rad of straight ahead that have a return in both. turned: how far the robot
    turned in between (rad, from /odom; the gyro, right even when the wheels slip): a beam of the new
    scan is compared with the old beam that pointed the same way in the world. (Off-axis beams change
    by a little more on a wall and a little less on a post; within +-0.5 rad that is under 13 %.)
    None when fewer than min_beams such beams (nothing ahead to compare with)."""
    old, new = np.asarray(old, dtype=float), np.asarray(new, dtype=float)
    if old.shape != new.shape:
        return None
    n = len(new)
    shift = int(round(turned / increment))      # new beam i looks where old beam i + shift looked
    i = np.arange(n)
    j = i + shift
    angles = angle_min + increment * i
    ok = (np.abs(angles) <= sector) & (j >= 0) & (j < n)
    i, j = i[ok], j[ok]
    a, b = old[j], new[i]
    good = np.isfinite(a) & np.isfinite(b) & (a >= range_min) & (b >= range_min) & (a <= range_max) & (b <= range_max)
    if good.sum() < min_beams:
        return None
    return float(np.median(a[good] - b[good]))


def front_points(front, half_width, depth=0.05, spacing=0.04):
    """Points (robot frame) of a wall right in front of the robot: two rows, spacing m apart."""
    n = int(round(2 * half_width / spacing)) + 1
    ys = np.linspace(-half_width, half_width, n)
    return [(front + d, float(y)) for d in (0.0, depth) for y in ys]
