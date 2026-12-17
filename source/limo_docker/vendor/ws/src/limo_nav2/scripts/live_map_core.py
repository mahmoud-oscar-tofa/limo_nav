"""The parts of live_map and bump_guard that need no ROS: grids, ray votes, scan comparison.

Grids are numpy arrays indexed [row, col] = [y, x] like nav_msgs/OccupancyGrid data (-1 unknown,
0..100 occupied probability). Map origins are assumed unrotated (slam_toolbox's are).
"""
import math

import numpy as np

OCCUPIED = 65          # from this value up a cell is an obstacle
PUSHABLE = 99          # it may be pushed: Nav2's static layer makes this cost 251 (lethal: 254, only from 100)


def neighbours(mask):
    """How many of the 8 neighbours of each cell are True."""
    m = np.pad(mask.astype(np.uint8), 1)
    h, w = mask.shape
    return sum(m[1 + dr:1 + dr + h, 1 + dc:1 + dc + w] for dr in (-1, 0, 1) for dc in (-1, 0, 1)
               if dr or dc)


def clean(data):
    """slam_toolbox's map without its noise: a lone occupied cell in free space (a stray return) and a
    lone unknown cell in free space (a gap between beams) are free."""
    free = (data >= 0) & (data < OCCUPIED)
    occ = data >= OCCUPIED
    out = data.copy()
    n_free = neighbours(free)
    out[occ & (neighbours(occ) == 0) & (n_free >= 6)] = 0
    out[(data < 0) & (n_free >= 6)] = 0
    return out


def widen(mask, cells):
    """mask grown by this many cells."""
    for _ in range(cells):
        mask = mask | (neighbours(mask) > 0)
    return mask


def poles(data):
    """The occupied spots of one or two cells (bool array): the leg of a chair looks like that."""
    occ = data >= OCCUPIED
    n = neighbours(occ)
    return occ & (n <= 1) & (neighbours(occ & (n > 1)) == 0)


def close_gaps(occupied, cells, spare=None):
    """The free cells between two obstacles less than `cells` cells apart (bool array): the legs of a
    chair or a table, a post next to a wall. A line is drawn from each occupied cell to every other
    one that close; wider openings, and the space along a wall, stay as they are. spare: (row, col,
    radius in cells) that stays free, the spot the robot stands on."""
    out = np.zeros_like(occupied)
    h, w = occupied.shape
    rr, cc = np.nonzero(occupied)
    reach = int(math.ceil(cells))
    for dr in range(0, reach + 1):
        for dc in range(-reach, reach + 1):
            d = math.hypot(dr, dc)
            # d - 1: from edge to edge. (dr, dc) and (-dr, -dc) are the same pair; next to each other: no gap
            if d < 2 or d - 1 >= cells or (dr == 0 and dc < 0):
                continue
            r, c = rr + dr, cc + dc
            ok = (r < h) & (c >= 0) & (c < w)
            r, c = rr[ok], cc[ok]
            pair = occupied[r + dr, c + dc]
            r, c = r[pair], c[pair]
            n = max(dr, abs(dc))
            for k in range(1, n):
                out[r + round(dr * k / n), c + round(dc * k / n)] = True
    if spare is not None:
        r0, c0, k = spare
        rows, cols = np.ogrid[:h, :w]
        out &= (rows - r0) ** 2 + (cols - c0) ** 2 > k * k
    return out & ~occupied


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
    """slam_toolbox's map, cleaned of noise, kept up to date with what the sensors see now, plus
    virtual walls.

    Gone: votes = scans in which a beam passed through an occupied cell (thin crossing, the beam
    ending at least `beyond` m further on) before the cell counts as gone. A beam ending on the
    cell resets it.
    New: add_votes = scans in which a beam ended on a free cell (within add_range m, away from the
    map's walls) before the cell counts as an obstacle; each beam passing through takes one back.
    Low: low_votes = depth frames (add_low) in which the camera saw something lower than the LiDAR on
    a cell; each frame in which it saw the floor there takes one back. The LiDAR never clears them.
    Scattered: the legs of chairs and tables give a return now and then, at a slightly different spot each
    time, and the beams that pass beside them take New's votes back. So every return is also counted on
    its own (stray), not taken back by beams, only by time (one per stray_decay scans). Where cluster_hits
    or more returns of several scans lie within cluster_radius cells of each other, it is an obstacle too.
    """

    def __init__(self, votes=10, beyond=0.3, max_crossing=0.15, max_trace=4.0, add_votes=5, add_range=3.0,
                 low_votes=2, min_gap=0.0, cluster_hits=4, cluster_radius=2, stray_decay=25, stray_max=8):
        self.need, self.beyond, self.max_crossing, self.max_trace = votes, beyond, max_crossing, max_trace
        self.add_votes, self.add_range, self.low_votes = add_votes, add_range, low_votes
        self.min_gap = min_gap        # m: openings narrower than this are closed in live(); 0: none
        self.cluster_hits, self.cluster_radius = cluster_hits, cluster_radius
        self.stray_decay, self.stray_max = stray_decay, stray_max
        self.stray = None             # scattered: returns per cell, fading with time
        self.scan_count = 0
        self._clusters = None         # clusters() of the stray counts as they are now (None: work it out)
        self.grid = None
        self.base = None              # the map from slam_toolbox, cleaned
        self.votes = None             # gone
        self.hits = None              # new
        self.low = None               # low, from the depth camera
        self.driven = None            # where the robot has been (bool): floor, whatever is seen there later
        self.floor_seen = None        # where the depth camera saw bare floor (bool): live(unseen=...) prefers it
        self.table = None             # depth frames that saw a table top's edge over the cell
        self.table_votes = 3          # frames before it counts (a single noisy frame does not)
        self.tables = False           # keep out from under tables (the page's "Not under tables")
        self.near_wall = None         # cells of the map's walls and next to them: never "new"
        self.walls = None             # cells of the room's walls, the only ones that cannot be pushed
        self.virtual = []             # (x, y) of virtual wall points, map frame
        self.things = []              # (x, y, radius) of furniture the camera recognised, map frame
        self.trouble = []             # (x, y, radius) where the robot got stuck, held or wedged: never again

    # -------------------------------------------------- input

    def set_map(self, grid, data, raw=None, walls=None):
        """raw: the map before it was tidied up. Its poles that are gone from data come back, unless they
        are the ragged edge of a wall (2 cells). Was it only a stray return, beams free it (add_scan).
        walls: which cells are the room's walls (bool array); None: every occupied one."""
        data = clean(np.asarray(data, dtype=np.int8).reshape(grid.height, grid.width))
        if raw is not None:
            data[poles(raw) & ~widen(data >= OCCUPIED, 2)] = 100
        if self.grid is None:
            self.votes, self.hits, self.low, self.stray = (np.zeros((grid.height, grid.width), dtype=np.uint8)
                                                           for _ in range(4))
            self.driven = np.zeros((grid.height, grid.width), dtype=bool)
            self.floor_seen = np.zeros((grid.height, grid.width), dtype=bool)
            self.table = np.zeros((grid.height, grid.width), dtype=np.uint8)
        elif not grid.same(self.grid):
            self.votes, self.hits, self.low, self.stray = (move_into(a, self.grid, grid)
                                                           for a in (self.votes, self.hits, self.low, self.stray))
            self.driven = move_into(self.driven, self.grid, grid, fill=False)
            self.floor_seen = move_into(self.floor_seen, self.grid, grid, fill=False)
            self.table = move_into(self.table, self.grid, grid)
        self.grid, self.base = grid, data
        self._clusters = None
        self.walls = data >= OCCUPIED if walls is None else walls & (data >= OCCUPIED)
        self.near_wall = widen(data >= OCCUPIED, 2)     # 10 cm: the localization is a few cm off at times

    def add_virtual(self, points):
        self.virtual.extend((float(x), float(y)) for x, y in points)

    def clear_virtual(self):
        n = len(self.virtual) + len(self.trouble)
        self.virtual, self.trouble = [], []
        return n

    def add_trouble(self, x, y, radius=0.35, grow=0.1, most=0.7):
        """The robot got into trouble at (x, y): a disc of floor it never plans into again. Trouble again
        near a zone makes that zone bigger (grow m, up to most): it was not big enough. Returns its radius."""
        for i, (tx, ty, r) in enumerate(self.trouble):
            if math.hypot(x - tx, y - ty) <= r + 0.1:
                self.trouble[i] = ((tx + x) / 2, (ty + y) / 2, min(r + grow, most))
                return self.trouble[i][2]
        self.trouble.append((float(x), float(y), float(radius)))
        return radius

    def add_scan(self, lx, ly, angles, ranges):
        """One scan: laser at (lx, ly) in the map, beam directions (map frame, rad) and ranges (m) of
        the beams with a return. Returns True if the set of freed cells changed."""
        if self.grid is None or len(ranges) == 0:
            return False
        g = self.grid
        before = (self.freed(), self.added())
        clusters_before = self.clusters()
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

        # where a beam ends, something is there
        ex = lx + np.cos(angles) * ranges
        ey = ly + np.sin(angles) * ranges
        ec = np.floor((ex - g.ox) / g.res).astype(np.int64)
        er = np.floor((ey - g.oy) / g.res).astype(np.int64)
        hit = np.zeros((g.height, g.width), dtype=bool)         # those cells and their neighbours
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                r, c = er + dr, ec + dc
                ok = (c >= 0) & (c < g.width) & (r >= 0) & (r < g.height)
                hit[r[ok], c[ok]] = True

        # new obstacles: a beam passing through a cell takes a hit back (up to 2 cells before its end),
        # unless another beam of this scan ends there: most beams just miss the leg of a chair
        through = (s[None, :] <= np.minimum(ranges - 2 * g.res, self.max_trace)[:, None]) & (cols >= 0) & \
            (cols < g.width) & (rows >= 0) & (rows < g.height)
        if through.any():
            flat = np.unique(rows[through] * g.width + cols[through])
            flat = flat[~hit.reshape(-1)[flat]]
            h = self.hits.reshape(-1)
            h[flat] = np.maximum(h[flat].astype(np.int16) - 1, 0).astype(np.uint8)

        self.votes[hit] = 0                                     # not gone
        ok = (ec >= 0) & (ec < g.width) & (er >= 0) & (er < g.height) & (ranges <= self.add_range)
        flat = np.unique(er[ok] * g.width + ec[ok])
        flat = flat[~self.near_wall.reshape(-1)[flat] & (self.base.reshape(-1)[flat] >= 0)]
        h = self.hits.reshape(-1)
        h[flat] = np.minimum(h[flat].astype(np.int16) + 2, 2 * self.add_votes).astype(np.uint8)
        st = self.stray.reshape(-1)
        st[flat] = np.minimum(st[flat].astype(np.int16) + 1, self.stray_max).astype(np.uint8)
        self.scan_count += 1
        if self.scan_count % self.stray_decay == 0:
            self.stray[self.stray > 0] -= 1
        self._clusters = None
        after = (self.freed(), self.added())
        return not (np.array_equal(before[0], after[0]) and np.array_equal(before[1], after[1])
                    and np.array_equal(clusters_before, self.clusters()))

    def add_low(self, obstacles, floor):
        """One depth frame: (x, y) map points where the camera saw something lower than the LiDAR,
        and where it saw the floor. Returns True if the set of low obstacle cells changed."""
        if self.grid is None:
            return False
        before = self.low_cells()
        for points, step in ((floor, -1), (obstacles, 2)):
            flat = self._flat(points)
            if len(flat):
                v = self.low.reshape(-1)
                v[flat] = np.clip(v[flat].astype(np.int16) + step, 0, 2 * self.low_votes).astype(np.uint8)
                # floor the camera saw is bare floor; where it saw something low, not (any more)
                self.floor_seen.reshape(-1)[flat] = step < 0
        return not np.array_equal(before, self.low_cells())

    def add_tables(self, points):
        """One depth frame: (x, y) map points under a table top's edge. Returns True if table_cells()
        changed. Never taken back by what is seen later: a table does not move by itself (clear_low() and a
        new map clear them)."""
        if self.grid is None:
            return False
        flat = self._flat(points)
        if not len(flat):
            return False
        v = self.table.reshape(-1)
        before = int((v >= self.table_votes).sum())
        v[flat] = np.minimum(v[flat].astype(np.int16) + 1, 255).astype(np.uint8)
        return int((v >= self.table_votes).sum()) != before

    def table_cells(self):
        """Under a table's edge, grown by a cell so the edge is a closed line (bool array); none while
        tables is off."""
        if self.grid is None or not self.tables:
            return np.zeros((self.grid.height, self.grid.width), dtype=bool) if self.grid is not None else None
        return widen(self.table >= self.table_votes, 1)

    def free_robot(self, x, y, radius, body=0.12):
        """Where the robot stands nothing else can: no low obstacle, no new obstacle and no scattered
        return within radius of (x, y). (A wrong mark under the robot would hold it for ever: every move
        collides, and Nav2 finds no path out.) The body m around (x, y) is also remembered as driven:
        the robot was there, so it is floor for good (live() never marks it again). body is less than the
        LIMO's half width (0.11 m) plus a little, so a few cm of localization error clear no wall."""
        if self.grid is None:
            return
        g = self.grid
        k = int(math.ceil(radius / g.res))
        here = g.cell(x, y)
        if here is None:
            return
        r0, c0 = here
        rows, cols = np.ogrid[max(r0 - k, 0):min(r0 + k + 1, g.height), max(c0 - k, 0):min(c0 + k + 1, g.width)]
        near = (rows - r0) ** 2 + (cols - c0) ** 2 <= k * k
        for arr in (self.low, self.hits, self.stray):
            arr[rows, cols] = np.where(near, 0, arr[rows, cols])
        kb = body / g.res
        self.driven[rows, cols] |= (rows - r0) ** 2 + (cols - c0) ** 2 <= kb * kb
        self._clusters = None

    def around(self, robot, radius):
        """Cells within radius m of robot (x, y) (bool array); none when robot is None."""
        g = self.grid
        mask = np.zeros((g.height, g.width), dtype=bool)
        here = g.cell(*robot) if robot else None
        if here is None:
            return mask
        k = int(math.ceil(radius / g.res))
        r0, c0 = here
        rows, cols = np.ogrid[max(r0 - k, 0):min(r0 + k + 1, g.height), max(c0 - k, 0):min(c0 + k + 1, g.width)]
        mask[rows, cols] = (rows - r0) ** 2 + (cols - c0) ** 2 <= k * k
        return mask

    def clear_low(self):
        n = int(self.low_cells().sum()) if self.grid is not None else 0
        if self.grid is not None:
            self.low[:] = 0
            self.table[:] = 0
        return n

    def _flat(self, points):
        """Flat indices (unique) of the cells under (x, y) points."""
        pts = np.asarray(points, dtype=float).reshape(-1, 2)
        g = self.grid
        c = np.floor((pts[:, 0] - g.ox) / g.res).astype(np.int64)
        r = np.floor((pts[:, 1] - g.oy) / g.res).astype(np.int64)
        ok = (c >= 0) & (c < g.width) & (r >= 0) & (r < g.height)
        return np.unique(r[ok] * g.width + c[ok])

    # -------------------------------------------------- output

    def freed(self):
        """Cells occupied in the map that the LiDAR now sees through (bool array)."""
        if self.grid is None:
            return None
        return (self.votes >= self.need) & (self.base >= OCCUPIED)

    def added(self):
        """Free cells of the map where the LiDAR now sees something (bool array)."""
        if self.grid is None:
            return None
        return (self.hits >= self.add_votes) & ~self.near_wall

    def clusters(self):
        """Cells with returns where several scans put returns close together (bool array): legs and other
        thin things the LiDAR only grazes. A cell of its own, hit once, is noise."""
        if self.grid is None:
            return None
        if self._clusters is None:          # worked out once per scan, however often it is asked for
            k = self.cluster_radius
            # sums over every (2k+1) x (2k+1) square at once, from running totals (an integral image)
            s = np.pad(self.stray.astype(np.int32), ((k + 1, k), (k + 1, k))).cumsum(0).cumsum(1)
            h, w = self.stray.shape
            n = 2 * k + 1
            near = s[n:n + h, n:n + w] - s[:h, n:n + w] - s[n:n + h, :w] + s[:h, :w]
            self._clusters = (near >= self.cluster_hits) & (self.stray > 0) & ~self.near_wall
        return self._clusters

    def low_cells(self):
        """Cells where the depth camera sees something lower than the LiDAR (bool array)."""
        if self.grid is None:
            return None
        return self.low >= self.low_votes

    def virtual_cells(self):
        if self.grid is None:
            return []
        cells = (self.grid.cell(x, y) for x, y in self.virtual)
        return [c for c in cells if c is not None]

    def export_edits(self):
        """What the LiDAR changed, in map coordinates (cell centres), to keep across restarts:
        {'freed': [[x, y], ...], 'added': [[x, y], ...]}."""
        if self.grid is None:
            return {'freed': [], 'added': []}
        g = self.grid

        def points(mask):
            rr, cc = np.nonzero(mask)
            return [[round(g.ox + (c + 0.5) * g.res, 3), round(g.oy + (r + 0.5) * g.res, 3)] for r, c in zip(rr, cc)]
        return {'freed': points(self.freed()), 'added': points(self.added()),
                'trouble': [[round(x, 3), round(y, 3), round(r, 3)] for x, y, r in self.trouble]}

    def import_edits(self, edits):
        """Start from edits saved earlier: those cells count as seen through / seen occupied the
        full number of times. A beam that ends on a freed cell again (or passes through an added one)
        undoes it as usual, so a wrong edit corrects itself. Returns the number of cells applied."""
        if self.grid is None or not edits:
            return 0
        n = 0
        for key, arr, value in (('freed', self.votes, self.need), ('added', self.hits, self.add_votes)):
            for x, y in edits.get(key, []):
                cell = self.grid.cell(x, y)
                if cell is not None:
                    arr[cell] = max(arr[cell], value)
                    n += 1
        for x, y, r in edits.get('trouble', []):
            if all(math.hypot(x - tx, y - ty) > 0.05 for tx, ty, _ in self.trouble):
                self.trouble.append((float(x), float(y), float(r)))
                n += 1
        return n

    def fixed(self):
        """What cannot be pushed (bool array): the walls, and what did not move when the robot tried."""
        out = self.walls & ~self.freed()
        for r, c in self.virtual_cells():
            out[r, c] = True
        out |= self.trouble_cells()
        return out

    def harsh(self):
        """What only the depth camera sees (low things, black chair feet) and the scattered returns of chair
        legs, one cell (5 cm) wider all round (bool array): both are only seen in part, and the robot drove
        onto what it passed too closely."""
        return widen(self.low_cells() | self.clusters(), 1)

    def live(self, robot=None, robot_radius=0.2, push=False, unseen=0):
        """The map to plan on (int8 array). robot: its (x, y), never inside a gap that is closed (the
        planner would not get it out again). push: everything that is not fixed() is PUSHABLE, so a
        path may lead through it where the way around is much longer. unseen: the value (a small cost) of
        free cells the depth camera has not seen as bare floor and the robot has not driven over: the
        LiDAR sees only 0.12 m up, the camera also what lies lower, so paths keep to the floor it saw."""
        out = self.base.copy()
        # where the robot stands is floor, also before the LiDAR (front only) has seen it: the planner does not
        # go through unknown space, and would find no path from there
        out[(out < 0) & self.around(robot, robot_radius + 0.1)] = 0
        out[self.freed()] = 0
        # what the sensors added never where the robot stands: it would be shut in, with no path out
        # 0.1 m past robot_radius: harsh() is wider, and a cell under the padded footprint = "Start occupied"
        out[(self.added() | self.harsh()) & ~self.around(robot, robot_radius + 0.1)] = 100
        for r, c in self.virtual_cells():
            out[r, c] = 100
        out[self.thing_cells(robot)] = 100
        out[self.trouble_cells(robot)] = 100
        out[self.table_cells() & ~self.around(robot, robot_radius + 0.05)] = 100
        fixed = self.fixed() if push else None
        if self.min_gap > 0:
            here = self.grid.cell(*robot) if robot else None
            gap = self.min_gap / self.grid.res
            spare = (*here, robot_radius / self.grid.res) if here else None
            out[close_gaps(self.solid(out, robot), gap, spare)] = 100
            if push:
                fixed |= close_gaps(fixed, gap, spare)
        # where the robot has driven is floor, whatever the sensors or a closed gap say; only a virtual
        # wall (the user's) stays. So is where it stands now (its body, 0.14 m): a wall drawn there is a map
        # that slipped, and the planner would say "Start occupied" and plan nothing at all
        safe = self.driven | self.around(robot, 0.14)
        for r, c in self.virtual_cells():
            safe[r, c] = False
        # it drove under a table before the option was on: that is no way through now
        safe &= ~(self.table_cells() & ~self.around(robot, 0.14))
        # nor where it got into trouble: it drove there, and that is how it got stuck
        safe &= ~self.trouble_cells(robot)
        out[safe] = 0
        if unseen > 0:
            out[(out == 0) & ~self.floor_seen & ~safe] = unseen
        if push:
            out[(out >= OCCUPIED) & ~fixed] = PUSHABLE
        return out

    def solid(self, out, robot=None):
        """The obstacles gaps are closed between (bool array): lines of 3 cells or more on the map, and what
        the sensors confirmed (scattered returns that kept coming back, low obstacles, furniture, virtual
        walls). Not the lone specks of noise all over the map: closing every gap between those filled
        whole areas of floor."""
        occ = out >= OCCUPIED
        keep = occ & (neighbours(occ) >= 2)
        keep |= self.harsh() | self.thing_cells(robot) | self.table_cells() | self.trouble_cells(robot)
        for r, c in self.virtual_cells():
            keep[r, c] = True
        return keep

    def thing_cells(self, robot=None, keep_off=0.3):
        """The floor the furniture stands on (bool array), except within keep_off m of the robot: its
        place on the map is not exact, and the robot must be able to leave."""
        return self.discs(self.things, robot, keep_off)

    def trouble_cells(self, robot=None, keep_off=0.35):
        """The trouble zones (bool array), except within keep_off m of the robot: its padded footprint reaches
        0.27 m to the corners, and anything under it makes Nav2 say "Start occupied" and plan nothing."""
        return self.discs(self.trouble, robot, keep_off)

    def discs(self, items, robot=None, keep_off=0.3):
        """Cells within radius of (x, y) of each (x, y, radius) item, except within keep_off of the robot."""
        g = self.grid
        mask = np.zeros((g.height, g.width), dtype=bool)
        for tx, ty, radius in items:
            here = g.cell(tx, ty)
            if here is None:                # on another piece of the map
                continue
            k = int(math.ceil(radius / g.res))
            rows, cols = np.ogrid[max(here[0] - k, 0):min(here[0] + k + 1, g.height),
                                  max(here[1] - k, 0):min(here[1] + k + 1, g.width)]
            x, y = g.ox + (cols + 0.5) * g.res, g.oy + (rows + 0.5) * g.res
            disc = (x - tx) ** 2 + (y - ty) ** 2 <= radius ** 2
            if robot:
                disc &= (x - robot[0]) ** 2 + (y - robot[1]) ** 2 > keep_off ** 2
            mask[rows, cols] |= disc
        return mask

    def virtual_only(self, push=False, robot=None, robot_radius=0.2):
        """Unknown everywhere except what the LiDAR cannot see, the virtual walls and the low obstacles
        (for the local costmap's static layer). push: fixed() instead; the local costmap's obstacle
        layer is off then, so this is all the controller brakes for. Nothing within robot_radius of
        robot (x, y): backing up and turning would collide with it."""
        out = np.full((self.grid.height, self.grid.width), -1, dtype=np.int8)
        if push:
            out[self.fixed()] = 100
            return out
        # the obstacle layer clears legs between scans: the clusters stay here
        out[(self.harsh() | self.table_cells()) & ~self.around(robot, robot_radius + 0.1) & ~self.driven] = 100
        out[self.trouble_cells(robot)] = 100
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
