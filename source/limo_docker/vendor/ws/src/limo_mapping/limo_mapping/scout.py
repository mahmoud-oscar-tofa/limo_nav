"""Where to look next: one planner for mapping a room and for searching it (numpy only, no ROS).

explore (limo_mapping) maps with it, target_search finds objects with it, also without any map yet.
A goal is one of two kinds:

- frontier: the edge of the known map (frontier.py). Comes first: it is what makes the map grow.
- view: a spot from which the camera sees floor it has not seen yet. The LiDAR looks 220 degrees
  wide and 6 m far, the camera only about 65 degrees and 3 m, so a mapped room still has corners no
  object was ever looked for in. They come once no frontier is left.

Not the same spot again and again: the scout remembers what the camera has seen, every spot it has
been to and every goal that failed. A goal costs its path, the turn towards it and a surcharge for
every earlier visit close by; after `max_visits` visits a spot is not chosen any more.
"""
import math
from dataclasses import dataclass

import numpy as np

from limo_mapping.frontier import dilate, find, path_lengths

WIDE = 0.2          # m more room on every side with "keep to open space": goals and the way to them on pathways


@dataclass
class Goal:
    x: float            # where the robot should stand (map, m)
    y: float
    yaw: float
    kind: str           # 'frontier' or 'view'
    gain: float         # frontier: its length (m); view: floor the camera would see for the first time (m2)
    path: float         # m to drive
    cx: float           # the middle of what it goes to look at
    cy: float


def distances(grid, x, y, robot_radius):
    """Path length (m) from the robot to every cell it fits in (inf: cannot get there), or None."""
    r = max(1, math.ceil(robot_radius / grid.res))
    here = grid.cell(x, y)
    if here is None:
        return None
    passable = grid.seen_free & ~dilate(grid.occupied, r)
    seeds = np.zeros_like(passable)
    near = r * 3                    # the robot itself may stand closer to a wall than its radius
    seeds[max(here[0] - near, 0):here[0] + near + 1, max(here[1] - near, 0):here[1] + near + 1] = True
    seeds &= passable
    return path_lengths(passable, seeds, grid.res) if seeds.any() else None


class Scout:
    def __init__(self, robot_radius=0.22, approach=0.6, min_frontier=0.3, fov=1.1, see_range=3.0,
                 min_view=0.6, max_visits=2, views=True):
        self.robot_radius, self.approach, self.min_frontier = robot_radius, approach, min_frontier
        self.fov, self.see_range, self.min_view = fov, see_range, min_view      # rad, m, m2
        self.max_visits, self.views = max_visits, views
        self.open_first = True      # the page's tickboxes (/explore/style), see apply()
        self.big_first = None       # True: biggest openings first, False: nearest first, None: as next() is asked
        self.wide = False           # keep to open space: goals only where the robot gets along pathways
        self.straight = False       # go straight: a turn weighs 4 x as much (every turn adds error to the map)
        self.visited = []           # (x, y) where it has stood for a goal
        self.stared = []            # middles of frontiers it has stood in front of
        self.blocked = []           # middles of goals it could not get to
        self.seen = None            # bool per cell: the camera has seen it
        self._frame = None          # (res, ox, oy, h, w) of seen

    # -------------------------------------------------- what the camera has seen

    def _fit(self, grid):
        """seen, on the cells of grid (the map grows and its origin moves while mapping)."""
        frame = (grid.res, grid.ox, grid.oy, grid.h, grid.w)
        if frame == self._frame:
            return
        new = np.zeros((grid.h, grid.w), dtype=bool)
        if self.seen is not None and abs(self._frame[0] - grid.res) < 1e-9:
            dr, dc = round((self._frame[2] - grid.oy) / grid.res), round((self._frame[1] - grid.ox) / grid.res)
            oh, ow = self.seen.shape
            r0, c0, r1, c1 = max(0, dr), max(0, dc), min(grid.h, oh + dr), min(grid.w, ow + dc)
            if r1 > r0 and c1 > c0:
                new[r0:r1, c0:c1] = self.seen[r0 - dr:r1 - dr, c0 - dc:c1 - dc]
        self.seen, self._frame = new, frame

    def _rays(self, grid, x, y, angles):
        """(rows, cols, visible) of the cells along rays from (x, y), up to the first occupied one."""
        d = np.arange(0.3, self.see_range, grid.res)
        cols = np.floor((x + np.cos(angles)[:, None] * d - grid.ox) / grid.res).astype(int)
        rows = np.floor((y + np.sin(angles)[:, None] * d - grid.oy) / grid.res).astype(int)
        inside = (rows >= 0) & (rows < grid.h) & (cols >= 0) & (cols < grid.w)
        rows, cols = np.where(inside, rows, 0), np.where(inside, cols, 0)
        wall = ~inside | grid.occupied[rows, cols]
        return rows, cols, np.cumsum(wall, axis=1) == 0

    def look(self, grid, pose):
        """The camera is at pose (x, y, yaw) now: what it sees counts as seen."""
        self._fit(grid)
        rows, cols, visible = self._rays(grid, pose[0], pose[1],
                                         pose[2] + np.linspace(-self.fov / 2, self.fov / 2, 60))
        self.seen[rows[visible], cols[visible]] = True

    # -------------------------------------------------- the next goal

    def visits(self, x, y, within=0.8):
        return sum(math.dist((x, y), v) < within for v in self.visited)

    def cost(self, pose, x, y, path):
        """m: the way there, a turn (an arc: the robot cannot turn on the spot), earlier visits."""
        turn = abs(math.remainder(math.atan2(y - pose[1], x - pose[0]) - pose[2], 2 * math.pi))
        return path + (2.0 if self.straight else 0.5) * turn + 3.0 * self.visits(x, y)

    def apply(self, style, views=False):
        """The page's way of exploring: {"open": most open way first, "big": biggest openings (else nearest)
        first, "views": also drive to look at floor the camera has not seen}. views only where the caller
        lets the page decide it (mapping; a search always looks)."""
        self.open_first = bool(style.get('open', self.open_first))
        self.wide = bool(style.get('wide', self.wide))
        self.straight = bool(style.get('straight', self.straight))
        if 'big' in style:
            self.big_first = bool(style['big'])
        if views and 'views' in style:
            self.views = bool(style['views'])

    def openness(self, grid, x, y, yaw, rays=15):
        """m of room ahead of (x, y) facing yaw: the mean distance to the first wall over the camera's view,
        up to see_range. Unknown floor counts as room: that is where an opening leads."""
        _, _, visible = self._rays(grid, x, y, yaw + np.linspace(-self.fov / 2, self.fov / 2, rays))
        return 0.3 + float(visible.sum(axis=1).mean()) * grid.res

    def next(self, grid, pose, mode='full'):
        """The next Goal from pose (x, y, yaw), or None: everything reachable is mapped and seen.
        mode full: what is close first, so nothing is left behind; fast: the most new map per metre.
        wide: first only goals it reaches along pathways (WIDE m more room on every side, as the page's green;
        from a tight spot the way out to the nearest one counts), only then the rest."""
        self._fit(grid)
        if self.wide:
            goal = self._next(grid, pose, mode, self.robot_radius + WIDE)
            if goal is not None:
                return goal
        return self._next(grid, pose, mode, self.robot_radius)

    def _next(self, grid, pose, mode, radius):
        goals = []
        for f in find(grid, pose[0], pose[1], robot_radius=radius, min_size=self.min_frontier,
                      approach=self.approach, blacklist=self.blocked):
            # still there after standing in front of it: glass, black, too far for the LiDAR
            if any(math.dist((f.cx, f.cy), s) < 0.5 for s in self.stared):
                continue
            if self.visits(f.x, f.y) < self.max_visits:
                goals.append(Goal(f.x, f.y, f.yaw, 'frontier', f.size, f.path, f.cx, f.cy))
        if goals:
            # the most open way first: an opening with 3 m of room behind it beats one in front of a wall
            room = {id(g): self.openness(grid, g.x, g.y, g.yaw) if self.open_first else 0.0 for g in goals}
            if self.big_first is not None:
                mode = 'fast' if self.big_first else 'full'
            if mode == 'fast':
                return max(goals, key=lambda g: (min(g.gain, 3.0) * (0.5 + room[id(g)]))
                           / (self.cost(pose, g.x, g.y, g.path) + 1.0))
            # close ones first, but a big, open opening is worth a detour: it maps the most unknown floor
            return min(goals, key=lambda g: self.cost(pose, g.x, g.y, g.path) - 1.0 * min(g.gain, 4.0)
                       - 2.0 * room[id(g)])
        return self._view(grid, pose, radius) if self.views else None

    def _view(self, grid, pose, radius=None, spacing=0.5, spots=150, rays=48):
        dist = distances(grid, pose[0], pose[1], self.robot_radius if radius is None else radius)
        if dist is None:
            return None
        k = max(1, round(spacing / grid.res))
        rr, cc = np.nonzero(np.isfinite(dist[::k, ::k]))
        rr, cc = rr * k, cc * k
        order = np.argsort(dist[rr, cc])
        if len(order) > spots:
            order = order[np.linspace(0, len(order) - 1, spots).astype(int)]
        new = grid.free & ~self.seen
        angles = np.arange(rays) * 2 * math.pi / rays
        width = max(1, round(self.fov / (2 * math.pi / rays)))
        # floor per ray sample: a sector of the ray's width at that distance
        area = np.arange(0.3, self.see_range, grid.res) * grid.res * 2 * math.pi / rays
        best = None
        for i in order:
            x, y = grid.xy(rr[i], cc[i])
            if self.visits(x, y, 0.4) >= self.max_visits or any(math.dist((x, y), b) < 0.5 for b in self.blocked):
                continue
            rows, cols, visible = self._rays(grid, x, y, angles)
            per_ray = ((visible & new[rows, cols]) * area).sum(axis=1)
            wrapped = np.concatenate([per_ray, per_ray[:width - 1]])
            sector = np.convolve(wrapped, np.ones(width), mode='valid')         # starting at each ray
            s = int(np.argmax(sector))
            gain = float(sector[s])
            if gain < self.min_view:
                continue
            value = gain / (self.cost(pose, x, y, float(dist[rr[i], cc[i]])) + 1.0)
            if best is None or value > best[0]:
                yaw = math.remainder(angles[s] + (width - 1) * math.pi / rays, 2 * math.pi)
                best = (value, Goal(x, y, yaw, 'view', gain, float(dist[rr[i], cc[i]]),
                                    x + math.cos(yaw), y + math.sin(yaw)))
        return best[1] if best else None

    def left(self, grid, goal, rays=48):
        """m2 of floor the camera would still see for the first time from a view goal."""
        self._fit(grid)
        step = 2 * math.pi / rays
        width = max(1, round(self.fov / step))
        angles = goal.yaw + (np.arange(width) - (width - 1) / 2) * step
        rows, cols, visible = self._rays(grid, goal.x, goal.y, angles)
        new = grid.free & ~self.seen
        return float(((visible & new[rows, cols]) * np.arange(0.3, self.see_range, grid.res)).sum() * grid.res * step)

    # -------------------------------------------------- how it went

    def reached(self, goal):
        self.visited.append((goal.x, goal.y))
        if goal.kind == 'frontier':
            self.stared.append((goal.cx, goal.cy))

    def failed(self, goal):
        self.blocked.append((goal.cx, goal.cy) if goal.kind == 'frontier' else (goal.x, goal.y))

    def seen_share(self, grid):
        """Share of the known floor the camera has seen."""
        self._fit(grid)
        n = int(grid.free.sum())
        return float((self.seen & grid.free).sum()) / n if n else 0.0
