"""The next place to look from: the free spot that would show the most space not seen yet.

Adapted from the integration track's viewpoint search (testing/integration/search_course.py,
next_view and FreeSpace.coverage on branch testing-integration): around the robot, candidate spots
on 8 bearings at a few distances; each is scored by casting 32 rays of up to 2 m over the costmap
and counting the cells it would see that no visited spot saw, unknown cells (frontier) counting 3
times. Kept from there: the 0.5 m minimum from every visited spot and the frontier weight. Changed:
a spot must show at least min_gain new cells (there: any); it works on Nav2's global costmap
instead of the raw SLAM grid (inflation already holds the clearance); and a candidate only needs a
free spot, not a straight free line to it, because Nav2 plans the way there (and target_search
gives up on a spot it cannot reach).

No ROS here, so it can be tested: a grid is a 2D array of Nav2 costs (0 free ... 253 inscribed,
254 lethal, 255 unknown) with its resolution and origin.
"""
import math

import numpy as np

UNKNOWN = 255
BLOCKED = 253          # inscribed and above: the robot does not fit
SEE_THROUGH = 128      # below: free enough to see across (inflation is not a wall)


class Grid:
    def __init__(self, cost, resolution, origin_x, origin_y):
        self.cost = np.asarray(cost, dtype=np.uint8)
        self.res, self.ox, self.oy = resolution, origin_x, origin_y
        self.h, self.w = self.cost.shape

    @classmethod
    def from_costmap(cls, costmap):
        """A nav2_msgs/Costmap (BasicNavigator.getGlobalCostmap())."""
        m = costmap.metadata
        cost = np.asarray(costmap.data, dtype=np.uint8).reshape(m.size_y, m.size_x)
        return cls(cost, m.resolution, m.origin.position.x, m.origin.position.y)

    def cell(self, x, y):
        return int((x - self.ox) / self.res), int((y - self.oy) / self.res)

    def at(self, x, y):
        i, j = self.cell(x, y)
        if not (0 <= i < self.w and 0 <= j < self.h):
            return UNKNOWN
        return int(self.cost[j, i])

    def fits(self, x, y, pad=0.10):
        """The robot can stand at (x, y): known, below inscribed, also pad m around."""
        for dx, dy in ((0, 0), (pad, 0), (-pad, 0), (0, pad), (0, -pad)):
            c = self.at(x + dx, y + dy)
            if c == UNKNOWN or c >= BLOCKED:
                return False
        return True

    def view(self, x, y, rays=32, reach=2.0, step=0.10):
        """Cells (coarse keys of 0.2 m) seen from (x, y): (free, frontier)."""
        free, frontier = set(), set()
        for k in range(rays):
            a = 2 * math.pi * k / rays
            for n in range(1, int(reach / step) + 1):
                px, py = x + n * step * math.cos(a), y + n * step * math.sin(a)
                key = (math.floor(px / 0.2), math.floor(py / 0.2))
                c = self.at(px, py)
                if c == UNKNOWN:
                    frontier.add(key)
                    break
                if c >= SEE_THROUGH:
                    break
                free.add(key)
        return free, frontier


def next_view(grid, robot, visited, steps=(2.0, 1.4, 0.8), min_apart=0.5, frontier_weight=3, min_gain=8):
    """(x, y, yaw) to look from next, or None when no spot shows anything new.

    robot: (x, y, yaw) now; visited: (x, y) spots already looked from (the robot's included).
    yaw faces away from where the robot is, so it arrives looking into the new space.
    min_gain: new 0.2 m cells a spot must show (frontier ones weighted); below that it is only
    corners the rays missed, and the search would hop around for slivers.
    """
    seen = set()
    for vx, vy in list(visited) + [robot[:2]]:
        f, e = grid.view(vx, vy)
        seen |= f | e
    best = None
    for b in range(8):
        a = robot[2] + b * math.pi / 4
        for d in steps:
            x, y = robot[0] + d * math.cos(a), robot[1] + d * math.sin(a)
            if not grid.fits(x, y):
                continue
            if any(math.dist((x, y), v) < min_apart for v in list(visited) + [robot[:2]]):
                continue
            f, e = grid.view(x, y)
            gain = len(f - seen) + frontier_weight * len(e - seen)
            # ties: the smaller turn first, then the farther spot
            score = (gain, -abs(math.remainder(a - robot[2], 2 * math.pi)), d)
            if gain >= min_gain and (best is None or score > best[0]):
                best = (score, (x, y, math.remainder(a, 2 * math.pi)))
    return best[1] if best else None
