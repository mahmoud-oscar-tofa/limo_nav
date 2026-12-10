"""Where to stop in front of an object: as close as is safe, facing it. No ROS, so it can be tested.

"Safe" is what Nav2 and the safety layer accept:
- the footprint at the goal touches no lethal cell of the global costmap and no unknown cell, and its
  centre is not in the inscribed zone (Nav2's own collision rule, so the planner can end there);
- the gap from the front edge to the object is at least min_gap: closer, the collision monitor's
  stop zone (0.20 m ahead of the footprint) would stop the robot before it gets there. Objects lower
  than the LiDAR are only seen by the depth camera, whose stop zone reaches further (low_gap).
Candidates are tried from the smallest gap up, all around the object.
"""
import math

FRONT = 0.161           # base_link -> front edge (m), like limo_nav2's footprint
HALF_WIDTH = 0.11
LIDAR_HEIGHT = 0.116    # objects whose top is lower are only seen by the depth camera
LETHAL, INSCRIBED, UNKNOWN = 100, 99, -1     # nav2 costmap values as published in an OccupancyGrid


class Grid:
    """An OccupancyGrid (Nav2's costmap) as plain values: cost(x, y) in map metres."""

    def __init__(self, width, height, resolution, origin_x, origin_y, data):
        self.w, self.h, self.res = width, height, resolution
        self.ox, self.oy = origin_x, origin_y
        self.data = data

    @classmethod
    def from_msg(cls, m):
        i = m.info
        return cls(i.width, i.height, i.resolution, i.origin.position.x, i.origin.position.y, list(m.data))

    def cost(self, x, y):
        i, j = int((x - self.ox) / self.res), int((y - self.oy) / self.res)
        if not (0 <= i < self.w and 0 <= j < self.h):
            return UNKNOWN
        return self.data[j * self.w + i]


def footprint_points(x, y, yaw, step=0.04):
    """Points covering the robot's rectangle at pose (x, y, yaw)."""
    c, s = math.cos(yaw), math.sin(yaw)
    nx, ny = int(2 * FRONT / step) + 1, int(2 * HALF_WIDTH / step) + 1
    for a in range(nx + 1):
        fx = -FRONT + 2 * FRONT * a / nx
        for b in range(ny + 1):
            fy = -HALF_WIDTH + 2 * HALF_WIDTH * b / ny
            yield x + fx * c - fy * s, y + fx * s + fy * c


def pose_is_safe(grid, x, y, yaw):
    centre = grid.cost(x, y)
    if centre == UNKNOWN or centre >= INSCRIBED:
        return False
    for px, py in footprint_points(x, y, yaw):
        v = grid.cost(px, py)
        if v == UNKNOWN or v >= LETHAL:
            return False
    return True


def gap_needed(obj, min_gap=0.25, low_gap=0.45):
    """The smallest safe front gap for this object: low_gap when only the depth camera can see it."""
    top = 2 * obj['z']                 # z is the object's centre height
    return low_gap if top < LIDAR_HEIGHT + 0.02 else min_gap


def approach_poses(grid, obj, min_gap=0.25, low_gap=0.45, max_gap=1.2, gap_step=0.05, angle_step=15):
    """Safe poses facing the object, nearest first: [(gap, x, y, yaw)]."""
    radius = max(0.03, obj.get('size', 0.2) / 2)
    first = gap_needed(obj, min_gap, low_gap)
    out = []
    n = 0
    while first + n * gap_step <= max_gap + 1e-9:
        gap = first + n * gap_step
        d = radius + gap + FRONT          # object centre -> robot centre
        for k in range(0, 360, angle_step):
            a = math.radians(k)
            x, y = obj['x'] + d * math.cos(a), obj['y'] + d * math.sin(a)
            yaw = math.atan2(obj['y'] - y, obj['x'] - x)
            if pose_is_safe(grid, x, y, yaw):
                out.append((round(gap, 3), x, y, yaw))
        n += 1
    return out


def front_gap(pose, obj):
    """Gap from the robot's front edge to the object's surface (m), the robot at pose (x, y, yaw)."""
    fx, fy = pose[0] + FRONT * math.cos(pose[2]), pose[1] + FRONT * math.sin(pose[2])
    return math.hypot(obj['x'] - fx, obj['y'] - fy) - max(0.03, obj.get('size', 0.2) / 2)
