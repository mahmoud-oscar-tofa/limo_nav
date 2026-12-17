"""Where to stop in front of an object: as close as is safe, facing it. No ROS, so it can be tested.

The same rule as testing/limo_navigation's approach.py, on Nav2's own nav2_msgs/Costmap (what
BasicNavigator.getGlobalCostmap() returns: 253 inscribed, 254 lethal, 255 unknown):
- the footprint at the goal touches no lethal or unknown cell and its centre is not in the
  inscribed zone (Nav2's collision rule, so the planner can end there);
- the gap from the front edge to the object is at least min_gap (closer, the collision monitor's
  0.20 m stop zone stops the robot first); low objects, only seen by the depth camera, need low_gap.
Candidates go from the smallest gap up, all around the object.
"""
import math

from mission_control.logic import PUSHABLE, cost_at

FRONT = 0.161            # base_link -> front edge (m), limo_nav2's footprint
HALF_WIDTH = 0.11
LIDAR_HEIGHT = 0.116     # objects whose top is lower are only seen by the depth camera
INSCRIBED, LETHAL, UNKNOWN = 253, 254, 255


def footprint_points(x, y, yaw, step=0.04, padding=0.0):
    """Points covering the robot's rectangle, padding m larger on every side, at pose (x, y, yaw)."""
    c, s = math.cos(yaw), math.sin(yaw)
    half_x, half_y = FRONT + padding, HALF_WIDTH + padding
    nx, ny = int(2 * half_x / step) + 1, int(2 * half_y / step) + 1
    for a in range(nx + 1):
        fx = -half_x + 2 * half_x * a / nx
        for b in range(ny + 1):
            fy = -half_y + 2 * half_y * b / ny
            yield x + fx * c - fy * s, y + fx * s + fy * c


def pose_is_safe(costmap, x, y, yaw, padding=0.0):
    if cost_at(costmap, x, y) >= INSCRIBED:
        return False
    costs = (cost_at(costmap, px, py) for px, py in footprint_points(x, y, yaw, padding=padding))
    return all(c < LETHAL and c != PUSHABLE for c in costs)


def gap_needed(obj, min_gap=0.25, low_gap=0.45):
    """The smallest safe front gap for this object: low_gap when only the depth camera sees it."""
    z = obj.get('z')
    if z is None:
        return min_gap
    return low_gap if 2 * z < LIDAR_HEIGHT + 0.02 else min_gap


def approach_poses(costmap, obj, min_gap=0.25, low_gap=0.45, max_gap=1.2, gap_step=0.05, angle_step=15,
                   padding=0.0):
    """Safe poses facing obj ({x, y[, z, size]}), nearest first: [(gap, x, y, yaw)]. padding: m Nav2
    keeps free around the robot (a pose without that room is one it refuses)."""
    radius = max(0.03, obj.get('size', 0.2) / 2)
    first = gap_needed(obj, min_gap, low_gap)
    out, n = [], 0
    while first + n * gap_step <= max_gap + 1e-9:
        gap = first + n * gap_step
        d = radius + gap + FRONT          # object centre -> robot centre
        for k in range(0, 360, angle_step):
            a = math.radians(k)
            x, y = obj['x'] + d * math.cos(a), obj['y'] + d * math.sin(a)
            yaw = math.atan2(obj['y'] - y, obj['x'] - x)
            if pose_is_safe(costmap, x, y, yaw, padding):
                out.append((round(gap, 3), x, y, yaw))
        n += 1
    return out


def spread(poses, robot, tried=(), apart=0.3, count=4):
    """Up to count goals to try in turn: the smallest gap first, nearer the robot first within the
    same gap, each at least `apart` m from the ones before and from goals that already failed (a
    pose next to an unreachable one is usually unreachable too)."""
    ordered = sorted(poses, key=lambda p: (p[0], math.dist(p[1:3], robot)))
    out = []
    for p in ordered:
        if all(math.dist(p[1:3], q[1:3]) >= apart for q in list(out) + list(tried)):
            out.append(p)
            if len(out) == count:
                break
    return out


def front_clearance(ranges, angle_min, angle_increment, laser_x=0.105, half_width=HALF_WIDTH + 0.02):
    """Free space (m) between the robot's front edge and the nearest LiDAR point in the robot's lane
    (its width + 2 cm a side) straight ahead; inf when the lane is empty. laser_x: base_link -> LiDAR."""
    best = math.inf
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r <= 0.0:
            continue
        a = angle_min + i * angle_increment
        x, y = laser_x + r * math.cos(a), r * math.sin(a)
        if x > FRONT - 0.01 and abs(y) <= half_width:
            best = min(best, x - FRONT)
    return best


def front_gap(pose, obj):
    """Gap from the robot's front edge to the object's surface (m), the robot at pose (x, y, yaw)."""
    fx, fy = pose[0] + FRONT * math.cos(pose[2]), pose[1] + FRONT * math.sin(pose[2])
    return math.hypot(obj['x'] - fx, obj['y'] - fy) - max(0.03, obj.get('size', 0.2) / 2)
