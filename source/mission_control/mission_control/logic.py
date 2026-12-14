"""Decisions of the mission that need no ROS, so they can be unit-tested."""
import math

FREE = 128  # costmap cost below which a hand-over point counts as free (253 inscribed, 254 lethal, 255 unknown)


def is_lost(distance):
    return distance is None or math.isnan(distance)


def keep_up_wait(distance, waiting, stop_at=1.5, resume_at=1.0):
    """True if the robot should (keep) wait(ing) for the user. Hysteresis: stop when the user is
    farther than stop_at or not seen, resume only once they are within resume_at."""
    if waiting:
        return is_lost(distance) or distance > resume_at
    return is_lost(distance) or distance > stop_at


def cost_at(costmap, x, y):
    """Cost of the cell at map point (x, y) of a nav2_msgs/Costmap; 255 outside the map."""
    m = costmap.metadata
    i = int((x - m.origin.position.x) / m.resolution)
    j = int((y - m.origin.position.y) / m.resolution)
    if not (0 <= i < m.size_x and 0 <= j < m.size_y):
        return 255
    return costmap.data[j * m.size_x + i]


def ray_free(costmap, a, b, stop_short=0.3, step=0.05):
    """True if no obstacle lies on the line a -> b, ignoring the last stop_short m (the object)."""
    length = math.dist(a, b) - stop_short
    n = max(1, int(length / step))
    for k in range(n + 1):
        f = k * step / math.dist(a, b)
        if cost_at(costmap, a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])) >= 253:
            return False
    return True


def handover_candidates(obj, robot, distance=1.5):
    """Points `distance` in front of the object, facing it, starting on the side the robot comes
    from and then swinging out in 30 degree steps to both sides. Yields (x, y, yaw)."""
    base = math.atan2(robot[1] - obj[1], robot[0] - obj[0])
    for k in [0, 1, -1, 2, -2, 3, -3, 4, -4, 5, -5, 6]:
        a = base + k * math.pi / 6
        x, y = obj[0] + distance * math.cos(a), obj[1] + distance * math.sin(a)
        yield x, y, math.atan2(obj[1] - y, obj[0] - x)


def handover_pose(obj, robot, costmap=None, distances=(1.5, 1.2, 1.0)):
    """First hand-over point that is free and sees the object; the straight one if no costmap.
    Tries 1.5 m first (fixed value) and only closer when nothing at 1.5 m works."""
    if costmap is None:
        return next(handover_candidates(obj, robot, distances[0]))
    for d in distances:
        for x, y, yaw in handover_candidates(obj, robot, d):
            if cost_at(costmap, x, y) < FREE and ray_free(costmap, (x, y), obj):
                return x, y, yaw
    return None


def mean_position(points):
    xs, ys = zip(*points)
    return sum(xs) / len(xs), sum(ys) / len(ys)


def nearest_of_class(objects, cls, robot):
    """(x, y) of the nearest object of class cls in [(class, x, y)], or None."""
    found = [(x, y) for c, x, y in objects if c == cls]
    return min(found, key=lambda p: math.dist(p, robot)) if found else None


def known_of_class(objects, cls, robot, rejected=(), apart=0.5):
    """(x, y) of every object of class cls in [(class, x, y)], nearest to robot first, leaving out
    those within apart m of a rejected spot (checked there in vain)."""
    found = [(x, y) for c, x, y in objects if c == cls
             and all(math.dist((x, y), r) > apart for r in rejected)]
    return sorted(found, key=lambda p: math.dist(p, robot))
