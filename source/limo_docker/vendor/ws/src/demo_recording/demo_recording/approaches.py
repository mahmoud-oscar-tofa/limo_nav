"""Which ways to drive up to one point, so that a dataset sees it from all sides (no ROS here).

Round after round around the point: `angles` directions per round, each round turned a little against the
one before, and from another distance, so no two passes are the same. The first one is on the side the
robot is on, and neighbours follow each other, so the way to the next start is short.
"""
import math
from dataclasses import dataclass

DISTANCES = (1.0, 0.75, 1.25)       # of the distance asked for, round by round


@dataclass
class Approach:
    number: int         # from 1
    round: int          # from 1
    angle: float        # rad, map frame: from the point to where the robot starts
    distance: float     # m from the point to where it starts


def approaches(point, robot, angles, rounds, distance):
    first, step = math.atan2(robot[1] - point[1], robot[0] - point[0]), 2 * math.pi / angles
    return [Approach(r * angles + k + 1, r + 1, math.remainder(first + (k + r / rounds) * step, 2 * math.pi),
                     distance * DISTANCES[r % len(DISTANCES)])
            for r in range(rounds) for k in range(angles)]


def facing(point, angle, distance):
    """The pose (x, y, yaw) at that angle and distance from point, looking at it."""
    return (point[0] + distance * math.cos(angle), point[1] + distance * math.sin(angle),
            math.remainder(angle + math.pi, 2 * math.pi))


def length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def straight_enough(points, start, end):
    """Does the path lead up to the point from the side it starts on, instead of around an obstacle?"""
    return len(points) > 1 and length(points) <= 1.3 * math.dist(start[:2], end[:2]) + 0.3


def off_by(point, pose):
    """(m from pose to point, rad the robot looks past it)"""
    bearing = math.atan2(point[1] - pose[1], point[0] - pose[0])
    return math.dist(point[:2], pose[:2]), abs(math.remainder(bearing - pose[2], 2 * math.pi))
