"""Which person is the user, and how far away (O5), no ROS.

pick(): among the person boxes of a frame (each with its distance and bearing), the user is the one
nearest to where the user was last seen (within `max_jump` m and `max_turn` rad, and seen at most
`keep` s ago); with no recent user, the largest box (the nearest person).
"""
import math
from dataclasses import dataclass


@dataclass
class Person:
    distance: float          # m, from the camera
    bearing: float           # rad, left positive
    area: float              # box area, pixels


def bearing_of(u, fx, cx):
    """Horizontal angle of pixel column u (left positive, like ROS)."""
    return -math.atan2(u - cx, fx)


class UserTrack:
    def __init__(self, keep=1.0, max_jump=0.6, max_turn=math.radians(25)):
        self.keep, self.max_jump, self.max_turn = keep, max_jump, max_turn
        self.last = None            # (t, Person)

    def pick(self, t, people):
        """The user among people (or None); remembers it."""
        people = [p for p in people if p.distance is not None and math.isfinite(p.distance)]
        if not people:
            return None
        user = None
        if self.last is not None and t - self.last[0] <= self.keep:
            prev = self.last[1]

            def gap(p):
                return math.hypot(p.distance * math.cos(p.bearing) - prev.distance * math.cos(prev.bearing),
                                  p.distance * math.sin(p.bearing) - prev.distance * math.sin(prev.bearing))
            near = [p for p in people if gap(p) <= self.max_jump and abs(p.bearing - prev.bearing) <= self.max_turn]
            if near:
                user = min(near, key=gap)
        if user is None:
            user = max(people, key=lambda p: p.area)
        self.last = (t, user)
        return user

    def distance(self, t, timeout=1.0):
        """Distance of the user, or NaN when not seen for timeout s."""
        if self.last is None or t - self.last[0] > timeout:
            return float('nan')
        return self.last[1].distance
