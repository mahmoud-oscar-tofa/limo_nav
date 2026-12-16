"""Odometry with the distance from the wheels and the heading from the gyro (no ROS, for testing).

A skid-steer robot such as the LIMO in four-wheel differential mode slips sideways when it turns:
the wheels say 90 degrees, the robot really turned about 70. Wheel odometry is good at distance, so
only its heading is replaced by the integrated gyro.
"""
import math
from collections import deque
from statistics import median

import numpy as np


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def body_delta(prev, cur):
    """Motion from wheel pose prev to cur (x, y, yaw), in the robot frame of prev: (forward, left)."""
    dx, dy = cur[0] - prev[0], cur[1] - prev[1]
    c, s = math.cos(prev[2]), math.sin(prev[2])
    return c * dx + s * dy, -s * dx + c * dy


class GyroCheck:
    """Is the gyro's unit and sign right? Gyro rate / wheel rate while turning is 0.5 to 1.1 driving arcs
    (the wheels slip, so the gyro says less) and far less turning on the spot (the wheels scrub: they turn,
    the robot hardly does), but never negative or much above 1. A driver that reports degrees per second
    (57 times too much) or the other sign would turn the map against the LiDAR on every turn: then the wheel
    heading is better, until the gyro agrees again. A gyro that says less than the wheels is right, also one
    that says about nothing: the robot is stuck (against a chair, a wall) and the wheels turn on the spot. Low
    (-0.3) only catches the wrong sign; a dead gyro reads exactly 0.0 every time, a real one never does.
    (With low 0.3, a turn on the spot made it trust the scrubbing wheels, and the map turned by 20 degrees;
    with 0.02 the same happened whenever the robot was stuck.)"""

    def __init__(self, min_turn=0.3, samples=30, low=-0.3, high=1.6):
        self.min_turn, self.low, self.high = min_turn, low, high
        self.ratios = deque(maxlen=samples)
        self.dead = deque(maxlen=samples)       # the gyro read exactly 0.0

    def add(self, gyro, wheel):
        """Rates (rad/s) at about the same time."""
        if abs(wheel) >= self.min_turn:
            self.ratios.append(gyro / wheel)
            self.dead.append(gyro == 0.0)

    def ratio(self):
        return median(self.ratios) if len(self.ratios) >= self.ratios.maxlen // 2 else None

    def believable(self):
        r = self.ratio()
        return r is None or (self.low <= r <= self.high and not all(self.dead))


class Slip:
    """How much the wheels overstate, learnt while driving: turn = real turn / wheel turn (from the gyro),
    distance = real distance / wheel distance (from SLAM, which matches the scans to the map). A skid-steer
    LIMO slips more on a smooth floor and when it turns harder, so both come from the data, not a constant.

    Every measurement covers a stretch (min_turn rad, min_distance m), so noise averages out, and moves the
    factor by `gain` of the difference: a few stretches settle it. Measurements outside the limits (the robot
    was carried, SLAM corrected a jump) are left out."""

    # distance: driving straight a skid-steer robot slips a few percent; much more than that is wheels spinning
    # against a wall or a box, or SLAM being off, and learning it made every metre after that wrong
    def __init__(self, turn=1.0, distance=1.0, gain=0.15, turn_limits=(0.3, 1.3), distance_limits=(0.85, 1.15),
                 min_turn=0.5, min_distance=0.8):
        self.turn_limits, self.distance_limits = turn_limits, distance_limits
        self.turn = min(max(turn, turn_limits[0]), turn_limits[1])
        self.distance = min(max(distance, distance_limits[0]), distance_limits[1])
        self.gain, self.min_turn, self.min_distance = gain, min_turn, min_distance
        self.real_turn = self.wheel_turn = 0.0      # the stretch of turning so far
        self.turns = self.runs = 0                  # stretches learnt from

    def add_turn(self, real, wheel):
        """rad turned since the last wheel pose: real by the gyro, wheel by the wheels."""
        self.real_turn += real
        self.wheel_turn += wheel
        if abs(self.wheel_turn) < self.min_turn:
            return
        ratio = self.real_turn / self.wheel_turn
        self.real_turn = self.wheel_turn = 0.0
        if self.turn_limits[0] <= ratio <= self.turn_limits[1]:
            self.turn += self.gain * (ratio - self.turn)
            self.turns += 1

    def add_run(self, real, wheel):
        """m along a straight stretch: real by SLAM, wheel by the wheels (before this correction).
        True when it was used."""
        if wheel < self.min_distance:
            return False
        ratio = real / wheel
        if not self.distance_limits[0] <= ratio <= self.distance_limits[1]:
            return False
        self.distance += self.gain * (ratio - self.distance)
        self.runs += 1
        return True


def wall_direction(points, step=5, shortest=0.03, longest=0.3):
    """The direction of the walls in a scan, modulo 90 degrees: (rad in -45..45, strength 0..1).
    points: N x 2, in beam order. Each pair of points `step` beams apart on the same surface (shortest to
    longest m apart: long enough that the LiDAR's cm of noise does not turn it) votes with its length for
    its direction times four, so walls at right angles vote alike. strength is near 1 for a room of
    straight walls at right angles, near 0 for clutter."""
    p = np.asarray(points, dtype=float).reshape(-1, 2)
    if len(p) < 10 + step:
        return 0.0, 0.0
    d = p[step:] - p[:-step]
    length = np.hypot(d[:, 0], d[:, 1])
    ok = (length >= shortest) & (length <= longest)
    if ok.sum() < 10:
        return 0.0, 0.0
    v = (length[ok] * np.exp(4j * np.arctan2(d[ok, 1], d[ok, 0]))).sum() / length[ok].sum()
    return float(np.angle(v) / 4), float(abs(v))


class WallHeading:
    """The room's walls as a landmark for the heading. Most rooms have walls at right angles: once the
    direction of the room on the map is known (the first `learn` good scans), every scan tells how far the
    heading has drifted, modulo 90 degrees, and correct() takes `gain` of it back. Errors above max_error are
    no drift (a wall at another angle, a SLAM jump): left alone."""

    def __init__(self, learn=10, gain=0.3, max_error=math.radians(8), min_strength=0.5):
        self.learn, self.gain, self.max_error, self.min_strength = learn, gain, max_error, min_strength
        self.reset()

    def reset(self):
        self.sum, self.n = 0j, 0

    def room(self):
        """The direction of the room's walls on the map (rad, modulo 90 degrees), None while learning."""
        return float(np.angle(self.sum) / 4) if self.n >= self.learn else None

    def correct(self, map_yaw, seen, strength):
        """map_yaw: the robot's heading on the map; seen, strength: wall_direction() of its scan, in the
        robot frame. Returns the heading correction (rad), 0.0 when there is nothing to correct."""
        if strength < self.min_strength:
            return 0.0
        wall = map_yaw + seen
        if self.n < self.learn:
            self.sum += np.exp(4j * wall)
            self.n += 1
            return 0.0
        error = math.remainder(wall - self.room(), math.pi / 2)
        return -self.gain * error if abs(error) <= self.max_error else 0.0


def offset(fused, wheel):
    """Transform (x, y, yaw) from the fused frame to the wheel odom frame, so that offset followed
    by the wheel pose gives the fused pose. Published as odom_fused -> odom."""
    yaw = wrap(fused[2] - wheel[2])
    c, s = math.cos(yaw), math.sin(yaw)
    return fused[0] - (c * wheel[0] - s * wheel[1]), fused[1] - (s * wheel[0] + c * wheel[1]), yaw


class GyroOdom:
    """Feed it gyro rates and wheel poses as they arrive; pose() is the fused (x, y, yaw)."""

    def __init__(self, bias_gain=0.01, max_bias=0.05, turned=0.06):
        self.x = self.y = self.yaw = 0.0
        self.bias = 0.0              # gyro rate measured while standing still (real gyros drift)
        self.bias_gain = bias_gain   # per gyro sample: about 1 s to settle at 100 Hz
        self.max_bias = max_bias
        self.turned = turned         # rad/s: faster than this is no drift, also with the wheels still
        self.wheel = None            # last wheel pose
        self.yaw_at_wheel = 0.0      # fused yaw at that wheel pose
        self.still = True
        self.slip = Slip()
        self.driven = 0.0            # m the wheels say, uncorrected: Slip.add_run compares it with SLAM

    def gyro(self, rate, dt):
        if self.still and abs(rate - self.bias) <= self.turned:
            # nothing moves: whatever the gyro says is its bias, and the heading stays put. A faster
            # turn with the wheels still is somebody turning the robot by hand: that one counts
            self.bias += self.bias_gain * (rate - self.bias)
            self.bias = max(-self.max_bias, min(self.max_bias, self.bias))
            return
        self.yaw = wrap(self.yaw + (rate - self.bias) * dt)

    def wheels(self, pose, still, gyro_ok=True):
        """pose: wheel odometry (x, y, yaw); still: the wheels are not turning; gyro_ok: False when
        the gyro has stopped publishing, then the wheel heading is used instead, times the turn slip
        learnt while it did. Distances are times the distance slip."""
        if self.wheel is not None:
            wheel_turn = wrap(pose[2] - self.wheel[2])
            if gyro_ok:
                self.slip.add_turn(wrap(self.yaw - self.yaw_at_wheel), wheel_turn)
            else:
                self.yaw = wrap(self.yaw + wheel_turn * self.slip.turn)
            forward, left = body_delta(self.wheel, pose)
            self.driven += math.hypot(forward, left)
            forward, left = forward * self.slip.distance, left * self.slip.distance
            mid = self.yaw_at_wheel + wrap(self.yaw - self.yaw_at_wheel) / 2
            c, s = math.cos(mid), math.sin(mid)
            self.x += c * forward - s * left
            self.y += s * forward + c * left
        self.wheel = pose
        self.yaw_at_wheel = self.yaw
        self.still = still

    def nudge(self, dx, dy, dyaw):
        """Move the pose by (dx, dy) in its own frame and turn it by dyaw: a correction (scan against map),
        not a motion of the robot."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += c * dx - s * dy
        self.y += s * dx + c * dy
        self.turn(dyaw)

    def turn(self, by):
        """Correct the heading by `by` rad (walls): not a turn of the robot, so slip learning leaves it out."""
        self.yaw = wrap(self.yaw + by)
        self.yaw_at_wheel = wrap(self.yaw_at_wheel + by)

    def pose(self):
        return self.x, self.y, self.yaw
