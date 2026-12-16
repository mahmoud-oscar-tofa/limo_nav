"""Odometry with the distance from the wheels and the heading from the gyro (no ROS, for testing).

A skid-steer robot such as the LIMO in four-wheel differential mode slips sideways when it turns:
the wheels say 90 degrees, the robot really turned about 70. Wheel odometry is good at distance, so
only its heading is replaced by the integrated gyro.
"""
import math
from collections import deque
from statistics import median


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def body_delta(prev, cur):
    """Motion from wheel pose prev to cur (x, y, yaw), in the robot frame of prev: (forward, left)."""
    dx, dy = cur[0] - prev[0], cur[1] - prev[1]
    c, s = math.cos(prev[2]), math.sin(prev[2])
    return c * dx + s * dy, -s * dx + c * dy


class GyroCheck:
    """Does the gyro measure turns the way the wheels do? It does when gyro rate / wheel rate is about
    0.5 to 1.1 while turning (the wheels slip, so the gyro says less). A driver that reports degrees per
    second (57 times too much) or the other sign would turn the map against the LiDAR on every turn:
    then the wheel heading is better, until the gyro agrees again."""

    def __init__(self, min_turn=0.3, samples=30, low=0.3, high=1.6):
        self.min_turn, self.low, self.high = min_turn, low, high
        self.ratios = deque(maxlen=samples)

    def add(self, gyro, wheel):
        """Rates (rad/s) at about the same time."""
        if abs(wheel) >= self.min_turn:
            self.ratios.append(gyro / wheel)

    def ratio(self):
        return median(self.ratios) if len(self.ratios) >= self.ratios.maxlen // 2 else None

    def believable(self):
        r = self.ratio()
        return r is None or self.low <= r <= self.high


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
        the gyro has stopped publishing, then the wheel heading is used instead."""
        if self.wheel is not None:
            if not gyro_ok:
                self.yaw = wrap(self.yaw + wrap(pose[2] - self.wheel[2]))
            forward, left = body_delta(self.wheel, pose)
            mid = self.yaw_at_wheel + wrap(self.yaw - self.yaw_at_wheel) / 2
            c, s = math.cos(mid), math.sin(mid)
            self.x += c * forward - s * left
            self.y += s * forward + c * left
        self.wheel = pose
        self.yaw_at_wheel = self.yaw
        self.still = still

    def pose(self):
        return self.x, self.y, self.yaw
