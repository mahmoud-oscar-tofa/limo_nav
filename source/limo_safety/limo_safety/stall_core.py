"""Does the robot move as commanded? Scan-to-scan matching (pure numpy, no ROS).

icp() finds how the robot moved between two scans (points in the robot frame). observable() says
whether a scan pair can show a given motion at all: in a long bare corridor a move along it changes
nothing in the scan, and such a case is never judged a stall.
"""
import math

import numpy as np


def _nn(src, dst):
    """Index of the nearest dst point for every src point, and the distances."""
    d2 = ((src[:, None, :] - dst[None, :, :]) ** 2).sum(-1)
    j = d2.argmin(axis=1)
    return j, np.sqrt(d2[np.arange(len(src)), j])


def apply(points, motion):
    """Points seen after the robot moved by motion (dx, dy, dyaw), expressed in the earlier frame."""
    dx, dy, a = motion
    c, s = math.cos(a), math.sin(a)
    return np.stack([dx + c * points[:, 0] - s * points[:, 1], dy + s * points[:, 0] + c * points[:, 1]], 1)


def icp(ref, cur, guess=(0.0, 0.0, 0.0), iters=20, max_pair=0.3):
    """Motion (dx, dy, dyaw) of the robot from the ref scan to the cur scan; and the mean residual."""
    x = np.array(guess, float)
    for _ in range(iters):
        moved = apply(cur, x)
        j, d = _nn(moved, ref)
        ok = d < max_pair
        if ok.sum() < 10:
            break
        a, b = moved[ok], ref[j[ok]]
        ca, cb = a.mean(0), b.mean(0)
        h = (a - ca).T @ (b - cb)
        dyaw = math.atan2(h[0, 1] - h[1, 0], h[0, 0] + h[1, 1])
        c, s = math.cos(dyaw), math.sin(dyaw)
        t = cb - np.array([c * ca[0] - s * ca[1], s * ca[0] + c * ca[1]])
        # compose: new = R(dyaw) * old + t
        nx = c * x[0] - s * x[1] + t[0]
        ny = s * x[0] + c * x[1] + t[1]
        step = abs(nx - x[0]) + abs(ny - x[1]) + abs(dyaw)
        x = np.array([nx, ny, x[2] + dyaw])
        if step < 1e-4:
            break
    _, d = _nn(apply(cur, x), ref)
    return tuple(float(v) for v in x), float(np.median(np.minimum(d, max_pair)))


def best_icp(ref, cur, guesses):
    """icp() from each guess; the motion that fits best (lowest residual). From a zero guess ICP
    cannot find a large turn (1 rad in a 1.5 s window): nearest neighbours pair the wrong points and
    it settles near no turn at all, which would look like a stall. Starting also from the commanded
    motion finds the turn when it happened, and a stall still fits the zero guess best."""
    results = [icp(ref, cur, g) for g in guesses]
    return min(results, key=lambda r: r[1])


def residual(ref, cur, motion, max_pair=0.3):
    _, d = _nn(apply(cur, motion), ref)
    return float(np.median(np.minimum(d, max_pair)))


def observable(ref, cur, motion, along, min_share=0.15):
    """Would the scans look different had the robot moved by `along` (dx, dy, dyaw) more? At least
    `min_share` of the points must then land at least half that shift further from the other scan
    (walls across the motion). In a bare corridor every point lies on a wall along the motion and a
    forward move shows nowhere: not observable."""
    test = (motion[0] + along[0], motion[1] + along[1], motion[2] + along[2])
    _, d0 = _nn(apply(cur, motion), ref)
    _, d1 = _nn(apply(cur, test), ref)
    shift = max(math.hypot(along[0], along[1]), abs(along[2]) * 1.0)    # 1 rad ~ 1 m at 1 m range
    return float(np.mean(d1 - d0 >= 0.5 * shift)) >= min_share


class StallCheck:
    """Commanded motion against measured motion over a window.

    feed(t, v, w): the command now (m/s, rad/s). judge(expected, measured, observable) with the
    distance / angle commanded over the window and the motion the scans show."""

    def __init__(self, min_dist=0.08, min_turn=0.25, ratio=0.25):
        self.min_dist, self.min_turn, self.ratio = min_dist, min_turn, ratio

    def judge(self, expected_dist, expected_turn, measured_dist, measured_turn, seen_dist, seen_turn):
        """True when the robot was told to move clearly and the scans show it barely did.
        seen_*: whether the scans could show that kind of motion at all."""
        judged = False
        for exp, meas, seen, minimum in ((expected_dist, measured_dist, seen_dist, self.min_dist),
                                         (expected_turn, measured_turn, seen_turn, self.min_turn)):
            if exp >= minimum and seen:
                judged = True
                if meas >= self.ratio * exp:
                    return False
        return judged
