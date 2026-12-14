import math

import numpy as np

from limo_safety.stall_core import StallCheck, best_icp, icp, observable


def scan(walls, pose, n=263, fov=math.radians(220)):
    """Points (robot frame) where beams from pose hit the wall segments [(x1, y1, x2, y2)]."""
    x, y, yaw = pose
    pts = []
    for i in range(n):
        a = yaw - fov / 2 + i * fov / (n - 1)
        dx, dy = math.cos(a), math.sin(a)
        best = None
        for x1, y1, x2, y2 in walls:
            ex, ey = x2 - x1, y2 - y1
            den = dx * ey - dy * ex
            if abs(den) < 1e-9:
                continue
            t = ((x1 - x) * ey - (y1 - y) * ex) / den
            u = ((x1 - x) * dy - (y1 - y) * dx) / den
            if t > 0.05 and 0 <= u <= 1 and (best is None or t < best):
                best = t
        if best is not None and best < 8.0 and i % 8:          # every 8th beam: no return
            r = best - 0.0
            pts.append((r * math.cos(a - yaw), r * math.sin(a - yaw)))
    return np.array(pts)


ROOM = [(0, 0, 6, 0), (6, 0, 6, 4), (6, 4, 0, 4), (0, 4, 0, 0), (2, 1.5, 2.5, 1.5), (2.5, 1.5, 2.5, 2.2)]
CORRIDOR = [(-10, 0, 20, 0), (-10, 1.5, 20, 1.5)]


def test_icp_measures_motion():
    ref = scan(ROOM, (1.0, 2.5, 0.2))
    cur = scan(ROOM, (1.25, 2.55, 0.35))
    (dx, dy, da), res = icp(ref, cur)
    c, s = math.cos(-0.2), math.sin(-0.2)       # the true motion, in the first pose's frame
    tx, ty = c * 0.25 - s * 0.05, s * 0.25 + c * 0.05
    assert abs(dx - tx) < 0.02 and abs(dy - ty) < 0.02 and abs(da - 0.15) < 0.01
    assert res < 0.02


def test_stall_judged_only_when_visible():
    check = StallCheck()
    ref = scan(ROOM, (1.0, 2.5, 0.0))
    cur = scan(ROOM, (1.01, 2.5, 0.0))           # commanded 0.3 m, moved 1 cm
    motion, _ = icp(ref, cur)
    seen = observable(ref, cur, motion, (0.1, 0.0, 0.0))
    assert seen
    assert check.judge(0.3, 0.0, math.hypot(motion[0], motion[1]), abs(motion[2]), seen, True)
    assert not check.judge(0.3, 0.0, 0.25, 0.0, True, True)       # it did move


def test_corridor_forward_cannot_be_judged():
    ref = scan(CORRIDOR, (0.0, 0.75, 0.0))
    cur = scan(CORRIDOR, (0.3, 0.75, 0.0))       # moved, but the scan looks the same
    motion, _ = icp(ref, cur)
    assert not observable(ref, cur, motion, (0.1, 0.0, 0.0))
    assert not StallCheck().judge(0.3, 0.0, 0.0, 0.0, False, True)


def test_large_turn_found_from_the_commanded_motion():
    """1 rad on the spot in one window: from a zero guess ICP misses it, from the command it does not."""
    ref = scan(ROOM, (1.5, 2.0, 0.0))
    cur = scan(ROOM, (1.5, 2.0, 1.0))
    (_, _, da), _ = best_icp(ref, cur, [(0.0, 0.0, 0.0), (0.0, 0.0, 1.0)])
    assert abs(da - 1.0) < 0.05
    (_, _, still), _ = best_icp(ref, ref, [(0.0, 0.0, 0.0), (0.0, 0.0, 1.0)])   # a stall stays a stall
    assert abs(still) < 0.02
