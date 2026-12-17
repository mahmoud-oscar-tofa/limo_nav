import math

from mission_control.approach import approach_poses, front_clearance, front_gap, gap_needed, spread
from test_logic import grid


def test_closest_safe_pose_faces_the_object():
    cm = grid(walls=[(x / 10, 1.0) for x in range(-30, 30)])     # a wall 1 m north of the object
    obj = {'x': 0.0, 'y': 0.0, 'size': 0.4, 'z': 0.4}
    poses = approach_poses(cm, obj)
    gap, x, y, yaw = poses[0]
    assert gap == 0.25
    assert math.isclose(front_gap((x, y, yaw), obj), 0.25, abs_tol=1e-6)
    assert all(abs(py - 1.05) > 0.1 for _, _, py, _ in poses)   # none on the wall cells


def test_low_objects_keep_more_distance():
    assert gap_needed({'x': 0, 'y': 0, 'z': 0.03}) == 0.45
    assert gap_needed({'x': 0, 'y': 0, 'z': 0.3}) == 0.25
    assert gap_needed({'x': 0, 'y': 0}) == 0.25


def test_spread_skips_poses_next_to_failed_ones():
    poses = [(0.25, 1.0, 0.0, 0.0), (0.25, 0.95, 0.1, 0.0), (0.25, -1.0, 0.0, 0.0), (0.3, 0.0, 1.0, 0.0)]
    got = spread(poses, (2.0, 0.0), count=4)
    assert [p[1:3] for p in got] == [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0)]
    again = spread(poses, (2.0, 0.0), tried=[poses[0]], count=1)
    assert again[0][1:3] == (-1.0, 0.0)


def test_padding_keeps_the_goal_away_from_walls():
    cm = grid(walls=[(x / 10, 1.0) for x in range(-30, 30)])
    obj = {'x': 0.0, 'y': 0.0, 'size': 0.4}
    tight, roomy = approach_poses(cm, obj), approach_poses(cm, obj, padding=0.2)
    assert 0 < len(roomy) < len(tight)
    assert max(y for _, _, y, _ in roomy if y < 1.0) < max(y for _, _, y, _ in tight if y < 1.0)


def test_front_clearance_only_counts_the_lane_ahead():
    inc = math.radians(1)
    ranges = [math.inf] * 181                          # -90 .. +90 degrees
    ranges[90] = 0.30                                  # straight ahead: 0.105 + 0.30 - 0.161
    ranges[0] = 0.10                                   # right beside the robot: not in its way
    gap = front_clearance(ranges, -math.pi / 2, inc)
    assert abs(gap - 0.244) < 1e-3
    assert front_clearance([math.inf] * 181, -math.pi / 2, inc) == math.inf
