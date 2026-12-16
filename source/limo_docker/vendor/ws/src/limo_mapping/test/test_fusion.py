import math

import numpy as np

from limo_mapping.fusion import GyroCheck, GyroOdom, Slip, WallHeading, offset, wall_direction


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]


def test_turn_uses_the_gyro_not_the_wheels():
    est = GyroOdom()
    est.wheels((0.0, 0.0, 0.0), still=False)
    # the wheels claim 90 degrees, the gyro measures 72 (skid-steer slip)
    for i in range(1, 101):
        est.gyro(math.radians(72), 0.01)
        est.wheels((0.0, 0.0, math.radians(0.9 * i)), still=False)
    assert abs(math.degrees(est.yaw) - 72) < 0.1


def test_distance_from_wheels_along_gyro_heading():
    est = GyroOdom()
    est.yaw = math.pi / 2           # really facing +y, the wheels think +x
    est.yaw_at_wheel = est.yaw
    est.wheels((0.0, 0.0, 0.0), still=False)
    est.wheels((1.0, 0.0, 0.0), still=False)
    x, y, _ = est.pose()
    assert abs(x) < 1e-9 and abs(y - 1.0) < 1e-9


def test_bias_learned_while_still_and_removed():
    est = GyroOdom()
    est.wheels((0.0, 0.0, 0.0), still=True)
    for _ in range(1000):
        est.gyro(0.01, 0.01)        # standing still, gyro says 0.01 rad/s
    assert est.yaw == 0.0 and abs(est.bias - 0.01) < 1e-4
    est.wheels((0.0, 0.0, 0.0), still=False)
    for _ in range(100):
        est.gyro(0.01, 0.01)        # driving straight: only the bias, so no turn
    assert abs(est.yaw) < 1e-4


def test_turned_by_hand_while_the_wheels_stand_still():
    est = GyroOdom()
    est.wheels((0.0, 0.0, 0.0), still=True)
    for _ in range(100):
        est.gyro(0.8, 0.01)
    assert abs(est.yaw - 0.8) < 1e-6 and est.bias == 0.0


def test_the_turn_slip_is_learnt_from_the_gyro_and_used_without_it():
    est = GyroOdom()
    est.wheels((0.0, 0.0, 0.0), still=False)
    for i in range(1, 2001):                    # turning: the wheels claim 0.9 rad/s, the gyro 0.63
        est.gyro(0.63, 0.01)
        est.wheels((0.0, 0.0, 0.009 * i), still=False)
    assert est.slip.turns >= 5 and abs(est.slip.turn - 0.7) < 0.03
    yaw = est.yaw
    est.wheels((0.0, 0.0, 0.009 * 2000 + 1.0), still=False, gyro_ok=False)      # no gyro: 1 rad by the wheels
    assert abs(math.remainder(est.yaw - yaw - est.slip.turn, 2 * math.pi)) < 1e-9


def test_the_distance_slip_is_learnt_from_slam_and_used():
    s = Slip()
    assert not s.add_run(0.5, 0.6)              # too short to tell
    assert not s.add_run(3.0, 1.0)              # carried, or SLAM jumped: left out
    assert not s.add_run(0.3, 1.0)              # the wheels spun against a wall: left out
    for _ in range(30):
        s.add_run(0.9, 1.0)
    assert abs(s.distance - 0.9) < 0.01
    est = GyroOdom()
    est.slip = s
    est.wheels((0.0, 0.0, 0.0), still=False)
    est.wheels((1.0, 0.0, 0.0), still=False)
    assert abs(est.x - s.distance) < 1e-9 and est.driven == 1.0


def room_scan(turned):
    """The points of a 4 x 3 m room seen from its middle by a robot turned by `turned` (rad), robot frame."""
    pts = []
    for a in np.linspace(-1.9, 1.9, 380):
        world = a + turned
        c, s = math.cos(world), math.sin(world)
        r = min(2.0 / abs(c) if abs(c) > 1e-6 else 1e9, 1.5 / abs(s) if abs(s) > 1e-6 else 1e9)
        pts.append((r * math.cos(a), r * math.sin(a)))
    return pts


def test_a_nudge_moves_the_pose_in_its_own_frame():
    est = GyroOdom()
    est.yaw = est.yaw_at_wheel = math.pi / 2                     # facing +y
    est.nudge(0.1, 0.0, 0.02)                                     # 10 cm ahead, a little to the left
    assert abs(est.x) < 1e-9 and abs(est.y - 0.1) < 1e-9 and abs(est.yaw - (math.pi / 2 + 0.02)) < 1e-9
    assert est.yaw_at_wheel == est.yaw                            # not a turn for the slip learning


def test_the_walls_give_the_heading_modulo_90_degrees():
    for turned in (0.0, 0.3, -0.6, 1.2):
        seen, strength = wall_direction(room_scan(turned))
        assert strength > 0.8
        assert abs(math.remainder(seen + turned, math.pi / 2)) < math.radians(1)     # the walls lie at 0 / 90


def test_drift_is_taken_back_by_the_walls():
    w = WallHeading()
    for _ in range(w.learn):                                     # the robot's heading is right: learn the room
        assert w.correct(0.4, *wall_direction(room_scan(0.4))) == 0.0
    drift = math.radians(5)                                      # then the heading drifts 5 degrees
    fix = w.correct(0.4 + drift, *wall_direction(room_scan(0.4)))
    assert fix < 0 and abs(fix + w.gain * drift) < math.radians(0.5)
    assert w.correct(0.4 + math.radians(30), *wall_direction(room_scan(0.4))) == 0.0     # no drift: left alone
    assert w.correct(0.4, 0.0, 0.1) == 0.0                       # clutter, no clear walls


def test_a_gyro_that_disagrees_with_the_wheels_is_not_believed():
    # 0.05: turning on the spot, the wheels scrub and the robot hardly turns; the gyro is right then.
    # -0.05: stuck, the wheels turn and the robot does not; the gyro reads noise around 0 and is right too.
    # 0.0 exactly: a dead gyro
    for gyro_per_wheel, believed in ((0.8, True), (0.05, True), (-0.05, True), (-0.8, False), (57.3 * 0.8, False),
                                     (0.0, False)):
        check = GyroCheck()
        assert check.believable()                   # nothing to compare yet
        for _ in range(40):
            check.add(gyro_per_wheel * 0.6, 0.6)    # turning at 0.6 rad/s by the wheels
            check.add(5.0, 0.0)                     # driving straight says nothing
        assert check.believable() is believed


def test_falls_back_to_wheel_heading_without_gyro():
    est = GyroOdom()
    est.wheels((0.0, 0.0, 0.0), still=False)
    est.wheels((0.0, 0.0, 0.5), still=False, gyro_ok=False)
    assert abs(est.yaw - 0.5) < 1e-9


def test_offset_composed_with_wheel_pose_gives_fused_pose():
    fused, wheel = (1.0, 2.0, 0.3), (-0.5, 0.7, 1.2)
    x, y, yaw = compose(offset(fused, wheel), wheel)
    assert abs(x - 1.0) < 1e-9 and abs(y - 2.0) < 1e-9 and abs(yaw - 0.3) < 1e-9
