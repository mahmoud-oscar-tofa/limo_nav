import math

from limo_mapping.fusion import GyroCheck, GyroOdom, offset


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


def test_a_gyro_that_disagrees_with_the_wheels_is_not_believed():
    for gyro_per_wheel, believed in ((0.8, True), (-0.8, False), (57.3 * 0.8, False), (0.05, False)):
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
