import math

from demo_recording.approaches import approaches, facing, off_by, straight_enough


def test_every_pass_comes_from_another_angle():
    plan = approaches((1.0, 1.0), (3.0, 1.0), angles=8, rounds=3, distance=2.0)
    assert len(plan) == 24 and [a.number for a in plan] == list(range(1, 25))
    assert abs(plan[0].angle) < 1e-9                    # the robot's own side first
    turns = sorted(a.angle % (2 * math.pi) for a in plan)
    assert all(abs(b - a - math.radians(15)) < 1e-6 for a, b in zip(turns, turns[1:]))
    assert [plan[i].distance for i in (0, 8, 16)] == [2.0, 1.5, 2.5]


def test_it_starts_facing_the_point():
    for angle in (0.0, 1.0, 3.0, -2.0):
        d, past = off_by((1.0, -2.0), facing((1.0, -2.0), angle, 1.5))
        assert abs(d - 1.5) < 1e-9 and past < 1e-9


def test_a_way_around_something_is_no_approach():
    start, end = (0.0, 0.0, 0.0), (2.0, 0.0, 0.0)
    assert straight_enough([(0.0, 0.0), (1.0, 0.2), (2.0, 0.0)], start, end)
    assert not straight_enough([(0.0, 0.0), (1.0, 2.0), (2.0, 0.0)], start, end)
    assert not straight_enough([], start, end)
