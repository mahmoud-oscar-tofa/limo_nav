import math

from user_tracking.core import Person, UserTrack, bearing_of


def test_largest_first_then_follows_the_user():
    tr = UserTrack()
    user = tr.pick(0.0, [Person(1.2, 0.0, 9000), Person(3.0, 0.4, 2000)])
    assert user.distance == 1.2
    # a passer-by comes closer (bigger box) but the user is where they were: still the user
    user = tr.pick(0.3, [Person(1.3, 0.02, 8000), Person(0.9, -0.5, 15000)])
    assert user.distance == 1.3
    assert tr.distance(0.5) == 1.3
    assert math.isnan(tr.distance(1.5))          # not seen for more than 1 s


def test_bearing_left_positive():
    assert bearing_of(100, 500.0, 320.0) > 0
    assert bearing_of(500, 500.0, 320.0) < 0
