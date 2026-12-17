import math

from limo_mapping.trail import Trail


def drive(trail, points, step=0.05):
    """Drive from point to point in small steps."""
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        n = max(1, int(math.dist((x0, y0), (x1, y1)) / step))
        yaw = math.atan2(y1 - y0, x1 - x0)
        for k in range(n + 1):
            trail.add((x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n, yaw))


def test_a_straight_track_has_no_junction_and_backs_up_a_metre():
    t = Trail()
    drive(t, [(0, 0), (3, 0)])
    assert t.junctions() == []
    i = t.back_to(1)
    assert abs(t.along[-1] - t.along[i] - 1.0) < 0.1
    assert t.route(i)[0] == t.points[-1] and t.route(i)[-1] == t.points[i]


def test_it_backs_to_where_the_track_crossed_itself():
    t = Trail()
    drive(t, [(0, 0), (2, 0), (2, 2), (1, 2), (1, -1.5)])        # crosses its first leg at (1, 0)
    i = t.back_to(1)
    assert math.dist(t.points[i][:2], (1.0, 0.0)) < 0.3
    t.cut(i)
    assert t.points[-1] == t.points[i]


def test_a_jump_of_the_map_starts_the_track_over():
    t = Trail()
    drive(t, [(0, 0), (2, 0)])
    t.add((5.0, 5.0, 0.0))
    assert len(t.points) == 1 and t.back_to(1) is None
