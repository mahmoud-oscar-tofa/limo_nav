import math
from types import SimpleNamespace

from mission_control.logic import cost_at, handover_pose, keep_up_wait, nearest_of_class, ray_free

NAN = float('nan')


def grid(size=100, res=0.1, origin=(-5.0, -5.0), walls=()):
    """size x size costmap, free except cells in walls (list of (x, y) map points)."""
    data = [0] * (size * size)
    m = SimpleNamespace(resolution=res, size_x=size, size_y=size,
                        origin=SimpleNamespace(position=SimpleNamespace(x=origin[0], y=origin[1])))
    cm = SimpleNamespace(metadata=m, data=data)
    for x, y in walls:
        i, j = int((x - origin[0]) / res), int((y - origin[1]) / res)
        data[j * size + i] = 254
    return cm


def test_keep_up_hysteresis():
    assert not keep_up_wait(1.2, waiting=False)       # 1.2 m: keep going
    assert keep_up_wait(1.6, waiting=False)           # > 1.5 m: stop
    assert keep_up_wait(NAN, waiting=False)           # not seen: stop
    assert keep_up_wait(1.2, waiting=True)            # waiting: 1.2 m is not close enough
    assert not keep_up_wait(0.9, waiting=True)        # <= 1.0 m: resume
    assert keep_up_wait(None, waiting=True)


def test_cost_outside_map_is_unknown():
    assert cost_at(grid(), 100.0, 0.0) == 255


def test_handover_straight_when_free():
    x, y, yaw = handover_pose((0.0, 0.0), (3.0, 0.0), grid())
    assert math.isclose(x, 1.5) and abs(y) < 1e-9
    assert math.isclose(abs(yaw), math.pi)           # facing the object (towards -x)


def test_handover_swings_round_a_wall():
    wall = [(1.0, y / 20) for y in range(-20, 21)]   # wall between object and robot side
    cm = grid(walls=wall)
    x, y, _ = handover_pose((0.0, 0.0), (3.0, 0.0), cm)
    assert ray_free(cm, (x, y), (0.0, 0.0))
    assert math.isclose(math.hypot(x, y), 1.5)
    assert x < 1.0                                   # not behind the wall


def test_nearest_of_class():
    objs = [('chair', 5.0, 0.0), ('bottle', 9.0, 9.0), ('chair', 1.0, 1.0)]
    assert nearest_of_class(objs, 'chair', (0.0, 0.0)) == (1.0, 1.0)
    assert nearest_of_class(objs, 'cup', (0.0, 0.0)) is None


def test_known_objects_nearest_first_without_the_ones_checked_in_vain():
    from mission_control.logic import known_of_class
    objects = [('chair', 5.0, 0.0), ('cup', 1.0, 0.0), ('chair', 1.0, 0.0), ('chair', 3.0, 0.0)]
    assert known_of_class(objects, 'chair', (0.0, 0.0)) == [(1.0, 0.0), (3.0, 0.0), (5.0, 0.0)]
    assert known_of_class(objects, 'chair', (0.0, 0.0), rejected=[(1.2, 0.1)]) == [(3.0, 0.0), (5.0, 0.0)]
    assert known_of_class(objects, 'sofa', (0.0, 0.0)) == []
