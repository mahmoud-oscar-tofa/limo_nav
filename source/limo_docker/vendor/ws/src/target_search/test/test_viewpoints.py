"""viewpoints.next_view on small synthetic costmaps (0.1 m cells)."""
import numpy as np

from target_search.viewpoints import UNKNOWN, Grid, next_view


def corridor(known=3.0, length=6.0):
    """A 3 m wide room: known and free up to x = known, not seen yet (unknown) beyond."""
    cost = np.full((30, int(length * 10)), 254, dtype=np.uint8)
    cost[2:28, 2:int(known * 10)] = 0
    cost[2:28, int(known * 10):-2] = UNKNOWN
    return Grid(cost, 0.1, 0.0, 0.0)


def test_goes_towards_the_unseen_side():
    view = next_view(corridor(), (1.5, 1.5, 0.0), [])
    assert view is not None
    x, y, _ = view
    assert x > 1.5                        # towards the unknown half
    assert corridor().fits(x, y)          # on a known free spot, not into the unknown


def test_nothing_new_when_all_is_seen():
    cost = np.full((30, 30), 254, dtype=np.uint8)
    cost[2:28, 2:28] = 0                  # a small closed room, all known
    grid = Grid(cost, 0.1, 0.0, 0.0)
    assert next_view(grid, (1.5, 1.5, 0.0), []) is None


def test_keeps_away_from_visited_spots():
    grid = corridor(known=5.0, length=10.0)
    view = next_view(grid, (1.5, 1.5, 0.0), [(2.3, 1.5)])
    assert view is not None
    assert min(np.hypot(view[0] - vx, view[1] - vy) for vx, vy in [(2.3, 1.5), (1.5, 1.5)]) >= 0.5
