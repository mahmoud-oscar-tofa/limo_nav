import math

import numpy as np

from limo_mapping.frontier import Grid
from limo_mapping.scout import Scout
from test_frontier import RES, centre, grid_of, room


def test_an_opening_comes_before_looking_around():
    cells, m, rw, rh = room()
    cells[m + rh // 2 - 8:m + rh // 2 + 8, m + rw - 1] = 0      # a door in the right wall
    x, y = centre(m, rw, rh)
    goal = Scout().next(grid_of(cells), (x, y, math.pi))
    assert goal.kind == 'frontier' and goal.cx > x + 1.5


def test_a_frontier_it_stood_in_front_of_is_not_chosen_again():
    cells, m, rw, rh = room()
    cells[m + rh // 2 - 8:m + rh // 2 + 8, m + rw - 1] = 0
    grid, pose = grid_of(cells), (*centre(m, rw, rh), 0.0)
    s = Scout(views=False)
    s.reached(s.next(grid, pose))
    assert s.next(grid, pose) is None                           # glass, say: it stays unknown
    s = Scout(views=False)
    s.failed(s.next(grid, pose))
    assert s.next(grid, pose) is None


def test_a_mapped_room_is_looked_at_once():
    cells, m, rw, rh = room()
    grid = grid_of(cells)
    pose = (*centre(m, rw, rh), 0.0)
    s = Scout()
    spots = []
    for _ in range(40):
        s.look(grid, pose)
        goal = s.next(grid, pose)
        if goal is None:
            break
        assert goal.kind == 'view'
        s.reached(goal)
        spots.append((goal.x, goal.y))
        pose = (goal.x, goal.y, goal.yaw)
    assert goal is None                                         # it ends by itself
    assert s.seen_share(grid) > 0.7
    assert all(sum(math.dist(a, b) < 0.4 for b in spots) <= s.max_visits for a in spots)


def test_a_view_goal_has_nothing_left_once_it_was_looked_at():
    cells, m, rw, rh = room()
    grid, s = grid_of(cells), Scout()
    goal = s.next(grid, (*centre(m, rw, rh), 0.0))
    assert goal.kind == 'view' and abs(s.left(grid, goal) - goal.gain) < 0.1 * goal.gain
    s.look(grid, (goal.x, goal.y, goal.yaw))
    assert s.left(grid, goal) < 0.4 * goal.gain


def test_what_was_seen_moves_along_when_the_map_grows():
    cells, m, rw, rh = room()
    s, x, y = Scout(), *centre(m, rw, rh)
    s.look(grid_of(cells), (x, y, 0.0))
    seen = int(s.seen.sum())
    bigger = np.pad(cells, 10, constant_values=-1)
    h, w = bigger.shape
    grid = Grid(RES, -10 * RES, -10 * RES, w, h, bigger.ravel())
    s._fit(grid)
    r, c = grid.cell(x + 1.0, y)
    assert int(s.seen.sum()) == seen and s.seen[r, c]


def test_more_room_through_an_opening_than_towards_a_wall():
    cells, m, rw, rh = room()
    cells[m + rh // 2 - 8:m + rh // 2 + 8, m + rw - 1] = 0      # a door in the right wall
    grid, (x, y) = grid_of(cells), centre(m, rw, rh)
    s = Scout()
    assert s.openness(grid, x, y, 0.0) > s.openness(grid, x, y, math.pi)


def test_keep_to_open_space_leaves_a_tight_channel_for_later():
    cells, m, rw, rh = room()
    yc, right = m + rh // 2, m + rw - 1
    cells[yc - 4:yc + 4, right] = 0                             # a door on the right, close by ...
    cells[yc - 5, right - 16:right] = cells[yc + 4, right - 16:right] = 100     # ... at the end of a 40 cm channel
    cells[m + rh - 1, m + rw // 2 - 4:m + rw // 2 + 4] = 0       # the same door at the top, in the open
    pose = ((right - 24) * RES, (yc + 0.5) * RES, 0.0)           # facing the channel
    s = Scout(views=False)
    s.apply({'open': False, 'big': False})                      # nearest first: the channel
    assert s.next(grid_of(cells), pose).cx > pose[0] + 0.5
    s.apply({'wide': True})                                     # along pathways: the open door
    assert s.next(grid_of(cells), pose).cy > pose[1] + 1.0


def test_go_straight_makes_a_turn_cost_more():
    s = Scout()
    bend = s.cost((0.0, 0.0, 0.0), 0.0, 2.0, 2.0)               # 90 degrees to the left
    s.apply({'straight': True})
    assert s.cost((0.0, 0.0, 0.0), 0.0, 2.0, 2.0) - bend > 2.0
    assert s.cost((0.0, 0.0, 0.0), 2.0, 0.0, 2.0) == 2.0        # straight ahead: no extra
