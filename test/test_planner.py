import math

import numpy as np
import pytest

from fpv_course.grid_map import GridMap
from fpv_course.path_tools import count_moves
from fpv_course.planner import dijkstra


def make_grid(rows):
    values = {".": 0, "#": 100, "?": -1}
    cells = np.array([[values[c] for c in row] for row in rows], dtype=np.int8)
    return GridMap(cells, 1.0, 0.0, 0.0)


def test_straight_and_diagonal_path():
    grid = make_grid(["....."] * 5)
    path, expanded = dijkstra(grid, (0, 0), (4, 4), 1.0, 5.0)
    assert path == [(i, i) for i in range(5)]
    assert count_moves(path) == (0, 4)
    assert expanded > 0


def test_path_goes_around_wall():
    grid = make_grid([
        ".....",
        ".###.",
        ".....",
    ])
    path, _ = dijkstra(grid, (0, 2), (2, 2), 1.0, 5.0)
    assert path[0] == (0, 2) and path[-1] == (2, 2)
    assert all(grid.cells[cell] == 0 for cell in path)


def test_no_diagonal_through_corner():
    grid = make_grid([
        ".#",
        "..",
    ])
    path, _ = dijkstra(grid, (0, 0), (1, 1), 1.0, 5.0)
    assert path == [(0, 0), (1, 0), (1, 1)]


def test_no_path_through_closed_wall():
    grid = make_grid(["..#..", "..#..", "..#.."])
    assert dijkstra(grid, (0, 0), (0, 4), 1.0, 5.0)[0] == []


def test_safe_distance_closes_narrow_passage():
    grid = make_grid(["##.##" if i == 3 else "....." for i in range(7)])
    assert dijkstra(grid, (0, 2), (6, 2), 1.0, 5.0)[0]
    assert not dijkstra(grid, (0, 2), (6, 2), 1.5, 5.0)[0]


def test_unknown_cells_are_avoided_but_allowed():
    around = make_grid([".....", ".???.", "....."])
    path, _ = dijkstra(around, (1, 0), (1, 4), 1.0, 5.0)
    assert all(around.cells[cell] == 0 for cell in path)

    through = make_grid(["..?.."] * 3)
    assert dijkstra(through, (1, 0), (1, 4), 1.0, 5.0)[0]


def test_drone_can_leave_forbidden_zone():
    grid = make_grid(["#......."])
    path, _ = dijkstra(grid, (0, 1), (0, 7), 3.0, 5.0)
    assert path[0] == (0, 1) and path[-1] == (0, 7)


@pytest.mark.parametrize("goal", [(-1, 0), (0, 10)])
def test_goal_outside_map(goal):
    assert dijkstra(make_grid(["..."]), (0, 0), goal, 1.0, 5.0) == ([], 0)


def test_path_cost_is_optimal():
    grid = make_grid(["......"] * 4)
    path, _ = dijkstra(grid, (0, 0), (3, 5), 1.0, 5.0)
    straight, diagonal = count_moves(path)
    assert math.isclose(straight + diagonal * math.sqrt(2), 2 + 3 * math.sqrt(2))
