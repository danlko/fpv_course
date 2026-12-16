import math

import numpy as np

from fpv_course.grid_map import GridMap


def make_grid(size=20):
    return GridMap(np.zeros((size, size), dtype=np.int8), 0.1, -1.0, -1.0)


def test_world_to_cell_and_back():
    grid = make_grid()
    assert grid.to_cell(-1.0, -1.0) == (0, 0)
    assert grid.to_cell(0.05, -0.95) == (0, 10)
    assert np.allclose(grid.to_world(0, 10), (0.05, -0.95))


def test_coordinates_below_origin_are_outside():
    grid = make_grid()
    assert not grid.contains(*grid.to_cell(-1.01, 0.0))
    assert not grid.contains(*grid.to_cell(1.01, 0.0))


def test_empty_map_has_infinite_clearance():
    assert math.isinf(make_grid().clearance.min())


def test_lidar_point_becomes_obstacle():
    grid = make_grid()
    grid.add_obstacles([(0.05, 0.05), (100.0, 100.0)])
    assert grid.cells[10, 10] == 100
    assert np.count_nonzero(grid.cells) == 1
    assert math.isclose(grid.clearance[10, 13], 0.3)


def test_segment_respects_safe_distance():
    grid = make_grid()
    grid.add_obstacles([(0.05, 0.05)])
    assert grid.segment_is_free((-0.9, -0.5), (0.9, -0.5), 0.5)
    assert not grid.segment_is_free((-0.9, -0.5), (0.9, -0.5), 0.7)
    assert not grid.segment_is_free((-0.9, 0.05), (0.9, 0.05), 0.0 + 0.1)


def test_segment_through_unknown_or_outside_is_not_free():
    grid = make_grid()
    grid.cells[10, 10] = -1
    assert not grid.segment_is_free((-0.9, 0.05), (0.9, 0.05), 0.1)
    assert not grid.segment_is_free((0.0, -0.5), (5.0, -0.5), 0.1)


def test_map_grows_to_include_point():
    grid = make_grid()
    grid.cells[0, 0] = 100
    grid.include(-3.0, 4.0)
    assert grid.contains(*grid.to_cell(-3.0, 4.0))
    assert grid.cells[grid.to_cell(-3.0, 4.0)] == -1
    assert grid.cells[grid.to_cell(-0.95, -0.95)] == 100
