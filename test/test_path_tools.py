import math

import numpy as np
import pytest

from fpv_course.path_tools import (
    count_turns,
    distance_to_segment,
    is_blocked,
    path_length,
    smooth,
    velocity_to,
)

LINE = [(float(i), 0.0) for i in range(9)]


@pytest.mark.parametrize("iterations, points", [(0, 9), (1, 5), (2, 3), (-1, 2)])
def test_smoothing_modes(iterations, points):
    result = smooth(LINE, lambda a, b: True, iterations)
    assert len(result) == points
    assert result[0] == LINE[0] and result[-1] == LINE[-1]


def test_smoothing_keeps_path_when_shortcuts_are_blocked():
    assert smooth(LINE, lambda a, b: False, -1) == LINE


def test_length_and_turns():
    path = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (2.0, 3.0)]
    assert path_length(path) == 5.0
    assert count_turns(path) == 1


def test_velocity_is_limited_and_slows_down():
    assert velocity_to((0.0, 0.0), (10.0, 0.0), 0.5, 1.0) == (0.5, 0.0)
    assert math.hypot(*velocity_to((0.0, 0.0), (0.18, 0.24), 0.5, 1.0)) == (
        pytest.approx(0.3)
    )
    assert velocity_to((1.0, 1.0), (1.0, 1.0), 0.5, 1.0) == (0.0, 0.0)


def test_distance_to_segment():
    points = np.array([(1.0, 2.0), (5.0, 0.0)])
    assert list(distance_to_segment(points, (0.0, 0.0), (3.0, 0.0))) == [2.0, 2.0]
    points = np.array([(3.0, 4.0)])
    assert list(distance_to_segment(points, (0.0, 0.0), (0.0, 0.0))) == [5.0]


def test_blocked_path():
    path = [(0.0, 0.0), (5.0, 0.0)]
    assert is_blocked(path, [(3.0, 0.2)], 0.5)
    assert not is_blocked(path, [(3.0, 1.0)], 0.5)
    assert not is_blocked(path, [], 0.5)


def test_path_leading_away_from_near_obstacle_is_not_blocked():
    assert not is_blocked([(0.0, 0.0), (5.0, 0.0)], [(-0.4, 0.0)], 0.5)
