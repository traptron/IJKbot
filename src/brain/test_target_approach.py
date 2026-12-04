"""Approach geometry rejects paths through a figure and unknown stopping areas."""
from types import SimpleNamespace as NS
import math

from brain.target_approach import approach_candidates, free_footprint, path_clear_of_target


def pose(x, y):
    return NS(pose=NS(position=NS(x=x, y=y)))


def test_path_cannot_cross_target_between_waypoints():
    assert not path_clear_of_target([pose(-1, 0), pose(1, 0)], (0, 0, 0))
    assert path_clear_of_target([pose(-1, .5), pose(1, .5)], (0, 0, 0))
    assert not path_clear_of_target([pose(.1, 0)], (0, 0, 0))
    assert not path_clear_of_target([], (0, 0, 0))


def test_candidates_face_figure_and_keep_requested_distance():
    points = approach_candidates((2., 2., .1), dict(x=1., y=2.), .5)
    assert len(points) == 8
    assert points[0]['x'] == 1.5
    for p in points:
        assert math.isclose(math.hypot(p['x']-2, p['y']-2), .5)
        assert math.isclose(math.sin(p['yaw']), (2-p['y'])/.5, abs_tol=1e-8)


def test_unknown_or_occupied_under_footprint_rejects_goal():
    grid = NS(info=NS(resolution=.1, width=20, height=20,
        origin=NS(position=NS(x=0., y=0.), orientation=NS(x=0., y=0., z=0., w=1.))), data=[0]*400)
    assert free_footprint(grid, 1., 1.)
    grid.data[10*20+10] = -1
    assert not free_footprint(grid, 1., 1.)
    grid.data[10*20+10] = 100
    assert not free_footprint(grid, 1., 1.)
    assert not free_footprint(grid, .1, .1)
