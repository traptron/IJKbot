"""Route and costmap regressions independent of ROS and robot hardware."""

import math
from types import SimpleNamespace as NS

import pytest

from brain.route_planner import (
    GridPlanner, costmap_blocked_cells, order_inspection_cells, shortest_path,
)


def test_detour_is_shortest_and_never_cuts_corners():
    path = shortest_path((0, 0), (2, 0), {(1, 0)})
    assert len(path) - 1 == 4
    assert path[0] == (0, 0) and path[-1] == (2, 0)
    assert (1, 0) not in path
    assert all(abs(a[0]-b[0]) + abs(a[1]-b[1]) == 1
               for a, b in zip(path, path[1:]))


def test_invalid_blocked_and_disconnected_cells_fail_closed():
    wall = {(1, y) for y in range(5)}
    assert shortest_path((0, 0), (2, 0), wall) == []
    assert shortest_path((0, 0), (0, 0), {(0, 0)}) == []
    assert shortest_path((-1, 0), (0, 0), set()) == []
    assert shortest_path((0, 0), (5, 0), set()) == []
    assert shortest_path((0, 0), (0, 0), set()) == [(0, 0)]


def test_order_uses_path_distance_instead_of_euclidean_proximity():
    # The adjacent cell behind a four-cell wall requires an eight-step detour.
    wall = {(1, y) for y in range(4)}
    goals = [(2, 0), (0, 3), (2, 4)]
    assert order_inspection_cells((0, 0), goals, wall) == [(0, 3), (2, 4), (2, 0)]


def test_order_removes_duplicates_blocked_and_unreachable_goals():
    wall = {(1, y) for y in range(5)}
    goals = [(0, 4), (0, 2), (0, 2), (1, 1), (3, 3), (8, 8)]
    assert order_inspection_cells((0, 0), goals, wall) == [(0, 2), (0, 4)]
    assert order_inspection_cells((0, 0), goals, wall, home=(3, 0)) == []


def test_deterministic_ties_and_static_dynamic_union():
    goals = [(1, 0), (0, 1)]
    assert order_inspection_cells((0, 0), goals, ()) == [(0, 1), (1, 0)]
    assert order_inspection_cells((0, 0), reversed(goals), ()) == [(0, 1), (1, 0)]
    planner = GridPlanner({'blocked_cells': [[1, 0]], 'grid_size': [5, 5]})
    assert planner.shortest_path((0, 0), (2, 0), {(0, 1)}) == []
    assert planner.order_goals((0, 0), [(1, 0), (2, 0)]) == [(2, 0)]


def make_map(width=40, height=40, resolution=.1, yaw=0.0, origin=(0., 0.)):
    return NS(header=NS(frame_id='map'),
              info=NS(width=width, height=height, resolution=resolution,
                      origin=NS(position=NS(x=origin[0], y=origin[1]),
                                orientation=NS(x=0., y=0., z=math.sin(yaw/2),
                                               w=math.cos(yaw/2)))),
              data=[0] * (width * height))


def test_lethal_and_unknown_centres_block_but_inflation_does_not():
    msg = make_map()
    msg.data[4 * 40 + 4] = 100
    msg.data[12 * 40 + 12] = -1
    msg.data[20 * 40 + 20] = 98
    assert costmap_blocked_cells(msg) == {(0, 0), (1, 1)}


def test_inscribed_inflation_99_does_not_block_while_100_and_minus_1_do():
    msg = make_map()
    # Fill all pixels of cell (2, 2) with Nav2 inscribed inflation (99).
    for row in range(16, 24):
        for col in range(16, 24):
            msg.data[row * 40 + col] = 99
    msg.data[4 * 40 + 4] = 100
    msg.data[12 * 40 + 12] = -1
    assert costmap_blocked_cells(msg) == {(0, 0), (1, 1)}

    msg.data[20 * 40 + 20] = 100
    assert costmap_blocked_cells(msg) == {(0, 0), (1, 1), (2, 2)}
    msg.data[20 * 40 + 20] = -1
    assert costmap_blocked_cells(msg) == {(0, 0), (1, 1), (2, 2)}


def test_perimeter_walls_do_not_block_all_edge_cells():
    msg = make_map()
    for i in range(40):
        msg.data[i] = msg.data[39 * 40 + i] = 100
        msg.data[i * 40] = msg.data[i * 40 + 39] = 100
    assert costmap_blocked_cells(msg) == set()


def test_obstacle_near_internal_cell_edge_excludes_whole_cell():
    msg = make_map()
    # (.75, 1.15) is outside the clearance disk about (.4, 1.2).
    msg.data[11 * 40 + 7] = 100
    assert costmap_blocked_cells(msg) == {(0, 1)}
    msg.data[11 * 40 + 7] = -1
    assert costmap_blocked_cells(msg) == {(0, 1)}


def test_obstacle_extending_from_wall_into_arena_is_not_discarded():
    msg = make_map()
    msg.data[11 * 40] = 100  # Wall-only pixel centre at x=.05.
    assert costmap_blocked_cells(msg) == set()
    msg.data[11 * 40 + 1] = 100  # Obstacle protrudes to x=.15.
    assert costmap_blocked_cells(msg) == {(0, 1)}


def test_actual_arena_raster_blocks_objects_not_perimeter():
    from pathlib import Path

    pgm = Path(__file__).parent.parent / 'nav2/maps/polygon_empty_4x4.pgm'
    lines = [line for line in pgm.read_text().splitlines()
             if line.strip() and not line.startswith('#')]
    tokens = ' '.join(lines).split()
    assert tokens[:4] == ['P2', '100', '100', '255']
    pixels = list(map(int, tokens[4:]))
    msg = make_map(width=100, height=100, resolution=.05, origin=(-.5, -.5))
    # OccupancyGrid rows start at the bottom, PGM rows at the top.
    msg.data = [100 if pixels[(99-row)*100+col] == 0 else
                -1 if pixels[(99-row)*100+col] == 205 else 0
                for row in range(100) for col in range(100)]
    assert costmap_blocked_cells(msg) == {(1, 1), (1, 2), (1, 3), (3, 1), (3, 3)}


def test_rotated_costmap_origin_and_local_coverage():
    msg = make_map(width=8, height=8, yaw=math.pi/2, origin=(.8, 0.))
    msg.data[4 * 8 + 4] = 100
    assert costmap_blocked_cells(msg) == {(0, 0)}


def test_invalid_costmap_is_rejected():
    msg = make_map()
    msg.header.frame_id = 'odom'
    with pytest.raises(ValueError):
        costmap_blocked_cells(msg)
    msg.header.frame_id = 'map'
    msg.info.resolution = float('nan')
    with pytest.raises(ValueError):
        costmap_blocked_cells(msg)
