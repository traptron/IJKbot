"""Deterministic arena routing; continuous collision checking remains with Nav2.

Grid paths contain both endpoints. An empty path means that no safe route is
known, including when the robot's current cell itself has been blocked.
"""

from collections import deque
from itertools import permutations
import math
from typing import Any, Iterable, Sequence

Cell = tuple[int, int]


def _inside(cell: Cell, grid_size: tuple[int, int]) -> bool:
    return (len(cell) == 2 and all(isinstance(v, int) for v in cell)
            and 0 <= cell[0] < grid_size[0] and 0 <= cell[1] < grid_size[1])


def shortest_path(start: Cell, goal: Cell, blocked: Iterable[Cell],
                  grid_size: tuple[int, int] = (5, 5)) -> list[Cell]:
    """Find a minimum-length four-neighbour path, without diagonal corner cuts."""
    blocked = set(blocked)
    if (not _inside(start, grid_size) or not _inside(goal, grid_size)
            or start in blocked or goal in blocked):
        return []
    parents: dict[Cell, Cell | None] = {start: None}
    queue = deque([start])
    while queue:
        cell = queue.popleft()
        if cell == goal:
            route = []
            while cell is not None:
                route.append(cell)
                cell = parents[cell]
            return route[::-1]
        x, y = cell
        for neighbor in ((x + 1, y), (x, y + 1), (x - 1, y), (x, y - 1)):
            if (_inside(neighbor, grid_size) and neighbor not in blocked
                    and neighbor not in parents):
                parents[neighbor] = cell
                queue.append(neighbor)
    return []


def order_inspection_cells(start: Cell, goals: Iterable[Cell],
                           blocked: Iterable[Cell],
                           grid_size: tuple[int, int] = (5, 5),
                           home: Cell | None = None) -> list[Cell]:
    """Exactly minimize travel across reachable inspection cells (at most eight).

    Blocked, invalid, duplicate and disconnected targets are omitted. With
    ``home`` specified, include the return leg and reject a disconnected home.
    Ties use lexicographic cell order, making repeated plans reproducible.
    """
    blocked = set(blocked)
    if home is not None and not shortest_path(start, home, blocked, grid_size):
        return []
    reachable = sorted({cell for cell in goals
                        if shortest_path(start, cell, blocked, grid_size)})
    if len(reachable) > 8:
        raise ValueError('Exact inspection ordering supports at most eight cells')
    if not reachable:
        return []
    endpoints = set(reachable) | {start}
    if home is not None:
        endpoints.add(home)
    distance = {(a, b): len(shortest_path(a, b, blocked, grid_size)) - 1
                for a in endpoints for b in endpoints}

    def cost(order: Sequence[Cell]) -> int:
        sequence = [start, *order]
        if home is not None:
            sequence.append(home)
        return sum(distance[a, b] for a, b in zip(sequence, sequence[1:]))

    return list(min(permutations(reachable), key=lambda order: (cost(order), order)))


class GridPlanner:
    """Convenience adapter binding an arena's static blocked cells and size."""

    def __init__(self, arena: dict[str, Any]):
        self.grid_size = tuple(arena.get('grid_size', (5, 5)))
        self.blocked = {tuple(cell) for cell in arena.get('blocked_cells', [])}

    def shortest_path(self, start: Cell, goal: Cell,
                      blocked: Iterable[Cell] = ()) -> list[Cell]:
        return shortest_path(start, goal, self.blocked | set(blocked), self.grid_size)

    def order_goals(self, start: Cell, goals: Iterable[Cell],
                    blocked: Iterable[Cell] = (), home: Cell | None = None) -> list[Cell]:
        return order_inspection_cells(start, goals, self.blocked | set(blocked),
                                      self.grid_size, home)


def costmap_blocked_cells(msg: Any, cell_size: float = 0.8,
                          grid_size: tuple[int, int] = (5, 5),
                          clearance: float = 0.23,
                          occupied_threshold: int = 100,
                          perimeter_margin: float = 0.05) -> set[Cell]:
    """Exclude entire arena cells containing lethal/unknown costmap pixels.

    Also exclude a cell if its centre's clearance disk touches an occupied
    pixel. Nonlethal inflation values remain Nav2's responsibility. Only the
    outer ``perimeter_margin`` strip is ignored for whole-cell projection, to
    avoid treating arena boundary walls as obstacles occupying every edge
    cell. Obstacles near internal cell edges still exclude their cell, even
    when they do not intersect its centre footprint. Unobserved space
    *inside* the supplied costmap blocks; space outside a rolling map does not.
    The message must be in ``map``; planar rotated map origins are supported.
    """
    if msg.header.frame_id != 'map':
        raise ValueError('Costmap must be transformed into map frame')
    info = msg.info
    resolution = float(info.resolution)
    width, height = int(info.width), int(info.height)
    origin = info.origin
    q = origin.orientation
    values = (resolution, cell_size, clearance, perimeter_margin, origin.position.x,
              origin.position.y, q.x, q.y, q.z, q.w)
    if (not all(math.isfinite(v) for v in values) or resolution <= 0
            or cell_size <= 0 or clearance < 0 or width <= 0 or height <= 0
            or not 0 <= perimeter_margin < cell_size / 2
            or len(msg.data) != width * height
            or abs(q.x) > 1e-6 or abs(q.y) > 1e-6
            or abs(q.z * q.z + q.w * q.w - 1) > 1e-3):
        raise ValueError('Invalid planar OccupancyGrid geometry')
    yaw = 2 * math.atan2(q.z, q.w)
    cosine, sine = math.cos(yaw), math.sin(yaw)
    # A half-pixel diagonal conservatively includes the whole occupied pixel.
    radius = clearance + resolution / math.sqrt(2)
    result: set[Cell] = set()
    arena_width, arena_height = grid_size[0] * cell_size, grid_size[1] * cell_size
    for row in range(height):
        for col in range(width):
            value = msg.data[row * width + col]
            if not (value < 0 or value >= occupied_threshold):
                continue
            local_x, local_y = (col + .5) * resolution, (row + .5) * resolution
            world_x = origin.position.x + cosine * local_x - sine * local_y
            world_y = origin.position.y + sine * local_x + cosine * local_y
            if (perimeter_margin + 1e-9 < world_x < arena_width - perimeter_margin - 1e-9
                    and perimeter_margin + 1e-9 < world_y < arena_height - perimeter_margin - 1e-9):
                result.add((math.floor(world_x / cell_size), math.floor(world_y / cell_size)))
    for x in range(grid_size[0]):
        for y in range(grid_size[1]):
            if (x, y) in result:
                continue
            dx = (x + .5) * cell_size - origin.position.x
            dy = (y + .5) * cell_size - origin.position.y
            local_x = cosine * dx + sine * dy
            local_y = -sine * dx + cosine * dy
            for row in range(max(0, math.floor((local_y - radius) / resolution)),
                             min(height, math.floor((local_y + radius) / resolution) + 1)):
                for col in range(max(0, math.floor((local_x - radius) / resolution)),
                                 min(width, math.floor((local_x + radius) / resolution) + 1)):
                    value = msg.data[row * width + col]
                    if value < 0 or value >= occupied_threshold:
                        if math.hypot((col + .5) * resolution - local_x,
                                      (row + .5) * resolution - local_y) <= radius:
                            result.add((x, y))
                            break
                if (x, y) in result:
                    break
    return result
