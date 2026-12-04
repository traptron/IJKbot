"""Directed, surveyed bridge links into and out of the corner cell."""

from dataclasses import dataclass
import math


def in_corner(x, y):
    return 3.2 <= x < 4 and 3.2 <= y < 4


@dataclass(frozen=True)
class Crossing:
    identifier: str
    entry: tuple[float, float]
    exit: tuple[float, float]

    @property
    def yaw(self):
        return math.atan2(self.exit[1]-self.entry[1], self.exit[0]-self.entry[0])

    @property
    def length(self):
        return math.dist(self.entry, self.exit)

    def poses(self):
        count = math.ceil(self.length/.04)
        x, y = self.entry
        dx, dy = self.exit[0]-x, self.exit[1]-y
        heading = self.yaw
        for index in range(count+1):
            fraction = index/count
            yield x + fraction*dx, y + fraction*dy, heading


def route_options(reference, start, target):
    if in_corner(*start) == in_corner(*target):
        return []
    routes = []
    for data in reference['crossings']:
        entry, exit_ = tuple(data['entry']), tuple(data['exit'])
        if in_corner(*start):
            entry, exit_ = exit_, entry
        routes.append(Crossing(data['id'], entry, exit_))
    return sorted(routes, key=lambda route: (math.dist(start, route.entry) + route.length
                                           + math.dist(route.exit, target), route.identifier))
