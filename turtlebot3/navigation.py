"""Map-based routing and velocity control for the TurtleBot3 sandbox."""

from heapq import heappop, heappush
from math import atan2, cos, dist, hypot, pi, sin

import numpy as np
import yaml


def angle(value):
    return (value + pi) % (2 * pi) - pi


def map_pose(odom, origin, start):
    """Apply the initial map-to-odometry alignment to a wheel odometry pose."""
    heading = start[2] - origin[2]
    x, y = odom[0] - origin[0], odom[1] - origin[1]
    return (
        start[0] + cos(heading) * x - sin(heading) * y,
        start[1] + sin(heading) * x + cos(heading) * y,
        angle(odom[2] + heading),
    )


class Grid:
    def __init__(self, map_file, clearance=0.20, navfn=False):
        config = yaml.safe_load(map_file.read_text())
        self.resolution = config["resolution"]
        self.origin = config["origin"][:2]
        with (map_file.parent / config["image"]).open("rb") as image:
            if image.readline().strip() != b"P5":
                raise ValueError("Expected a binary PGM map")
            size = image.readline()
            while size.startswith(b"#"):
                size = image.readline()
            width, height = map(int, size.split())
            if int(image.readline()) != 255:
                raise ValueError("Expected an 8-bit PGM map")
            pixels = np.frombuffer(image.read(), np.uint8).reshape(height, width)[::-1]
        occupancy = pixels / 255
        if not config["negate"]:
            occupancy = 1 - occupancy
        free = occupancy < config["free_thresh"]
        radius = int(np.ceil(clearance / self.resolution))
        padded = np.pad(free, radius, constant_values=False)
        self.free = free.copy()
        self.occupancy = np.where(
            free, -1, np.where(occupancy > config["occupied_thresh"], 1, 0)
        ).astype(np.int8).tobytes()
        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                if hypot(dx, dy) * self.resolution <= clearance:
                    y, x = dy + radius, dx + radius
                    self.free &= padded[y:y + height, x:x + width]
        self.width, self.height = width, height
        self._navfn = None
        if navfn:
            from raio_navigation2 import NavFn

            costs = np.where(self.free, 0, 254).astype(np.uint8).tobytes()
            self._navfn = NavFn(costs, width, height)

    def cell(self, xy):
        return tuple(int(np.floor((p - q) / self.resolution)) for p, q in zip(xy, self.origin))

    def position(self, cell):
        return tuple(q + (c + 0.5) * self.resolution for c, q in zip(cell, self.origin))

    def clear(self, x, y):
        return 0 <= x < self.width and 0 <= y < self.height and self.free[y, x]

    def plan(self, start, goal):
        source, target = self.cell(start), self.cell(goal)
        if not self.clear(*source) or not self.clear(*target):
            raise ValueError(f"Start or goal is inside the inflated map: {start}, {goal}")
        if self._navfn is not None:
            return [self.position(cell) for cell in self._navfn.plan(source, target)] + [goal]
        queue = [(dist(source, target), 0.0, source)]
        costs, parents = {source: 0.0}, {}
        while queue:
            _, cost, current = heappop(queue)
            if current == target:
                path = [goal]
                while current != source:
                    current = parents[current]
                    path.append(self.position(current))
                return path[::-1]
            if cost != costs[current]:
                continue
            x, y = current
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1),
                           (1, 1), (1, -1), (-1, 1), (-1, -1)):
                step = x + dx, y + dy
                new_cost = cost + hypot(dx, dy)
                if new_cost >= costs.get(step, float("inf")):
                    continue
                if not (self.clear(*step) and self.clear(x + dx, y) and self.clear(x, y + dy)):
                    continue
                costs[step], parents[step] = new_cost, current
                heappush(queue, (new_cost + dist(step, target), new_cost, step))
        raise ValueError(f"No route between {start} and {goal}")


class Controller:
    def __init__(self, grid, goals):
        self.grid, self.goals = grid, goals
        self.goal = 0
        self.path = []
        self.waypoint = 0

    def update(self, pose):
        xy = pose[:2]
        goal = self.goals[self.goal]
        remaining = dist(xy, goal[:2])
        heading = angle(goal[2] - pose[2])
        if remaining <= 0.19:
            if abs(heading) > 0.22:
                return 0.0, max(-1.45, min(1.45, 2.6 * heading)), False
            self.goal += 1
            self.path = []
            return 0.0, 0.0, True
        if not self.path:
            self.path = self.grid.plan(xy, goal[:2])
            self.waypoint = 0
        while self.waypoint + 1 < len(self.path) and dist(xy, self.path[self.waypoint]) < 0.23:
            self.waypoint += 1
        x, y = self.path[self.waypoint]
        error = angle(atan2(y - xy[1], x - xy[0]) - pose[2])
        linear = min(0.42, remaining * 1.8) * max(0.0, cos(error))
        if abs(error) > 0.8:
            linear = 0.0
        return linear, max(-1.45, min(1.45, 3.0 * error)), False
