"""2D world model: obstacles, arena bounds and clearance queries.

All distances are signed distances from the robot centre to the closest
obstacle/boundary, minus the robot radius ("clearance").  Clearance < 0 means
the robot body intersects an obstacle or leaves the arena.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, List, Sequence, Tuple


@dataclass(frozen=True)
class CircleObstacle:
    """Vertical cylinder (pillar) seen from above."""
    x: float
    y: float
    radius: float
    height: float = 3.0
    name: str = ""

    @property
    def kind(self) -> str:
        return "circle"

    def surface_distance(self, px: float, py: float) -> float:
        return math.hypot(px - self.x, py - self.y) - self.radius

    def closest_point(self, px: float, py: float) -> Tuple[float, float]:
        dx, dy = px - self.x, py - self.y
        d = math.hypot(dx, dy)
        if d < 1e-9:
            return (self.x + self.radius, self.y)
        return (self.x + dx / d * self.radius, self.y + dy / d * self.radius)


@dataclass(frozen=True)
class BoxObstacle:
    """Axis-aligned box (wall, shelf) seen from above."""
    x: float
    y: float
    hx: float
    hy: float
    height: float = 3.0
    name: str = ""

    @property
    def kind(self) -> str:
        return "box"

    def surface_distance(self, px: float, py: float) -> float:
        qx = abs(px - self.x) - self.hx
        qy = abs(py - self.y) - self.hy
        outside = math.hypot(max(qx, 0.0), max(qy, 0.0))
        inside = min(max(qx, qy), 0.0)
        return outside + inside

    def closest_point(self, px: float, py: float) -> Tuple[float, float]:
        cx = min(max(px, self.x - self.hx), self.x + self.hx)
        cy = min(max(py, self.y - self.hy), self.y + self.hy)
        if cx != px or cy != py:
            return (cx, cy)
        # Point is inside the box: project onto the nearest face.
        left = px - (self.x - self.hx)
        right = (self.x + self.hx) - px
        bottom = py - (self.y - self.hy)
        top = (self.y + self.hy) - py
        m = min(left, right, bottom, top)
        if m == left:
            return (self.x - self.hx, py)
        if m == right:
            return (self.x + self.hx, py)
        if m == bottom:
            return (px, self.y - self.hy)
        return (px, self.y + self.hy)


class World2D:
    """Obstacle field + rectangular arena, queried with robot-body clearance."""

    def __init__(
        self,
        obstacles: Iterable,
        bounds: Sequence[float],
        robot_radius: float = 0.35,
    ) -> None:
        self.obstacles: List = list(obstacles)
        self.bounds = tuple(float(b) for b in bounds)  # min_x, max_x, min_y, max_y
        self.robot_radius = float(robot_radius)

    # -- queries -----------------------------------------------------------
    def boundary_distance(self, px: float, py: float) -> float:
        min_x, max_x, min_y, max_y = self.bounds
        return min(px - min_x, max_x - px, py - min_y, max_y - py)

    def in_bounds(self, px: float, py: float) -> bool:
        return self.boundary_distance(px, py) >= 0.0

    def clearance(self, px: float, py: float) -> float:
        """Signed distance from the robot body to the closest obstacle/edge."""
        d = min(
            (obs.surface_distance(px, py) for obs in self.obstacles),
            default=float("inf"),
        )
        return min(d, self.boundary_distance(px, py)) - self.robot_radius

    def min_clearance_along(
        self, ax: float, ay: float, bx: float, by: float, step: float = 0.05
    ) -> float:
        """Minimum clearance sampled along segment a->b."""
        dist = math.hypot(bx - ax, by - ay)
        n = max(1, int(math.ceil(dist / step)))
        worst = float("inf")
        for i in range(n + 1):
            t = i / n
            c = self.clearance(ax + (bx - ax) * t, ay + (by - ay) * t)
            if c < worst:
                worst = c
        return worst
