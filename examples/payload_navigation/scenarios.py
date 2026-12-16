"""Obstacle-avoidance scenarios used for the comparison experiments.

Each scenario is a 12 m x 10 m arena with start (0.8, 0) and goal (9.2, 0).
Obstacles are 3 m tall, so the 1.2 m cruise altitude cannot overfly them:
avoidance has to happen in the XY plane.
"""
from __future__ import annotations

from typing import Dict

from config import ARENA_BOUNDS, OBSTACLE_HEIGHT, ROBOT_RADIUS
from navigation.world import BoxObstacle, CircleObstacle, World2D


def _world(obstacles) -> World2D:
    return World2D(obstacles, bounds=ARENA_BOUNDS, robot_radius=ROBOT_RADIUS)


def build_scenario(name: str) -> World2D:
    if name == "sparse_pillars":
        # Four pillars; the straight line start->goal is blocked by pillar_1
        # and pillar_4 while a weaving corridor exists between them.
        obs = [
            CircleObstacle(3.2, 0.10, 0.55, OBSTACLE_HEIGHT, "pillar_1"),
            CircleObstacle(5.2, 1.50, 0.40, OBSTACLE_HEIGHT, "pillar_2"),
            CircleObstacle(5.2, -1.50, 0.40, OBSTACLE_HEIGHT, "pillar_3"),
            CircleObstacle(7.1, 0.00, 0.50, OBSTACLE_HEIGHT, "pillar_4"),
        ]
    elif name == "cluttered_pillars":
        # Ten pillars in four staggered columns (pillar forest / warehouse).
        obs = [
            CircleObstacle(2.6, 1.50, 0.35, OBSTACLE_HEIGHT, "p_2.6_+1.5"),
            CircleObstacle(2.6, -1.40, 0.35, OBSTACLE_HEIGHT, "p_2.6_-1.4"),
            CircleObstacle(4.2, 0.20, 0.40, OBSTACLE_HEIGHT, "p_4.2_+0.2"),
            CircleObstacle(4.2, 3.20, 0.45, OBSTACLE_HEIGHT, "p_4.2_+3.2"),
            CircleObstacle(4.2, -2.90, 0.45, OBSTACLE_HEIGHT, "p_4.2_-2.9"),
            CircleObstacle(5.8, 1.70, 0.40, OBSTACLE_HEIGHT, "p_5.8_+1.7"),
            CircleObstacle(5.8, -1.70, 0.40, OBSTACLE_HEIGHT, "p_5.8_-1.7"),
            CircleObstacle(7.4, 0.20, 0.40, OBSTACLE_HEIGHT, "p_7.4_+0.2"),
            CircleObstacle(7.4, 3.20, 0.45, OBSTACLE_HEIGHT, "p_7.4_+3.2"),
            CircleObstacle(7.4, -2.90, 0.45, OBSTACLE_HEIGHT, "p_7.4_-2.9"),
        ]
    elif name == "wall_corridor":
        # A partition wall with an offset doorway at y in [0.1, 2.3],
        # followed by a shelf that forces an S-shaped detour.
        obs = [
            BoxObstacle(4.6, 3.70, 0.15, 1.40, OBSTACLE_HEIGHT, "wall_north"),
            BoxObstacle(4.6, -2.50, 0.15, 2.60, OBSTACLE_HEIGHT, "wall_south"),
            BoxObstacle(6.9, 0.00, 0.25, 1.35, OBSTACLE_HEIGHT, "shelf"),
        ]
    else:
        raise ValueError("unknown scenario: %r" % (name,))
    return _world(obs)


SCENARIOS: Dict[str, str] = {
    "sparse_pillars": "4 pillars, weaving corridor, straight line blocked",
    "cluttered_pillars": "10 staggered pillars in four columns",
    "wall_corridor": "partition wall with offset doorway + shelf detour",
}
