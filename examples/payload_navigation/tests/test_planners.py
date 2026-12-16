import math
import unittest

from config import GOAL_XY, PLANNER_PARAMS, SCENARIOS, START_XY
from navigation.planners import (
    APFPlanner,
    AStarPlanner,
    PlanarReference,
    StraightPlanner,
    make_planner,
)
from navigation.world import CircleObstacle, World2D
from scenarios import build_scenario


class TestStraightPlanner(unittest.TestCase):
    def test_reference_is_goal(self):
        world = build_scenario("sparse_pillars")
        p = StraightPlanner(world, START_XY, GOAL_XY)
        ref = p.reference(START_XY, (0.0, 0.0), 0.0)
        self.assertEqual((ref.x, ref.y), GOAL_XY)


class TestAStarPlanner(unittest.TestCase):
    def test_feasible_path_with_margin_for_all_scenarios(self):
        for scenario in SCENARIOS:
            world = build_scenario(scenario)
            p = AStarPlanner(world, START_XY, GOAL_XY)
            with self.subTest(scenario=scenario):
                self.assertTrue(p.feasible)
                self.assertGreaterEqual(len(p.path), 2)
                self.assertAlmostEqual(p.path[0][0], START_XY[0], places=6)
                self.assertAlmostEqual(p.path[0][1], START_XY[1], places=6)
                self.assertAlmostEqual(p.path[-1][0], GOAL_XY[0], places=6)
                self.assertAlmostEqual(p.path[-1][1], GOAL_XY[1], places=6)
                margin = PLANNER_PARAMS["astar"]["margin"]
                for (x, y) in p.path[1:-1]:
                    self.assertGreaterEqual(world.clearance(x, y), margin - 1e-9)
                for i in range(len(p.path) - 1):
                    ax, ay = p.path[i]
                    bx, by = p.path[i + 1]
                    c = world.min_clearance_along(ax, ay, bx, by, step=0.05)
                    self.assertGreaterEqual(c, margin - 0.05)
                # smoothed path should be reasonably short
                straight = math.hypot(GOAL_XY[0] - START_XY[0], GOAL_XY[1] - START_XY[1])
                self.assertLess(p.info()["planned_length"], 1.3 * straight)

    def test_straight_line_is_blocked_in_all_scenarios(self):
        for scenario in SCENARIOS:
            world = build_scenario(scenario)
            with self.subTest(scenario=scenario):
                self.assertLess(
                    world.min_clearance_along(START_XY[0], START_XY[1], GOAL_XY[0], GOAL_XY[1]),
                    0.0,
                )

    def test_carrot_is_one_lookahead_ahead(self):
        world = build_scenario("sparse_pillars")
        p = AStarPlanner(world, START_XY, GOAL_XY)
        ref = p.reference(START_XY, (0.0, 0.0), 0.0)
        d = math.hypot(ref.x - START_XY[0], ref.y - START_XY[1])
        self.assertAlmostEqual(d, PLANNER_PARAMS["astar"]["lookahead"], delta=0.08)

    def test_carrot_advances_monotonically(self):
        world = build_scenario("wall_corridor")
        p = AStarPlanner(world, START_XY, GOAL_XY)
        s_prev = p._s
        # simulate a robot moving along the path exactly
        pos = START_XY
        for _ in range(8):
            ref = p.reference(pos, (0.0, 0.0), 0.0)
            self.assertGreaterEqual(p._s, s_prev - 1e-9)
            s_prev = p._s
            pos = (ref.x, ref.y)
        self.assertGreater(p._s, 0.0)


class TestAPFPlanner(unittest.TestCase):
    def test_attractive_only_without_obstacles(self):
        world = World2D([], bounds=(-1, 11, -5, 5), robot_radius=0.3)
        p = APFPlanner(world, (1.0, 0.0), (9.0, 0.0))
        ref = p.reference((1.0, 0.0), (0.0, 0.0), 0.0)
        self.assertGreater(ref.vx, 0.0)
        self.assertAlmostEqual(ref.vy, 0.0, places=6)
        self.assertAlmostEqual(ref.vx, PLANNER_PARAMS["apf"]["v_max"], places=6)

    def test_repulsion_and_vortex_deflect_from_obstacle(self):
        world = World2D(
            [CircleObstacle(3.0, 0.0, 0.5)], bounds=(-1, 11, -5, 5), robot_radius=0.3
        )
        p = APFPlanner(world, (1.0, 0.0), (9.0, 0.0))
        # robot 0.3 m (body clearance) from the pillar surface, head-on
        ref = p.reference((2.1, 0.0), (0.0, 0.0), 0.0)
        # vortex term deflects sideways (either side; here dy=0 breaks the tie downward)
        self.assertGreater(abs(ref.vy), 0.05)
        self.assertLess(ref.vx, PLANNER_PARAMS["apf"]["v_max"])

    def test_speed_is_capped(self):
        world = World2D([], bounds=(-1, 11, -5, 5), robot_radius=0.3)
        p = APFPlanner(world, (0.8, 0.0), (9.2, 0.0))
        ref = p.reference((0.8, 0.0), (0.0, 0.0), 0.0)
        self.assertLessEqual(math.hypot(ref.vx, ref.vy), PLANNER_PARAMS["apf"]["v_max"] + 1e-9)


class TestFactory(unittest.TestCase):
    def test_make_planner(self):
        world = build_scenario("sparse_pillars")
        for name, cls in (("straight", StraightPlanner), ("apf", APFPlanner), ("astar", AStarPlanner)):
            self.assertIsInstance(make_planner(name, world, START_XY, GOAL_XY), cls)
        with self.assertRaises(ValueError):
            make_planner("rrt", world, START_XY, GOAL_XY)


if __name__ == "__main__":
    unittest.main()
