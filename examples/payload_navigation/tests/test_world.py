import math
import unittest

from navigation.world import BoxObstacle, CircleObstacle, World2D


class TestGeometry(unittest.TestCase):
    def test_circle_surface_distance_and_closest_point(self):
        c = CircleObstacle(0.0, 0.0, 1.0)
        self.assertAlmostEqual(c.surface_distance(3.0, 0.0), 2.0)
        self.assertAlmostEqual(c.surface_distance(0.0, 0.0), -1.0)
        cp = c.closest_point(3.0, 0.0)
        self.assertAlmostEqual(cp[0], 1.0)
        self.assertAlmostEqual(cp[1], 0.0)

    def test_box_signed_distance(self):
        b = BoxObstacle(0.0, 0.0, 1.0, 2.0)
        self.assertAlmostEqual(b.surface_distance(3.0, 0.0), 2.0)
        self.assertAlmostEqual(b.surface_distance(3.0, 3.0), math.hypot(2.0, 1.0))
        self.assertAlmostEqual(b.surface_distance(0.0, 0.0), -1.0)
        self.assertAlmostEqual(b.surface_distance(0.0, 3.0), 1.0)
        cp = b.closest_point(3.0, 1.0)
        self.assertAlmostEqual(cp[0], 1.0)
        self.assertAlmostEqual(cp[1], 1.0)

    def test_box_inside_closest_point_on_boundary(self):
        b = BoxObstacle(0.0, 0.0, 1.0, 2.0)
        cp = b.closest_point(0.0, 0.0)
        on_boundary = abs(abs(cp[0]) - 1.0) < 1e-9 or abs(abs(cp[1]) - 2.0) < 1e-9
        self.assertTrue(on_boundary)

    def test_world_clearance_subtracts_robot_radius(self):
        w = World2D([CircleObstacle(0.0, 0.0, 1.0)], bounds=(-5, 5, -5, 5), robot_radius=0.3)
        self.assertAlmostEqual(w.clearance(2.0, 0.0), 1.0 - 0.3)
        # boundary clearance also counts: point (4.9, 0) -> boundary 0.1
        self.assertAlmostEqual(w.clearance(4.9, 0.0), 0.1 - 0.3)
        self.assertFalse(w.in_bounds(5.2, 0.0))

    def test_min_clearance_along_segment(self):
        w = World2D([CircleObstacle(2.0, 0.0, 0.5)], bounds=(-5, 5, -5, 5), robot_radius=0.3)
        # straight through the pillar centre -> negative clearance
        self.assertLess(w.min_clearance_along(0.0, 0.0, 4.0, 0.0), -0.7)
        # detour 1.5 m to the side -> positive clearance
        self.assertGreater(w.min_clearance_along(0.0, 1.5, 4.0, 1.5), 0.5)


if __name__ == "__main__":
    unittest.main()
