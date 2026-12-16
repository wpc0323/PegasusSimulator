import math
import unittest

from config import ControllerParams, GRAVITY, MAX_TOTAL_THRUST
from navigation.control import compute_accel_command
from navigation.mission import Reference


class TestControllerLaw(unittest.TestCase):
    def test_zero_error_zero_acceleration(self):
        ref = Reference((1.0, 2.0, 3.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        a = compute_accel_command([1.0, 2.0, 3.0], [0.0, 0.0, 0.0], ref, ControllerParams())
        for v in a:
            self.assertAlmostEqual(v, 0.0, places=12)

    def test_pd_gains(self):
        ref = Reference((1.0, 0.0, 1.0), (0.2, 0.0, 0.0), (0.0, 0.0, 0.0))
        p = ControllerParams()
        a = compute_accel_command([0.5, 0.0, 1.05], [0.1, 0.0, -0.1], ref, p)
        self.assertAlmostEqual(a[0], p.kp * 0.5 + p.kd * 0.1, places=9)
        self.assertAlmostEqual(a[2], p.kp * (-0.05) + p.kd * 0.1, places=9)

    def test_horizontal_and_vertical_saturation(self):
        p = ControllerParams()
        far_ref = Reference((100.0, 100.0, 100.0), (0.0, 0.0, 0.0))
        a = compute_accel_command([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], far_ref, p)
        self.assertAlmostEqual(math.hypot(a[0], a[1]), p.xy_accel_limit, places=9)
        self.assertAlmostEqual(a[2], p.up_accel_limit, places=9)

        low_ref = Reference((0.0, 0.0, -100.0), (0.0, 0.0, -100.0))
        a = compute_accel_command([0.0, 0.0, 0.0], [0.0, 0.0, 100.0], low_ref, p)
        self.assertAlmostEqual(a[2], -p.down_accel_limit, places=9)


class TestControllerParams(unittest.TestCase):
    def test_mass_properties(self):
        p = ControllerParams(payload_mass=1.5)
        self.assertAlmostEqual(p.total_mass, 3.0)
        self.assertAlmostEqual(p.control_mass, 3.0)

        p2 = ControllerParams(payload_mass=1.5, compensate_payload=False)
        self.assertAlmostEqual(p2.total_mass, 3.0)
        self.assertAlmostEqual(p2.control_mass, 1.5)

    def test_hover_thrust_ratio(self):
        p = ControllerParams(payload_mass=0.0)
        self.assertAlmostEqual(p.hover_thrust_ratio, 1.5 * GRAVITY / MAX_TOTAL_THRUST)
        p = ControllerParams(payload_mass=1.5)
        self.assertAlmostEqual(p.hover_thrust_ratio, 3.0 * GRAVITY / MAX_TOTAL_THRUST)
        self.assertLess(p.hover_thrust_ratio, 1.0)


if __name__ == "__main__":
    unittest.main()
