import unittest

from config import GOAL_XY, OVERLOAD_MASS, PAYLOAD_MASSES, SCENARIOS, START_XY
from navigation.mission import Mission, MissionConfig
from navigation.planners import make_planner
from navigation.runner import run_mock_episode
from scenarios import build_scenario


class TestClosedLoopMock(unittest.TestCase):
    def test_astar_succeeds_all_scenarios_all_payloads(self):
        for scenario in SCENARIOS:
            for mass in PAYLOAD_MASSES:
                with self.subTest(scenario=scenario, payload=mass):
                    s, _ = run_mock_episode(scenario, "astar", payload_mass=mass)
                    self.assertTrue(s["success"], msg=f"{scenario} {mass}: {s['failure_reason']}")
                    self.assertIsNone(s["failure_reason"])
                    self.assertGreater(s["min_clearance"], 0.15)
                    self.assertLess(s["final_distance_xy"], 0.35)
                    self.assertTrue(5.0 < s["time_s"] < 25.0)

    def test_straight_planner_collides_in_every_scenario(self):
        for scenario in SCENARIOS:
            with self.subTest(scenario=scenario):
                s, _ = run_mock_episode(scenario, "straight", payload_mass=0.0)
                self.assertFalse(s["success"])
                self.assertEqual(s["failure_reason"], "collision")
                self.assertLess(s["min_clearance"], 0.0)

    def test_apf_succeeds_in_sparse_scenario_but_takes_longer_route(self):
        s_apf, _ = run_mock_episode("sparse_pillars", "apf", payload_mass=0.0)
        s_astar, _ = run_mock_episode("sparse_pillars", "astar", payload_mass=0.0)
        self.assertTrue(s_apf["success"])
        self.assertGreater(s_apf["min_clearance"], 0.3)
        self.assertGreater(s_apf["path_length"], s_astar["path_length"])
        self.assertGreater(s_apf["time_s"], s_astar["time_s"])

    def test_apf_gets_stuck_in_dense_and_corridor_scenarios(self):
        # Classic local-minimum behaviour of reactive potential fields.
        for scenario in ("cluttered_pillars", "wall_corridor"):
            with self.subTest(scenario=scenario):
                s, _ = run_mock_episode(scenario, "apf", payload_mass=0.0)
                self.assertFalse(s["success"])
                self.assertEqual(s["failure_reason"], "timeout")

    def test_payload_raises_thrust_usage_but_not_path(self):
        prev_thr = None
        for mass in PAYLOAD_MASSES:
            s, _ = run_mock_episode("sparse_pillars", "astar", payload_mass=mass)
            # average thrust ratio stays close to the hover ratio
            self.assertAlmostEqual(s["mean_thrust_ratio"], s["hover_thrust_ratio"], delta=0.02)
            self.assertGreaterEqual(s["max_thrust_ratio"], s["mean_thrust_ratio"])
            if prev_thr is not None:
                self.assertGreater(s["mean_thrust_ratio"], prev_thr)
            prev_thr = s["mean_thrust_ratio"]
        # geometric flight performance is essentially payload independent when
        # the mass is compensated, because this mock has no thrust saturation
        # at 1.5 kg (max ratio ~0.94)
        self.assertLess(s["max_thrust_ratio"], 1.0)
        self.assertGreater(s["max_thrust_ratio"], 0.9)

    def test_without_payload_compensation_flight_fails(self):
        for mass in (0.5, 1.0, 1.5):
            with self.subTest(payload=mass):
                s, _ = run_mock_episode(
                    "sparse_pillars", "astar", payload_mass=mass, compensate_payload=False
                )
                self.assertFalse(s["success"])
                self.assertEqual(s["failure_reason"], "ground_contact")

    def test_overload_saturates_thrusters(self):
        s, _ = run_mock_episode("sparse_pillars", "astar", payload_mass=OVERLOAD_MASS)
        self.assertTrue(s["success"])
        self.assertGreaterEqual(s["max_thrust_ratio"], 0.999)

    def test_mission_timeout(self):
        world = build_scenario("sparse_pillars")
        planner = make_planner("astar", world, START_XY, GOAL_XY)
        cfg = MissionConfig(timeout=1.0)
        mission = Mission(world, START_XY, GOAL_XY, planner, cfg)
        # feed a stationary vehicle at cruise altitude -> timeout, not success
        for _ in range(150):
            mission.step((START_XY[0], START_XY[1], 1.2), (0.0, 0.0, 0.0), 0.01)
            if mission.status != "running":
                break
        self.assertEqual(mission.status, "failed")
        self.assertEqual(mission.failure_reason, "timeout")
        self.assertAlmostEqual(mission.time, 1.0, places=6)


if __name__ == "__main__":
    unittest.main()
