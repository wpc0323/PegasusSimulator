"""Run one closed-loop episode on the offline mock dynamics."""
from __future__ import annotations

import math

from config import ControllerParams, GOAL_XY, SPAWN_HEIGHT, START_XY
from navigation.mock_sim import MockQuadrotor
from navigation.mission import Mission, MissionConfig
from navigation.planners import make_planner
from scenarios import build_scenario


def run_mock_episode(
    scenario_name: str,
    planner_name: str,
    payload_mass: float = 0.0,
    compensate_payload: bool = True,
    dt: float = 0.01,
    mission_config: MissionConfig | None = None,
    controller_overrides: dict | None = None,
):
    """Returns (summary dict, Mission object)."""
    world = build_scenario(scenario_name)
    planner = make_planner(planner_name, world, START_XY, GOAL_XY)
    cfg = mission_config or MissionConfig()
    mission = Mission(world, START_XY, GOAL_XY, planner, cfg)

    overrides = dict(controller_overrides or {})
    params = ControllerParams(
        payload_mass=float(payload_mass),
        compensate_payload=bool(compensate_payload),
        **overrides,
    )
    sim = MockQuadrotor((START_XY[0], START_XY[1], SPAWN_HEIGHT), params, dt)

    max_steps = int((cfg.timeout + 2.0) / dt)
    steps = 0
    while mission.status == "running" and steps < max_steps:
        ref = mission.step(sim.p, sim.v, dt)
        out = sim.step(ref)
        a = out["accel_cmd"]
        mission.note_control(out["thrust_ratio"], math.sqrt(a[0] ** 2 + a[1] ** 2 + a[2] ** 2))
        steps += 1

    summary = mission.summary()
    summary.update(
        {
            "scenario": scenario_name,
            "planner": planner_name,
            "payload_mass": float(payload_mass),
            "compensate_payload": bool(compensate_payload),
            "dry_mass": params.dry_mass,
            "total_mass": params.total_mass,
            "hover_thrust_ratio": params.hover_thrust_ratio,
            "steps": steps,
            "sim": "mock",
        }
    )
    return summary, mission
