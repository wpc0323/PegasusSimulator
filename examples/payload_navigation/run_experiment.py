#!/usr/bin/env python
"""Run one payload-carrying navigation episode inside Isaac Sim (Pegasus Simulator).

Examples (on the Ubuntu 22.04 + Isaac Sim 5.1 host, after installing Pegasus v5.1.0):
    isaac_run run_experiment.py --scenario sparse_pillars --planner astar --payload 1.0
    isaac_run run_experiment.py --scenario wall_corridor --planner apf --payload 0.5 --gui
    isaac_run run_experiment.py --scenario sparse_pillars --planner astar --payload 1.5 --no-compensate

The script writes one JSON summary per episode to results/episodes/.
"""
from __future__ import annotations

import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)


def parse_args(argv=None):
    p = argparse.ArgumentParser(description="Payload-carrying quadrotor navigation in Isaac Sim / Pegasus")
    p.add_argument("--scenario", choices=["sparse_pillars", "cluttered_pillars", "wall_corridor"],
                   default="sparse_pillars")
    p.add_argument("--planner", choices=["straight", "apf", "astar"], default="astar")
    p.add_argument("--payload", type=float, default=0.0, help="payload mass in kg")
    p.add_argument("--no-compensate", action="store_true",
                   help="ablation: controller ignores payload mass when converting accel to thrust")
    p.add_argument("--timeout", type=float, default=60.0, help="mission timeout in simulated seconds")
    p.add_argument("--gui", action="store_true", help="show the Isaac Sim viewport (default: headless)")
    p.add_argument("--no-props", action="store_true",
                   help="skip the decorative SimReady ground props (safety cones / cargo crates)")
    p.add_argument("--no-payload-visual", action="store_true",
                   help="do not attach the visible cargo box under the drone body")
    p.add_argument("--out-dir", default=os.path.join(HERE, "results", "episodes"))
    return p.parse_args(argv)


def _json_default(obj):
    # numpy scalars / arrays / tuples -> plain JSON types
    if hasattr(obj, "tolist"):
        return obj.tolist()
    if isinstance(obj, (tuple, set)):
        return list(obj)
    if hasattr(obj, "item"):
        return obj.item()
    return str(obj)


def main(argv=None):
    args = parse_args(argv)

    # ---- pure-Python project modules (safe to import before SimulationApp) ----
    from config import (
        ControllerParams,
        GOAL_XY,
        PLANNER_PARAMS,
        SPAWN_HEIGHT,
        START_XY,
        DRY_MASS,
    )
    from navigation.mission import Mission, MissionConfig
    from navigation.planners import make_planner
    from scenarios import build_scenario

    # ---- start Isaac Sim BEFORE importing omni / pegasus modules ----
    from isaacsim import SimulationApp

    headless = not args.gui
    simulation_app = SimulationApp({"headless": headless, "width": 1280, "height": 720})

    try:
        import omni.timeline
        from isaacsim.core.api.world import World
        from pegasus.simulator.params import ROBOTS
        from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface
        from pegasus.simulator.logic.vehicles.multirotor import MultirotorConfig
        from sim.payload_vehicle import PayloadMultirotor
        from sim.pegasus_backend import PayloadAwareController
        from sim.scene_builder import add_payload_visual, build_scene

        timeline = omni.timeline.get_timeline_interface()

        # Pegasus world (same bootstrapping sequence as examples/4_python_single_vehicle.py)
        pg = PegasusInterface()
        pg._world = World(**pg._world_settings)
        world = pg.world
        world.scene.add_default_ground_plane()

        # Obstacles + start/goal markers (+ SimReady decor: cones and crates)
        world2d = build_scene(world.stage, args.scenario, use_simready=not args.no_props)

        # Mission + planner (pure Python, independent of USD)
        planner = make_planner(args.planner, world2d, START_XY, GOAL_XY)
        mission = Mission(world2d, START_XY, GOAL_XY, planner, MissionConfig(timeout=float(args.timeout)))

        # Controller parameters carry the payload mass
        params = ControllerParams(
            payload_mass=float(args.payload),
            compensate_payload=not args.no_compensate,
        )
        controller = PayloadAwareController(mission=mission, params=params)

        # Spawn the Iris quadrotor with the payload-aware backend
        cfg = MultirotorConfig()
        cfg.backends = [controller]
        cfg.graphical_sensors = []
        cfg.graphs = []
        vehicle = PayloadMultirotor(
            stage_prefix="/World/quadrotor",
            usd_file=ROBOTS["Iris"],
            vehicle_id=0,
            init_pos=[float(START_XY[0]), float(START_XY[1]), float(SPAWN_HEIGHT)],
            init_orientation=[0.0, 0.0, 0.0, 1.0],
            config=cfg,
            payload_mass=float(args.payload),
            gravity=float(params.gravity),
        )

        # Visible cargo box under the vehicle body (pure visual, no physics APIs)
        payload_visual_path = None
        if not args.no_payload_visual:
            try:
                payload_visual_path = add_payload_visual(
                    world.stage, vehicle._stage_prefix + "/body", float(args.payload)
                )
            except Exception as exc:  # visual only, never block the flight
                import carb as _carb
                _carb.log_warn("payload visual skipped: %s" % exc)

        world.reset()
        timeline.play()

        # physics runs at 250 Hz (Pegasus px4 world settings); guard loop length
        max_steps = int((float(args.timeout) + 10.0) * 250.0)
        steps = 0
        while simulation_app.is_running():
            world.step(render=not headless)
            steps += 1
            if mission.status != "running":
                break
            if steps >= max_steps:
                break
        timeline.stop()

        summary = mission.summary()
        summary.update(
            {
                "scenario": args.scenario,
                "planner": args.planner,
                "payload_mass": float(args.payload),
                "compensate_payload": not args.no_compensate,
                "dry_mass": float(DRY_MASS),
                "total_mass": float(params.total_mass),
                "hover_thrust_ratio": float(params.hover_thrust_ratio),
                "timeout": float(args.timeout),
                "payload_visual": payload_visual_path,
                "simready_props": not args.no_props,
                "sim": "isaacsim",
                "sim_steps": int(steps),
            }
        )

        os.makedirs(args.out_dir, exist_ok=True)
        suffix = "_nocomp" if args.no_compensate else ""
        fname = "sim_%s_%s_p%.2f%s.json" % (args.scenario, args.planner, float(args.payload), suffix)
        out_path = os.path.join(args.out_dir, fname)
        with open(out_path, "w", encoding="utf-8") as f:
            json.dump(summary, f, indent=2, ensure_ascii=False, default=_json_default)

        print(
            "[payload_navigation] scenario=%s planner=%s payload=%.2f compensate=%s "
            "status=%s reason=%s time=%.2fs min_clearance=%.3fm"
            % (
                args.scenario, args.planner, float(args.payload), not args.no_compensate,
                summary["status"], summary["failure_reason"], summary["time_s"],
                summary["min_clearance"] if summary["min_clearance"] is not None else float("nan"),
            )
        )
        print("[payload_navigation] wrote", out_path)
    finally:
        simulation_app.close()


if __name__ == "__main__":
    main()
