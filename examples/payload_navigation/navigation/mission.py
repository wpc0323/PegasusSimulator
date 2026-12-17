"""Mission state machine: takeoff, navigation, success/failure detection."""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

from config import (
    CRUISE_ALTITUDE,
    GOAL_TOLERANCE,
    HOLD_TIME,
    HOVER_SPEED_TOL,
    MISSION_TIMEOUT,
    SPAWN_HEIGHT,
)


@dataclass
class Reference:
    p_ref: Tuple[float, float, float]
    v_ref: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    a_ref: Tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass
class MissionConfig:
    cruise_altitude: float = CRUISE_ALTITUDE
    goal_tolerance: float = GOAL_TOLERANCE
    hover_speed_tol: float = HOVER_SPEED_TOL
    hold_time: float = HOLD_TIME
    timeout: float = MISSION_TIMEOUT
    check_collisions: bool = True
    min_altitude: float = 0.0  # ground contact check (z below this fails)


class Mission:
    """Runs the navigation mission for one episode.

    The caller feeds the current vehicle state at every control step and gets
    back the position/velocity reference to track.  Collision, out-of-bounds,
    timeout and success are evaluated here, and a trace for metrics is stored.
    """

    def __init__(
        self,
        world,
        start_xy,
        goal_xy,
        planner,
        config: Optional[MissionConfig] = None,
        record: bool = True,
    ) -> None:
        self.world = world
        self.start_xy = (float(start_xy[0]), float(start_xy[1]))
        self.goal_xy = (float(goal_xy[0]), float(goal_xy[1]))
        self.planner = planner
        self.config = config or MissionConfig()
        self.record = bool(record)
        self.planner = planner

        self.status = "running"      # running | succeeded | failed
        self.failure_reason: Optional[str] = None
        self.time = 0.0
        self.hold_timer = 0.0
        self.goal_time: Optional[float] = None
        self.trace: List[dict] = []

        self._hover_ref = Reference(
            (self.goal_xy[0], self.goal_xy[1], self.config.cruise_altitude)
        )
        self._current_ref = Reference(
            (self.start_xy[0], self.start_xy[1], self.config.cruise_altitude)
        )

    # ------------------------------------------------------------------
    def _record(self, pos, vel) -> None:
        if not self.record:
            return
        ref = self._current_ref
        self.trace.append(
            {
                "t": self.time,
                "x": pos[0],
                "y": pos[1],
                "z": pos[2],
                "vx": vel[0],
                "vy": vel[1],
                "vz": vel[2],
                "rx": ref.p_ref[0],
                "ry": ref.p_ref[1],
                "rz": ref.p_ref[2],
                "clearance": self.world.clearance(pos[0], pos[1]),
                "goal_dist": math.hypot(pos[0] - self.goal_xy[0], pos[1] - self.goal_xy[1]),
                "tr": None,
                "ac": None,
            }
        )

    def note_control(self, thrust_ratio: float, accel_cmd_norm: float) -> None:
        """Attach the controller effort of the latest step to the trace."""
        if self.trace:
            self.trace[-1]["tr"] = float(thrust_ratio)
            self.trace[-1]["ac"] = float(accel_cmd_norm)

    def _fail(self, reason: str) -> None:
        self.status = "failed"
        self.failure_reason = reason

    def step(self, position, velocity, dt: float) -> Reference:
        pos = (float(position[0]), float(position[1]), float(position[2]))
        vel = (float(velocity[0]), float(velocity[1]), float(velocity[2]))

        if self.status != "running":
            return self._hover_ref if self.status == "succeeded" else self._current_ref

        cfg = self.config
        self.time += dt

        if cfg.check_collisions:
            if not self.world.in_bounds(pos[0], pos[1]):
                self._fail("out_of_bounds")
            elif self.world.clearance(pos[0], pos[1]) < 0.0:
                self._fail("collision")
            elif pos[2] < cfg.min_altitude:
                self._fail("ground_contact")

        if self.status == "running" and self.time >= cfg.timeout:
            self._fail("timeout")

        if self.status == "running":
            pr = self.planner.reference((pos[0], pos[1]), (vel[0], vel[1]), self.time)
            self._current_ref = Reference(
                (pr.x, pr.y, cfg.cruise_altitude),
                (pr.vx, pr.vy, 0.0),
                (pr.ax, pr.ay, 0.0),
            )
            dg = math.hypot(pos[0] - self.goal_xy[0], pos[1] - self.goal_xy[1])
            speed = math.hypot(vel[0], vel[1])
            high_enough = abs(pos[2] - cfg.cruise_altitude) <= 0.35
            if dg <= cfg.goal_tolerance and speed <= cfg.hover_speed_tol and high_enough:
                self.hold_timer += dt
                if self.hold_timer >= cfg.hold_time:
                    self.status = "succeeded"
                    self.goal_time = self.time
            else:
                self.hold_timer = 0.0

        self._record(pos, vel)
        return self._current_ref

    # ------------------------------------------------------------------
    def summary(self) -> dict:
        from navigation.metrics import summarize_trace

        base = {
            "status": self.status,
            "success": self.status == "succeeded",
            "failure_reason": self.failure_reason,
            "planner": getattr(self.planner, "name", type(self.planner).__name__),
            "goal_time": self.goal_time,
        }
        try:
            info = self.planner.info()
        except Exception:  # pragma: no cover - defensive, info only
            info = {}
        base["planner_info"] = info
        base.update(
            summarize_trace(
                self.trace,
                start_xy=self.start_xy,
                goal_xy=self.goal_xy,
                elapsed=self.time,
                goal_time=self.goal_time,
            )
        )
        return base

    def add_meta(self, **meta) -> dict:
        s = self.summary()
        s.update(meta)
        return s
