"""Central configuration for the payload-carrying quadrotor navigation project.

All numbers here are plain Python so the module can be imported both inside
Isaac Sim (Pegasus Simulator) and by the offline test tools.

Physical constants follow Pegasus Simulator defaults:
  * Iris airframe mass: 1.5 kg (same value used in examples/utils/nonlinear_controller.py)
  * QuadraticThrustCurve defaults: rotor_constant = 8.54858e-6, max rotor velocity = 1100 rad/s
    -> max total thrust = 4 * 8.54858e-6 * 1100**2 = 41.375 N
"""
from __future__ import annotations

from dataclasses import dataclass

# ---------------------------------------------------------------------------
# Environment / mission geometry (ENU, metres)
# ---------------------------------------------------------------------------
ARENA_BOUNDS = (-0.5, 10.5, -5.0, 5.0)  # min_x, max_x, min_y, max_y
START_XY = (0.8, 0.0)
GOAL_XY = (9.2, 0.0)
CRUISE_ALTITUDE = 1.2
SPAWN_HEIGHT = 0.07
ROBOT_RADIUS = 0.35
OBSTACLE_HEIGHT = 3.0

# ---------------------------------------------------------------------------
# Vehicle / payload
# ---------------------------------------------------------------------------
DRY_MASS = 1.5            # kg, Iris airframe
PAYLOAD_MASSES = (0.0, 0.5, 1.0, 1.5)  # kg, carried cargo box (project spec)
OVERLOAD_MASS = 2.0       # kg, optional stress-test mass (not in the main matrix)
GRAVITY = 9.81
MAX_TOTAL_THRUST = 41.375  # N

# ---------------------------------------------------------------------------
# Mission
# ---------------------------------------------------------------------------
MISSION_TIMEOUT = 60.0    # s of simulated time
GOAL_TOLERANCE = 0.30     # m, horizontal distance to goal
HOVER_SPEED_TOL = 0.50    # m/s
HOLD_TIME = 0.50          # s that success conditions must hold

# ---------------------------------------------------------------------------
# Controller gains (shared by the mock simulator and the Pegasus backend)
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class ControllerParams:
    """Parameters of the cascaded position controller and of the vehicle model.

    The same instance is consumed by:
      * navigation.control.compute_accel_command (pure Python, mock dynamics)
      * sim.pegasus_backend.PayloadAwareController (numpy, Isaac Sim)
    """
    kp: float = 5.5                     # position error -> acceleration [1/s^2]
    kd: float = 4.2                     # velocity error -> acceleration [1/s]
    xy_accel_limit: float = 4.5         # m/s^2, horizontal command saturation
    up_accel_limit: float = 3.0         # m/s^2
    down_accel_limit: float = 2.5       # m/s^2
    gravity: float = GRAVITY
    max_total_thrust: float = MAX_TOTAL_THRUST
    dry_mass: float = DRY_MASS
    payload_mass: float = 0.0
    compensate_payload: bool = True     # if False the controller uses dry mass only
    tilt_limit_deg: float = 30.0        # mock vehicle attitude limit
    rotor_tau: float = 0.06             # s, first-order thrust/motor lag (mock)
    drag_coeff: float = 0.25            # N/(m/s), linear drag (mock)

    @property
    def total_mass(self) -> float:
        return self.dry_mass + self.payload_mass

    @property
    def control_mass(self) -> float:
        """Mass the controller assumes when converting acceleration to thrust."""
        return self.dry_mass + (self.payload_mass if self.compensate_payload else 0.0)

    @property
    def hover_thrust_ratio(self) -> float:
        """Fraction of the maximum total thrust needed to hover (true mass)."""
        return self.total_mass * self.gravity / self.max_total_thrust


# ---------------------------------------------------------------------------
# Visual payload box (pure visual prim under /body, no physics APIs)
# ---------------------------------------------------------------------------
def payload_visual_dims(payload_mass: float):
    """Half extents [m] of the visible cargo box for a given payload mass.

    Returns None when there is no payload (box is hidden / not spawned).
    Dimensions grow with mass so heavier loads are visibly larger.
    """
    m = float(payload_mass)
    if m <= 0.0:
        return None
    m = min(m, 2.5)  # cap overload visual growth
    return (0.155 + 0.022 * m, 0.105 + 0.016 * m, 0.075 + 0.012 * m)


# ---------------------------------------------------------------------------
# Experiment matrix
# ---------------------------------------------------------------------------
SCENARIOS = ("sparse_pillars", "cluttered_pillars", "wall_corridor")
PLANNERS = ("straight", "apf", "astar")

# Scenario-specific configuration overrides for the planners
PLANNER_PARAMS = {
    "straight": {},
    "apf": {
        "k_att": 1.0,
        "v_max": 0.7,
        "d0": 2.2,
        "k_rep": 1.2,
        "k_tan": 0.4,
        "lookahead": 0.3,
    },
    "astar": {
        "grid_res": 0.10,
        "margin": 0.35,
        "lookahead": 0.75,
    },
}
