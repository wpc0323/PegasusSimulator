"""Pure-Python acceleration-level position controller.

The geometric/attitude inner loop lives in sim/pegasus_backend.py (Isaac Sim);
this module contains the outer translational law so that the mock simulator
and unit tests can exercise the exact same gains and saturations.
"""
from __future__ import annotations

import math

from config import ControllerParams


def compute_accel_command(pos, vel, ref, params: ControllerParams):
    """Return the desired acceleration command [m/s^2] in the ENU inertial frame.

    a_cmd = kp * (p_ref - p) + kd * (v_ref - v) + a_ref
    followed by horizontal / vertical saturation from ControllerParams.
    """
    ex = ref.p_ref[0] - pos[0]
    ey = ref.p_ref[1] - pos[1]
    ez = ref.p_ref[2] - pos[2]
    dvx = ref.v_ref[0] - vel[0]
    dvy = ref.v_ref[1] - vel[1]
    dvz = ref.v_ref[2] - vel[2]

    ax = params.kp * ex + params.kd * dvx + ref.a_ref[0]
    ay = params.kp * ey + params.kd * dvy + ref.a_ref[1]
    az = params.kp * ez + params.kd * dvz + ref.a_ref[2]

    h = math.hypot(ax, ay)
    if h > params.xy_accel_limit and h > 1e-12:
        s = params.xy_accel_limit / h
        ax *= s
        ay *= s
    if az > params.up_accel_limit:
        az = params.up_accel_limit
    elif az < -params.down_accel_limit:
        az = -params.down_accel_limit
    return (ax, ay, az)
