"""Lightweight closed-loop quadrotor model for offline validation.

This is NOT a replacement for Isaac Sim / Pegasus.  It is a point-mass model
with first-order thrust lag, total-thrust saturation, tilt saturation and
linear drag.  It lets the navigation stack, the controller law and the whole
experiment pipeline be tested without a GPU / Isaac Sim installation, and it
reproduces the two payload effects that matter in the Pegasus backend:

  * payload weight is carried only if the controller converts acceleration
    with the correct total mass (compensate_payload=False makes it sag);
  * payload reduces the thrust-to-weight margin, so heavy loads saturate the
    thrusters earlier when aggressive commands are tracked.
"""
from __future__ import annotations

import math

from config import ControllerParams
from navigation.control import compute_accel_command


class MockQuadrotor:
    def __init__(self, start_pos, params: ControllerParams, dt: float = 0.01):
        self.p = [float(start_pos[0]), float(start_pos[1]), float(start_pos[2])]
        self.v = [0.0, 0.0, 0.0]
        self.dt = float(dt)
        self.params = params
        # Start in a trimmed hover so the episode begins smoothly.
        self.f = [0.0, 0.0, params.total_mass * params.gravity]
        self.saturated = False

    def step(self, ref) -> dict:
        prm = self.params
        dt = self.dt
        a_cmd = compute_accel_command(self.p, self.v, ref, prm)

        # Desired thrust vector in the inertial frame: F = m_ctrl * (a_cmd + g*ez)
        m_ctrl = prm.control_mass
        f_des = [
            m_ctrl * a_cmd[0],
            m_ctrl * a_cmd[1],
            m_ctrl * (a_cmd[2] + prm.gravity),
        ]

        # First-order motor/thrust lag
        blend = min(1.0, dt / max(prm.rotor_tau, 1e-6))
        f = [self.f[i] + (f_des[i] - self.f[i]) * blend for i in range(3)]

        saturated = False
        # Tilt limit: horizontal thrust <= tan(tilt_max) * vertical thrust
        if f[2] <= 1e-3:
            f = [0.0, 0.0, 1e-3]
            saturated = True
        else:
            tilt_max = math.tan(math.radians(prm.tilt_limit_deg))
            h = math.hypot(f[0], f[1])
            h_lim = tilt_max * f[2]
            if h > h_lim:
                s = h_lim / h
                f[0] *= s
                f[1] *= s
                saturated = True

        # Total thrust saturation
        T = math.sqrt(f[0] ** 2 + f[1] ** 2 + f[2] ** 2)
        if T > prm.max_total_thrust:
            s = prm.max_total_thrust / T
            f = [c * s for c in f]
            T = prm.max_total_thrust
            saturated = True
        self.f = f
        self.saturated = saturated

        m_true = prm.total_mass
        a = [
            f[0] / m_true - prm.drag_coeff * self.v[0] / m_true,
            f[1] / m_true - prm.drag_coeff * self.v[1] / m_true,
            f[2] / m_true - prm.gravity - prm.drag_coeff * self.v[2] / m_true,
        ]
        self.v = [self.v[i] + a[i] * dt for i in range(3)]
        self.p = [self.p[i] + self.v[i] * dt for i in range(3)]
        return {
            "accel_cmd": a_cmd,
            "thrust_ratio": T / prm.max_total_thrust,
            "saturated": saturated,
        }
