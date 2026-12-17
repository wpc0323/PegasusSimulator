"""Multirotor with a point-mass payload modelled as an extra inertial force.

Physics model
-------------
The Iris airframe mass in the USD asset is unchanged.  At every physics step
the payload weight ``m_p * g`` (expressed in the body FLU frame) is applied at
the ``/body`` rigid body, i.e. the payload is treated as a rigidly attached
point mass at the centre of mass.  The controller therefore has to convert its
acceleration command to thrust with ``m_total = m_dry + m_p``; otherwise the
vehicle cannot hold altitude (this is the "compensation off" ablation).
"""
from __future__ import annotations

import carb
import numpy as np
from scipy.spatial.transform import Rotation

from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig


class PayloadMultirotor(Multirotor):
    def __init__(
        self,
        stage_prefix: str = "/World/quadrotor",
        usd_file: str = "",
        vehicle_id: int = 0,
        init_pos=None,
        init_orientation=None,
        config=None,
        payload_mass: float = 0.0,
        gravity: float = 9.81,
    ):
        self.payload_mass = float(payload_mass)
        self._gravity = float(gravity)
        if init_pos is None:
            init_pos = [0.0, 0.0, 0.07]
        if init_orientation is None:
            init_orientation = [0.0, 0.0, 0.0, 1.0]
        if config is None:
            config = MultirotorConfig()
        super().__init__(
            stage_prefix=stage_prefix,
            usd_file=usd_file,
            vehicle_id=vehicle_id,
            init_pos=init_pos,
            init_orientation=init_orientation,
            config=config,
        )

    def update(self, dt: float):
        # Rotor forces, drag, thruster model and backend update
        super().update(dt)
        if self.payload_mass <= 0.0:
            return
        try:
            attitude = self._state.attitude  # [qx, qy, qz, qw], FLU <- ENU
            R = Rotation.from_quat(attitude)
            f_inertial = np.array([0.0, 0.0, -self.payload_mass * self._gravity])
            f_body = R.inv().apply(f_inertial)
            self.apply_force(
                [float(f_body[0]), float(f_body[1]), float(f_body[2])],
                body_part="/body",
            )
        except Exception as exc:  # do not kill the physics thread
            carb.log_warn("PayloadMultirotor: failed to apply payload weight: %s" % exc)
