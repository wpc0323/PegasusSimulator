"""Pegasus control backend for the payload-carrying quadrotor.

Outer loop  : acceleration command from config.ControllerParams (same law as
              navigation/control.py used by the offline mock)
Inner loop  : geometric SO(3) attitude controller (same structure as
              examples/utils/nonlinear_controller.py), allocating thrust and
              body torques to the four rotor speeds through Pegasus'
              vehicle.force_and_torques_to_velocities().
Mission     : navigation.mission.Mission produces the position / velocity
              reference every physics step and records metrics.
"""
from __future__ import annotations

import math

import numpy as np
from scipy.spatial.transform import Rotation

from pegasus.simulator.logic.backends.backend import Backend
from pegasus.simulator.logic.state import State


class PayloadAwareController(Backend):
    def __init__(
        self,
        mission,
        params,
        yaw_ref: float = 0.0,
        kr=(2.5, 2.5, 1.5),
        kw=(0.6, 0.6, 0.4),
    ):
        super().__init__(None)
        self.mission = mission
        self.params = params
        self.yaw_ref = float(yaw_ref)
        self._kr = np.diag(np.asarray(kr, dtype=float))
        self._kw = np.diag(np.asarray(kw, dtype=float))

        self.input_ref = [0.0, 0.0, 0.0, 0.0]
        self._received_state = False
        self._p = np.zeros(3)
        self._v = np.zeros(3)
        self._w = np.zeros(3)
        self._R = Rotation.identity()

    # -- Backend callbacks -------------------------------------------------
    def start(self):
        pass

    def stop(self):
        pass

    def reset(self):
        self._received_state = False
        self.input_ref = [0.0, 0.0, 0.0, 0.0]

    def update_sensor(self, sensor_type: str, data):
        pass

    def update_graphical_sensor(self, sensor_type: str, data):
        pass

    def update_state(self, state: State):
        self._p = np.asarray(state.position, dtype=float).copy()
        self._v = np.asarray(state.linear_velocity, dtype=float).copy()
        self._w = np.asarray(state.angular_velocity, dtype=float).copy()
        self._R = Rotation.from_quat(state.attitude)
        self._received_state = True

    def input_reference(self):
        return self.input_ref

    # -- control law -------------------------------------------------------
    def _compute_accel(self, ref):
        prm = self.params
        p_ref = np.asarray(ref.p_ref, dtype=float)
        v_ref = np.asarray(ref.v_ref, dtype=float)
        a_ref = np.asarray(ref.a_ref, dtype=float)
        a = prm.kp * (p_ref - self._p) + prm.kd * (v_ref - self._v) + a_ref
        h = math.hypot(float(a[0]), float(a[1]))
        if h > prm.xy_accel_limit and h > 1e-12:
            s = prm.xy_accel_limit / h
            a[0] *= s
            a[1] *= s
        a[2] = max(-prm.down_accel_limit, min(prm.up_accel_limit, float(a[2])))
        return a

    @staticmethod
    def _vee(S):
        return np.array([-S[1, 2], S[0, 2], -S[0, 1]])

    def update(self, dt: float):
        if not self._received_state:
            return
        prm = self.params

        # 1) mission state machine -> reference (and success / collision / timeout)
        ref = self.mission.step(self._p, self._v, dt)

        # 2) outer translational loop (identical gains to the offline mock)
        a_cmd = self._compute_accel(ref)

        # 3) thrust vector demand; payload is compensated through control_mass
        m_ctrl = prm.control_mass
        F_des = m_ctrl * (a_cmd + np.array([0.0, 0.0, prm.gravity]))
        nF = float(np.linalg.norm(F_des))
        if nF < 1e-6:
            F_des = np.array([0.0, 0.0, m_ctrl * prm.gravity])
            nF = float(np.linalg.norm(F_des))

        R = self._R.as_matrix()
        Z_B = R[:, 2]
        u_1 = max(float(F_des @ Z_B), 0.0)

        # 4) desired attitude from thrust direction + zero yaw-rate heading
        Z_b_des = F_des / nF
        X_c_des = np.array([math.cos(self.yaw_ref), math.sin(self.yaw_ref), 0.0])
        Y_b_des = np.cross(Z_b_des, X_c_des)
        nY = float(np.linalg.norm(Y_b_des))
        if nY < 1e-6:
            X_c_des = np.array(
                [math.cos(self.yaw_ref + 0.5 * math.pi), math.sin(self.yaw_ref + 0.5 * math.pi), 0.0]
            )
            Y_b_des = np.cross(Z_b_des, X_c_des)
            nY = float(np.linalg.norm(Y_b_des))
        Y_b_des = Y_b_des / nY
        X_b_des = np.cross(Y_b_des, Z_b_des)
        R_des = np.column_stack((X_b_des, Y_b_des, Z_b_des))

        # 5) attitude error and body torque -> rotor speed references
        e_R = 0.5 * self._vee(R_des.T @ R - R.T @ R_des)
        tau = -(self._kr @ e_R) - (self._kw @ self._w)
        if self.vehicle is not None:
            self.input_ref = self.vehicle.force_and_torques_to_velocities(u_1, tau)

        # 6) attach effort to the mission trace
        self.mission.note_control(nF / prm.max_total_thrust, float(np.linalg.norm(a_cmd)))
