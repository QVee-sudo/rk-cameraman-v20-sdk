"""Engine-independent P3 posture and longitudinal balance policy."""
import math

import numpy as np
from scipy.spatial.transform import Rotation

from .control_api import State
from .vmc import Support, kinematics


class MidLegBalance:
    def __init__(self, legs, inertials, theta_eq, gain, normal_force, gimbal_feedforward):
        self.legs = legs
        self.inertials = inertials
        self.theta_eq = float(theta_eq)
        self.gain = np.asarray(gain, dtype=float).reshape(4)
        self.normal_force = normal_force
        self.gimbal_feedforward = gimbal_feedforward
        self.nominal_q = {f"{s}_hip_joint": math.radians(45.-leg.cad_zero_deg) for s, leg in legs.items()}
        self.support = Support()

    def _observe(self, state: State):
        base = state.base
        attitude = Rotation.from_quat(base.world_quaternion_wxyz, scalar_first=True).as_matrix()
        centers, local_rates = [], []
        for side, leg in self.legs.items():
            hip = state.joint(f"{side}_hip_joint")
            position, jac, _ = kinematics(leg, hip.position_rad)
            centers.append(position)
            local_rates.append(jac * hip.velocity_rad_s)
        arm = attitude @ np.mean(centers, axis=0)
        omega = np.asarray(base.world_angular_velocity_rad_s)
        position = np.asarray(base.world_position_m) + arm
        velocity = (np.asarray(base.world_linear_velocity_m_s) + np.cross(omega, arm)
                    + attitude @ np.mean(local_rates, axis=0))
        forward = attitude[:, 0]
        horizontal = np.linalg.norm(forward[:2])
        pitch = math.atan2(-forward[2], horizontal)
        pitch_rate = -np.cross(omega, forward)[2] / horizontal
        return np.array([position[0], velocity[0], pitch-self.theta_eq, pitch_rate]), attitude

    def axle_x(self, state: State):
        return float(self._observe(state)[0][0])

    def command(self, state: State, axle_origin_m: float):
        estimate, attitude = self._observe(state)
        estimate[0] -= axle_origin_m
        wheel_torque = float(-self.gain @ estimate)/2.
        effort = {f"{s}_wheel_joint": wheel_torque for s in self.legs}
        support, forces = self._support_effort(state, attitude)
        effort.update(support)
        return effort, estimate, forces

    def _support_effort(self, state, attitude):
        effort = {}
        forces = {}
        for side, leg in self.legs.items():
            name = f"{side}_hip_joint"
            hip = state.joint(name)
            effort[name], forces[side] = self.support.hip_torque(
                leg, side, self.inertials, hip.position_rad, hip.velocity_rad_s,
                self.nominal_q[name], self.normal_force[side], attitude[2, :],
            )
        for name, baseline in self.gimbal_feedforward.items():
            gimbal = state.joint(name)
            effort[name] = baseline - 2.*gimbal.position_rad - .05*gimbal.velocity_rad_s
        return effort, forces
