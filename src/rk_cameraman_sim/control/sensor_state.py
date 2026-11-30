"""IMU complementary attitude and planar encoder odometry for V20."""
from dataclasses import dataclass, replace
import math

import numpy as np
from scipy.spatial.transform import Rotation

from .control_api import BaseState, ImuState, JOINT_NAMES, JointState, State
from .vmc import differential

UP = np.array([0., 0., 1.])
GRAVITY = 9.81


class PlanarOdometryError(ValueError):
    """The wheel-axis attitude does not support the planar rolling model."""


@dataclass(frozen=True)
class SensorFrame:
    step_index: int
    time_s: float
    joints: tuple[JointState, ...]
    imu: ImuState

    def joint(self, name: str) -> JointState:
        return self.joints[JOINT_NAMES.index(name)]


def leg_motion(legs, frame: SensorFrame, radius):
    """Mean wheel-center geometry, relative velocity, and signed rolling speed."""
    centers, rates, speed = [], [], []
    for side, leg in legs.items():
        hip = frame.joint(f"{side}_hip_joint")
        wheel = frame.joint(f"{side}_wheel_joint")
        _, _, _, _, center, dw_xz, _, d_shin = differential(leg, hip.position_rad)
        centers.append(center)
        rates.append(np.array([dw_xz[0], 0., dw_xz[1]]) * hip.velocity_rad_s)
        # Both wheel axes are +Y. The encoder turns relative to the shin.
        speed.append(radius * (wheel.velocity_rad_s + d_shin * hip.velocity_rad_s
                               + frame.imu.angular_velocity_rad_s[1]))
    return np.mean(centers, axis=0), np.mean(rates, axis=0), float(np.mean(speed))


def attitude_from_up(up, yaw):
    roll = math.atan2(up[1], up[2])
    pitch = math.atan2(-up[0], np.linalg.norm(up[1:]))
    return Rotation.from_euler("xyz", [roll, pitch, yaw])


def rolling_velocity(orientation, speed):
    axis = orientation.as_matrix()[:, 1]
    tangent = np.cross(axis, UP)
    norm = np.linalg.norm(tangent)
    if norm < .1:
        raise PlanarOdometryError("Wheel axis too steep for planar odometry")
    return speed * tangent / norm


class SensorOdometry:
    """Produce the existing policy State from an IMU and joint-only sample."""

    def __init__(self, legs, radius, attitude_time_s=2.):
        self.legs, self.radius = legs, radius
        self.attitude_time_s = attitude_time_s
        self.orientation = Rotation.identity()
        self.axle_position = np.array([0., 0., radius])
        self.aligned = False
        self.first_aligned_s = None
        self.corrections = 0
        self.previous = None

    def _velocity(self, rotation, speed, arm, relative, gyro):
        axle_world = rolling_velocity(rotation, speed)
        world_omega = rotation.apply(gyro)
        world_arm = rotation.apply(arm)
        base_world = axle_world - np.cross(world_omega, world_arm) - rotation.apply(relative)
        return axle_world, base_world, world_arm, world_omega

    def _fuse_gravity(self, predicted, candidate, time_s, dt):
        norm = np.linalg.norm(candidate)
        if not .85*GRAVITY <= norm <= 1.15*GRAVITY:
            return predicted
        measured_up = candidate/norm
        expected_up = predicted.inv().apply(UP)
        if measured_up @ expected_up < math.cos(math.radians(12.)):
            return predicted
        if not self.aligned:
            forward = predicted.as_matrix()[:, 0]
            self.aligned = True
            self.first_aligned_s = time_s
            return attitude_from_up(measured_up, math.atan2(forward[1], forward[0]))
        correction = (1-math.exp(-dt/self.attitude_time_s)) * np.cross(measured_up, expected_up)
        self.corrections += 1
        return predicted * Rotation.from_rotvec(correction)

    def update(self, sensors: SensorFrame) -> State:
        gyro = np.asarray(sensors.imu.angular_velocity_rad_s)
        specific = np.asarray(sensors.imu.specific_force_m_s2)
        arm, relative, speed = leg_motion(self.legs, sensors, self.radius)
        previous = self.previous
        if previous is None:
            dt = 0.
            candidate = specific if np.linalg.norm(gyro) < .1 and abs(speed) < .02 else np.zeros(3)
            orientation = self._fuse_gravity(self.orientation, candidate, sensors.time_s, dt)
        else:
            time_s, last_gyro, last_specific, last_axle, last_base = previous
            dt = sensors.time_s - time_s
            if dt <= 0.:
                raise ValueError("Sensor clock must strictly increase")
            predicted = self.orientation * Rotation.from_rotvec(dt*.5*(last_gyro+gyro))
            _, predict_base, _, _ = self._velocity(predicted, speed, arm, relative, gyro)
            # Match midpoint specific force to the causal two-sample derivative of
            # the rolling-based base velocity. Both use the same orientation frame.
            specific_mid = .5*(specific + predicted.inv().apply(self.orientation.apply(last_specific)))
            candidate = specific_mid - predicted.inv().apply((predict_base-last_base)/dt)
            orientation = self._fuse_gravity(predicted, candidate, sensors.time_s, dt)
        axle, base, world_arm, omega = self._velocity(orientation, speed, arm, relative, gyro)
        if previous is not None:
            self.axle_position += .5*dt*(last_axle+axle)
        self.orientation = orientation
        self.previous = (sensors.time_s, gyro, specific, axle, base)
        return State(sensors.step_index, sensors.time_s, sensors.joints,
                     BaseState(tuple(self.axle_position-world_arm),
                               tuple(orientation.as_quat(scalar_first=True)), tuple(base), tuple(omega)),
                     sensors.imu)


class TurnOdometry:
    """Optional flat-ground navigation output for the V20 cylinder tire model."""

    def __init__(self, tire_width_m):
        self.half_width_m = .5*tire_width_m
        self.previous_time_s = None
        self.previous_delta_m_s = np.zeros(3)
        self.offset_m = np.zeros(3)
        self.axle_position = None
        self.axle_velocity = None

    def update(self, state, axle_position, axle_velocity):
        attitude = Rotation.from_quat(state.base.world_quaternion_wxyz, scalar_first=True)
        forward = attitude.as_matrix()[:, 0]
        horizontal = np.hypot(forward[0], forward[1])
        delta = np.zeros(3)
        if horizontal > 1e-6:
            deriv = np.cross(state.base.world_angular_velocity_rad_s, forward)
            yaw_rate = (forward[0]*deriv[1]-forward[1]*deriv[0])/(horizontal*horizontal)
            direction = np.array([forward[0], forward[1], 0.])/horizontal
            speed = float(axle_velocity @ direction)
            # Lateral loading shifts the effective tire contact across the tread.
            # The calibrated band leaves straight travel and spins uncorrected.
            lateral_accel = abs(speed*yaw_rate)
            contact_fraction = min(1., max(0., (lateral_accel-.18)/(.54-.18)))
            speed_delta = -math.copysign(self.half_width_m*abs(yaw_rate)*contact_fraction, speed)
            delta = speed_delta*direction
        if self.previous_time_s is not None:
            dt = state.time_s-self.previous_time_s
            if dt <= 0.:
                raise ValueError("Odometry clock must strictly increase")
            self.offset_m += .5*dt*(self.previous_delta_m_s+delta)
        self.previous_time_s = state.time_s
        self.previous_delta_m_s = delta
        self.axle_position = axle_position+self.offset_m
        self.axle_velocity = axle_velocity+delta
        return replace(state, base=replace(
            state.base, world_position_m=tuple(np.asarray(state.base.world_position_m)+self.offset_m),
            world_linear_velocity_m_s=tuple(np.asarray(state.base.world_linear_velocity_m_s)+delta)))
