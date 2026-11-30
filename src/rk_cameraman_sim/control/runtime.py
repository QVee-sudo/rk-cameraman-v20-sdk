"""Sensor-to-torque control session shared by MuJoCo and the HIL worker."""
import json
import math
from dataclasses import replace
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from .balance import MidLegBalance
from .braking import AssistedBrake
from .four_bar import load_legs
from .motion import MotionController, WHEELS, acceleration_trim, clip, heading_frame, heading_kinematics
from .recovery import FallRecovery
from .sensor_state import SensorOdometry
from ..types import JointReading, MotionCommand, Observation, Odometry, Pose


ASSETS = Path(__file__).resolve().parents[1]/"assets"
ROBOT = ASSETS/"robot"
DYNAMICS = ROBOT/"config/dynamics.yaml"


class ControlRuntime:
    """Use the adapter's sampled state and yield one torque command per control tick."""

    def _configure_control(self, profile_name, feedback, timeout_s, braking, recovery):
        self.feedback, self.braking = feedback, braking
        self.profile = json.loads((ASSETS/"profiles/default.json").read_text())
        self._drive = dict(self.profile["world_profiles"][profile_name])
        self.control_hz = self.profile["control_hz"]
        self.physics_hz = self.profile["physics_hz"]
        self._substeps = self.physics_hz//self.control_hz
        self._timeout_ticks = max(1, math.ceil(timeout_s*self.control_hz))
        self._dynamics = yaml.safe_load(DYNAMICS.read_text())
        self._turn_limits = None
        self._legs = load_legs(ROBOT)
        self._wheel_radius = self._dynamics["wheel_ground_contact"]["wheel_geometry"]["radius_m"]
        self._postures = np.array(sorted((float(angle), math.radians(pitch))
                                       for angle, pitch in self.profile["posture_pitch_deg"].items()))
        self._trim = acceleration_trim(self.profile["analytic"])
        self._recovery = FallRecovery(self) if recovery == "experimental" else None

    @property
    def time_s(self):
        return self._state.step_index/self.physics_hz

    @property
    def observation(self):
        return self._observation

    @property
    def recovery_phase(self):
        return self._recovery.phase if self._recovery is not None else "off"

    @property
    def recovery_reason(self):
        return self._recovery.reason if self._recovery is not None else None

    def _reset_control(self):
        self._estimator = SensorOdometry(self._legs, self._wheel_radius, self.profile["attitude_time_s"])
        self._sample()
        self._origin_xy = np.asarray(self._sensor_state.base.world_position_m[:2])
        _, self._origin_yaw, _ = heading_frame(self._sensor_state)
        self._odom_from_initial = Rotation.from_euler("z", -self._origin_yaw)

        equilibrium = self.profile["equilibrium"]
        gimbal_torque = {name: equilibrium["hold_torque_nm"][name]
                         for name in ("gimbal_yaw_joint", "gimbal_pitch_joint")}
        policy = MidLegBalance(self._legs, self._dynamics["link_inertial"],
                               math.radians(equilibrium["pitch_deg"]), self.profile["K"],
                               equilibrium["normal_force_n"], gimbal_torque)
        wheel_cap = min(self._torque_caps[name] for name in WHEELS)
        brake = AssistedBrake(self.profile["analytic"]) if self.braking == "assisted" else None
        self._controller = MotionController(policy, self._postures, wheel_cap, 1/self.control_hz,
                                            self.profile["gimbal_pitch_kd_nm_per_rad_s"], self._trim,
                                            self._turn_limits, brake=brake)
        for field, value in self._drive.items():
            setattr(self._controller.ref, field, value)
        self._cycle = 0
        self._command = MotionCommand()
        self.stop()
        if self._recovery is not None:
            self._recovery.reset()
        self._observation = self._observe({})
        return self._observation

    def _sample(self):
        self._sensor_state = self._estimator.update(self._read_frame())

    def _observe(self, reference):
        base = self._sensor_state.base
        orientation = Rotation.from_quat(base.world_quaternion_wxyz, scalar_first=True)
        x, y, z = base.world_position_m
        position = self._odom_from_initial.apply((x-self._origin_xy[0], y-self._origin_xy[1], z))
        yaw, yaw_rate = heading_kinematics(orientation, base.world_angular_velocity_rad_s)
        heading = math.remainder(yaw-self._origin_yaw, math.tau)
        forward, left, _ = Rotation.from_euler("z", -yaw).apply(base.world_linear_velocity_m_s)
        odometry = Odometry(self.time_s, float(position[0]), float(position[1]), heading,
                            float(forward), float(left), yaw_rate)
        base_in_odom = Pose(tuple(position), tuple((self._odom_from_initial*orientation).as_quat(scalar_first=True)))
        joints = tuple(JointReading(joint.name, joint.position_rad, joint.velocity_rad_s)
                       for joint in self._sensor_state.joints)
        return Observation(self._state.step_index, self.time_s, odometry, base_in_odom, self._sensor_state.imu,
                           joints, self._command, reference.get("speed_ref", 0.),
                           reference.get("yaw_rate_ref", 0.), self._state.guards)

    def _control_step(self, command, *, release_neutral=True):
        if self._recovery is not None:
            return (yield from self._recovery.step(command, release_neutral=release_neutral))
        return (yield from self._step_motion(command))

    def _advance(self, torque):
        # The caller applies this effort and refreshes the physical sensor frame before resuming.
        yield torque
        self._cycle += 1

    def _fast_gimbal_command(self, command):
        setpoints = self._controller.gimbal_setpoints
        angles = (command.gimbal_yaw_rad, command.gimbal_pitch_rad)
        for i, (angle, limit, slew) in enumerate(zip(angles, (.35, .12), (1.2, .45))):
            setpoints[i] += clip(clip(angle, limit)-setpoints[i], slew/self.control_hz)
        return replace(command, gimbal_yaw_rad=setpoints[0], gimbal_pitch_rad=setpoints[1])

    def _step_motion(self, command):
        if command is not None:
            self._command, self._last_command = command, self._cycle
        elif self._cycle-self._last_command >= self._timeout_ticks:
            self.stop()
        feedback = self._sensor_state if self.feedback == "sensor" else self._state
        cmd = self._command
        torque, reference = self._controller.command(feedback, cmd.speed_m_s, cmd.yaw_rate_rad_s, cmd.hip_deg,
                                                     level_roll=cmd.level_roll,
                                                     gimbal=(cmd.gimbal_yaw_rad, cmd.gimbal_pitch_rad))
        yield from self._advance(torque)
        self._sample()
        self._observation = self._observe(reference)
        return self._observation

    def stop(self):
        """Request a controlled stop. The simulation moves on subsequent ticks."""
        self._command = replace(self._command, speed_m_s=0., yaw_rate_rad_s=0.)
        self._last_command = self._cycle
