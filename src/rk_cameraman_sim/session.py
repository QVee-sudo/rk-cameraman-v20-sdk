"""Synchronous high-level simulation with V20's accepted controller."""
import json
import math
from dataclasses import replace
from types import MappingProxyType

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from .control.balance import MidLegBalance
from .control.braking import AssistedBrake
from .control.four_bar import load_legs
from .control.motion import MotionController, TurnLimits, WHEELS, acceleration_trim, heading_frame
from .control.recovery import FallRecovery
from .control.sensor_state import SensorOdometry
from .mujoco_backend.control import MujocoBackend
from .mujoco_backend.sensors import SensorReader
from .types import JointReading, MotionCommand, Observation, Odometry, Pose, Truth
from .worlds import (
    ASSETS, CAMERA, CAMERA_HEIGHT, CAMERA_WIDTH, PERSON, ROBOT, ROBOT_GROUP, ROOM_GROUP,
    Person, Visibility, world_path,
)


class Simulation:
    """Drive one V20 with a single simulation clock and one control tick per step."""

    def __init__(self, world="flat", *, feedback="sensor", command_timeout_s=.5, braking="standard",
                 recovery="off"):
        if feedback not in ("sensor", "oracle"):
            raise ValueError("feedback must be 'sensor' or 'oracle'")
        if not math.isfinite(command_timeout_s) or command_timeout_s <= 0.:
            raise ValueError("command_timeout_s must be finite and positive")
        model, profile_name = world_path(world)
        if braking not in ("standard", "assisted"):
            raise ValueError("braking must be 'standard' or 'assisted'")
        if braking == "assisted" and profile_name != "track":
            raise ValueError("Assisted braking requires the rated track world")
        if recovery not in ("off", "experimental"):
            raise ValueError("recovery must be 'off' or 'experimental'")
        if recovery == "experimental" and (feedback != "sensor" or braking != "standard"):
            raise ValueError("Experimental recovery requires sensor feedback and standard braking")
        self.feedback, self.braking = feedback, braking
        self.profile = json.loads((ASSETS/"profiles/default.json").read_text())
        self._drive = self.profile["world_profiles"][profile_name]
        self.control_hz = self.profile["control_hz"]
        self.physics_hz = self.profile["physics_hz"]
        self._substeps = self.physics_hz//self.control_hz
        self._timeout_ticks = max(1, math.ceil(command_timeout_s*self.control_hz))

        dynamics = ROBOT/"config/dynamics.yaml"
        self._dynamics = yaml.safe_load(dynamics.read_text())
        self._backend = MujocoBackend(model, dynamics)
        if self._backend.physics_hz != self.physics_hz:
            raise ValueError(f"Expected the V20 {self.physics_hz} Hz physics timestep")
        self._turn_limits = None
        if profile_name == "track":
            self._turn_limits = TurnLimits(1.4, 5., 1.6, .24)
            rated = self._dynamics["actuators_reference"]["wheel"]["catalog"]["rated_speed_rpm"]
            caps = dict(self._backend.limits.speed_caps)
            caps.update(dict.fromkeys(WHEELS, rated*math.tau/60.))
            self._backend.limits = replace(self._backend.limits, speed_caps=MappingProxyType(caps))
            self._backend.model.vis.map.znear = .015/self._backend.model.stat.extent

        self._legs = load_legs(ROBOT)
        self._wheel_radius = self._dynamics["wheel_ground_contact"]["wheel_geometry"]["radius_m"]
        self._postures = np.array(sorted((float(angle), math.radians(pitch))
                                       for angle, pitch in self.profile["posture_pitch_deg"].items()))
        self._trim = acceleration_trim(self.profile["analytic"])
        self._reader = SensorReader(self._backend.data)
        self._camera = None
        self._closed = False
        model, data = self._backend.model, self._backend.data
        self._camera_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, CAMERA)
        self._person = Person(model, data) if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, PERSON) >= 0 else None
        self._visibility = Visibility(model, data, self._camera_id, CAMERA_WIDTH, CAMERA_HEIGHT) if self._person and self._camera_id >= 0 else None
        self._recovery = FallRecovery(self) if recovery == "experimental" else None
        self.reset()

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

    def _check_open(self):
        if self._closed:
            raise RuntimeError("Simulation is closed")

    def reset(self) -> Observation:
        self._check_open()
        self._state = self._backend.reset()
        if self._person is not None:
            self._person.update(0.)
            mujoco.mj_forward(self._backend.model, self._backend.data)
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
        wheel_cap = min(self._backend.limits.torque_caps[name] for name in WHEELS)
        brake = AssistedBrake(self.profile["analytic"]) if self.braking == "assisted" else None
        self._controller = MotionController(policy, self._postures, wheel_cap, 1/self.control_hz,
                                            self.profile["gimbal_pitch_kd_nm_per_rad_s"], self._trim,
                                            self._turn_limits, brake=brake)
        for field, value in self._drive.items():
            setattr(self._controller.ref, field, value)
        self._cycle = 0
        self._command = MotionCommand()
        self.stop()
        if self._camera is not None:
            self._camera.reset()
        if self._recovery is not None:
            self._recovery.reset()
        self._observation = self._observe({})
        return self._observation

    def _sample(self):
        sample = self._reader.sample(self._state.step_index, self._state.time_s)
        self._sensor_state = self._estimator.update(sample)

    def _observe(self, reference):
        base = self._sensor_state.base
        orientation = Rotation.from_quat(base.world_quaternion_wxyz, scalar_first=True)
        x, y, z = base.world_position_m
        position = self._odom_from_initial.apply((x-self._origin_xy[0], y-self._origin_xy[1], z))
        _, yaw, yaw_rate = heading_frame(self._sensor_state)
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

    def step(self, command: MotionCommand | None = None) -> Observation:
        self._check_open()
        if command is not None and not isinstance(command, MotionCommand):
            raise TypeError("step expects a MotionCommand or None")
        if self._recovery is not None:
            return self._recovery.step(command)
        return self._step_motion(command)

    def _step_motion(self, command):
        if command is not None:
            self._command, self._last_command = command, self._cycle
        elif self._cycle-self._last_command >= self._timeout_ticks:
            self.stop()
        if self._person is not None:
            self._person.update(self.time_s)
        feedback = self._sensor_state if self.feedback == "sensor" else self._state
        cmd = self._command
        torque, reference = self._controller.command(feedback, cmd.speed_m_s, cmd.yaw_rate_rad_s, cmd.hip_deg,
                                                     level_roll=cmd.level_roll,
                                                     gimbal=(cmd.gimbal_yaw_rad, cmd.gimbal_pitch_rad))
        self._state = self._backend.step(torque, self._substeps)
        self._cycle += 1
        self._sample()
        self._observation = self._observe(reference)
        return self._observation

    def stop(self):
        """Request a controlled stop. The simulation moves on subsequent ticks."""
        self._command = replace(self._command, speed_m_s=0., yaw_rate_rad_s=0.)
        self._last_command = self._cycle

    def read_rgbd(self):
        """Return the latest lazily sampled first-person frame, or None without a camera."""
        self._check_open()
        if self._camera_id < 0:
            return None
        if self._camera is None:
            from .camera import RgbdCamera
            self._camera = RgbdCamera(self._backend.model, self._backend.data, self._camera_id, self.control_hz)
        return self._camera.read(self.observation, self._cycle)

    def ideal_target(self):
        """Return a camera-visible ideal target sample in the axle heading frame."""
        if self._visibility is None:
            return None
        axle, _ = self._backend.axle_truth()
        _, yaw, _ = heading_frame(self._state)
        return self._visibility.target(self.time_s, self._person.pose, axle, yaw)

    def truth(self) -> Truth:
        """Read simulator truth for evaluation and the explicit Oracle mode."""
        axle, velocity = self._backend.axle_truth()
        _, yaw, _ = heading_frame(self._state)
        speed = velocity[0]*math.cos(yaw)+velocity[1]*math.sin(yaw)
        person, clearance, contacts = None, None, 0
        if self._person is not None:
            person = self._person.pose
            clearance, contacts = self._person.measure()
        model, data = self._backend.model, self._backend.data
        room_hits = sum({int(model.geom_group[g]) for g in contact.geom} == {ROBOT_GROUP, ROOM_GROUP}
                        for contact in data.contact)
        return Truth(self._state, tuple(axle), float(speed), person, clearance, contacts, room_hits)

    def close(self):
        if not self._closed and self._camera is not None:
            self._camera.close()
        self._closed = True

    def __enter__(self):
        self._check_open()
        return self

    def __exit__(self, exc_type, exc, traceback):
        self.close()
