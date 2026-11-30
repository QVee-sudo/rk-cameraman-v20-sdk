"""Synchronous V20 MuJoCo adapter for the shared P1 contract."""
from math import isclose
from numbers import Integral
from pathlib import Path

import mujoco as mj
import numpy as np

from ..control.control_api import (
    JOINT_NAMES, BaseState, ImuState, JointState, PhysicsSchedule, SimulationFault,
    State, TorqueCommand, TorqueLimits,
)


def values(array):
    return tuple(map(float, array))


class MujocoBackend:
    def __init__(self, model_path: Path, dynamics_path: Path, physics_hz: int | None = None):
        self.model = mj.MjModel.from_xml_path(str(model_path))
        if physics_hz is None:
            rate = 1 / self.model.opt.timestep
            physics_hz = round(rate)
            if not isclose(rate, physics_hz, rel_tol=1e-12):
                raise ValueError("MJCF needs an integral physics rate or explicit physics_hz")
        PhysicsSchedule(physics_hz, physics_hz)
        self._physics_hz = int(physics_hz)
        self.model.opt.timestep = 1 / self._physics_hz
        self.data = mj.MjData(self.model)
        self.limits = TorqueLimits.load(dynamics_path)
        self._joints = {name: self.data.joint(name) for name in JOINT_NAMES}
        self._actuators = {name: self.data.actuator(name) for name in JOINT_NAMES}
        self._base = self.data.body("base_link")
        self._wheels = tuple(self.data.body(f"{side}_wheel") for side in ("left", "right"))
        self._accel = self.data.sensor("base_imu_accel").data
        self._gyro = self.data.sensor("base_imu_gyro").data
        self._body_velocity = np.empty(6, dtype=np.float64)
        self._check_asset()
        self.reset()

    def _check_asset(self):
        if self.model.nu != len(JOINT_NAMES):
            raise ValueError("MJCF must have six native torque motors")
        for name in JOINT_NAMES:
            joint = self.model.joint(name)
            actuator = self.model.actuator(name)
            expected_cap = self.limits.torque_caps[name]
            if (joint.type.item() != mj.mjtJoint.mjJNT_HINGE or actuator.trnid[0] != joint.id
                    or actuator.gear[0] != 1 or not actuator.ctrllimited.item()
                    or list(actuator.ctrlrange) != [-expected_cap, expected_cap]):
                raise ValueError(f"MJCF motor and V20 dynamics disagree for {name}")

    @property
    def physics_hz(self):
        return self._physics_hz

    @property
    def state(self):
        return self._state

    def reset(self):
        mj.mj_resetData(self.model, self.data)
        self._fault = False
        self._steps = 0
        mj.mj_forward(self.model, self.data)
        self._check_finite()
        self._state = self._capture(dict.fromkeys(JOINT_NAMES, 0.0), ())
        return self._state

    def _check_finite(self):
        if any(self.data.warning.number) or not all(
            np.isfinite(value).all() for value in (self.data.qpos, self.data.qvel, self.data.qacc)
        ):
            self.data.ctrl.fill(0)
            self._fault = True
            raise SimulationFault(f"Invalid MuJoCo state at physics step {self._steps}")

    def _capture(self, applied, guards):
        # XBODY selects the link-frame origin (BODY selects the inertial frame).
        mj.mj_objectVelocity(self.model, self.data, mj.mjtObj.mjOBJ_XBODY,
                             self._base.id, self._body_velocity, 0)
        base = BaseState(values(self._base.xpos), values(self._base.xquat),
                         values(self._body_velocity[3:]), values(self._body_velocity[:3]))
        if not np.isfinite(self.data.sensordata).all() or not np.isfinite(self._body_velocity).all():
            self.data.ctrl.fill(0)
            self._fault = True
            raise SimulationFault(f"Invalid MuJoCo feedback at physics step {self._steps}")
        joints = tuple(JointState(name, self._joints[name].qpos.item(), self._joints[name].qvel.item(),
                                  applied[name]) for name in JOINT_NAMES)
        return State(self._steps, float(self.data.time), joints, base,
                     ImuState(values(self._accel), values(self._gyro)), guards)

    def step(self, command: TorqueCommand, substeps: int) -> State:
        if self._fault:
            raise SimulationFault("Reset the backend after a physics fault")
        if isinstance(substeps, bool) or not isinstance(substeps, Integral) or substeps <= 0:
            raise ValueError("substeps must be a positive integer")
        self._check_finite()
        guards = {}
        for _ in range(int(substeps)):
            velocity = {name: joint.qvel.item() for name, joint in self._joints.items()}
            effort, triggered = self.limits.protect(command, velocity)
            guards.update(dict.fromkeys(triggered))
            for name, value in effort.items():
                self.data.ctrl[self._actuators[name].id] = value
            mj.mj_step(self.model, self.data)
            self._steps += 1
            self._check_finite()
        # Copy the effort actually used by the final integrated step. Forward
        # refreshes Cartesian kinematics and IMU at the new q/qd for feedback.
        applied = {name: actuator.force.item() for name, actuator in self._actuators.items()}
        mj.mj_forward(self.model, self.data)
        self._check_finite()
        self._state = self._capture(applied, tuple(guards))
        return self._state

    def axle_truth(self):
        velocity = np.empty((2, 6))
        for index, wheel in enumerate(self._wheels):
            mj.mj_objectVelocity(self.model, self.data, mj.mjtObj.mjOBJ_XBODY,
                                 wheel.id, velocity[index], 0)
        center = .5*(self._wheels[0].xpos+self._wheels[1].xpos)
        return center, velocity[:, 3:].mean(axis=0)
