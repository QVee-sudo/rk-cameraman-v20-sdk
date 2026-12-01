"""Synchronous high-level simulation with V20's accepted controller."""
import math
from dataclasses import replace
from types import MappingProxyType

import mujoco

from .control.motion import TurnLimits, WHEELS, heading_frame
from .control.runtime import ControlRuntime, DYNAMICS
from .mujoco_backend.control import MujocoBackend
from .mujoco_backend.sensors import SensorReader
from .types import MotionCommand, Observation, Truth
from .worlds import (
    CAMERA, CAMERA_HEIGHT, CAMERA_WIDTH, PERSON, ROBOT_GROUP, ROOM_GROUP,
    Person, Visibility, world_path,
)


class Simulation(ControlRuntime):
    """Drive one V20 with a single simulation clock and one control tick per step."""

    def __init__(self, world="flat", *, feedback="sensor", command_timeout_s=.5, braking="standard",
                 recovery="off", hil=None, hil_clock="lockstep"):
        if feedback not in ("sensor", "oracle"):
            raise ValueError("feedback must be 'sensor' or 'oracle'")
        if not math.isfinite(command_timeout_s) or command_timeout_s <= 0.:
            raise ValueError("command_timeout_s must be finite and positive")
        world_file, profile_name = world_path(world)
        if braking not in ("standard", "assisted"):
            raise ValueError("braking must be 'standard' or 'assisted'")
        if braking == "assisted" and profile_name != "track":
            raise ValueError("Assisted braking requires the rated track world")
        if recovery not in ("off", "experimental"):
            raise ValueError("recovery must be 'off' or 'experimental'")
        if recovery == "experimental" and (feedback != "sensor" or braking != "standard"):
            raise ValueError("Experimental recovery requires sensor feedback and standard braking")
        self._configure_control(profile_name, feedback, command_timeout_s, braking, recovery)
        self._backend = MujocoBackend(world_file, DYNAMICS)
        if self._backend.physics_hz != self.physics_hz:
            raise ValueError(f"Expected the V20 {self.physics_hz} Hz physics timestep")
        if profile_name == "track":
            self._configure_rated_track()

        self._reader = SensorReader(self._backend.data)
        self._camera = None
        self._closed = False
        model, data = self._backend.model, self._backend.data
        self._camera_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, CAMERA)
        self._person = Person(model, data) if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, PERSON) >= 0 else None
        self._visibility = Visibility(model, data, self._camera_id, CAMERA_WIDTH, CAMERA_HEIGHT) if self._person and self._camera_id >= 0 else None
        self._hil = None
        if hil is not None:
            self._configure_hil(hil, hil_clock)
        self.reset()

    def _configure_rated_track(self):
        self._turn_limits = TurnLimits(1.4, 5., 1.6, .24)
        rated_rpm = self._dynamics["actuators_reference"]["wheel"]["catalog"]["rated_speed_rpm"]
        backend = self._backend
        speed_caps = dict(backend.limits.speed_caps)
        speed_caps.update(dict.fromkeys(WHEELS, rated_rpm*math.tau/60.))
        backend.limits = replace(backend.limits, speed_caps=MappingProxyType(speed_caps))
        backend.model.vis.map.znear = .015/backend.model.stat.extent

    def _configure_hil(self, endpoint, clock="lockstep", *, fast_gimbal=False):
        if self.feedback != "sensor":
            raise ValueError("HIL requires sensor feedback")
        from .hil.client import HIL

        self._hil = HIL(endpoint, clock, fast_gimbal=fast_gimbal, recovery_enabled=self._recovery is not None)

    @property
    def hil_status(self):
        return None if self._hil is None else self._hil.summary()

    @property
    def recovery_phase(self):
        return super().recovery_phase if self._hil is None else self._hil.phase

    @property
    def recovery_reason(self):
        return super().recovery_reason if self._hil is None else self._hil.reason

    def _check_open(self):
        if self._closed:
            raise RuntimeError("Simulation is closed")

    def reset(self) -> Observation:
        self._check_open()
        self._state = self._backend.reset()
        if self._person is not None:
            self._person.update(0.)
            mujoco.mj_forward(self._backend.model, self._backend.data)
        if self._camera is not None:
            self._camera.reset()
        observation = self._reset_control()
        if self._hil is not None:
            self._hil.reset()
        return observation

    def stop(self):
        super().stop()
        if self._hil is not None:
            self._hil.stop_requested = self._command

    @property
    def _torque_caps(self):
        return self._backend.limits.torque_caps

    def _read_frame(self):
        return self._reader.sample(self._state.step_index, self._state.time_s)

    def _apply_torque(self, torque):
        if self._person is not None:
            self._person.update(self.time_s)
        self._state = self._backend.step(torque, self._substeps)

    def _apply_hil_torque(self, torque):
        self._apply_torque(torque)
        self._cycle += 1

    def _clear_torque(self):
        self._backend.data.ctrl.fill(0.)

    def step(self, command: MotionCommand | None = None) -> Observation:
        self._check_open()
        if command is not None and not isinstance(command, MotionCommand):
            raise TypeError("step expects a MotionCommand or None")
        if self._hil is not None:
            if command is not None:
                self._command = command
            return self._hil.step(self, command)
        tick = self._control_step(command)
        try:
            torque = next(tick)
            self._apply_torque(torque)
            next(tick)
        except StopIteration as done:
            return done.value
        raise RuntimeError("The controller requested more than one torque command in a tick")

    def read_rgbd(self):
        """Return the latest lazily sampled first-person frame, or None without a camera."""
        self._check_open()
        if self._camera_id < 0:
            return None
        if self._camera is None:
            from .camera import RgbdCamera
            self._camera = RgbdCamera(self._backend.model, self._backend.data, self._camera_id, self.control_hz)
        # The renderer sees the latest physics tick. Use encoder readings from that same tick.
        joints = self.observation.joints if self._hil is None else self._read_frame().joints
        return self._camera.read(self.time_s, joints, self._cycle)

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
        if self._closed:
            return
        self._closed = True
        try:
            if self._hil is not None:
                self._hil.close()
        finally:
            if self._camera is not None:
                self._camera.close()

    def __enter__(self):
        self._check_open()
        return self

    def __exit__(self, exc_type, exc, traceback):
        self.close()
