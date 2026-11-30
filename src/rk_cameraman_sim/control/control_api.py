"""SI-unit control contract shared by V20 simulation backends."""
from collections.abc import Mapping
from dataclasses import dataclass
from fractions import Fraction
from math import ceil, isfinite
from numbers import Integral, Real
from pathlib import Path
from types import MappingProxyType
from typing import Protocol, TypeAlias

import yaml

JOINT_NAMES = (
    "left_hip_joint", "right_hip_joint", "left_wheel_joint", "right_wheel_joint",
    "gimbal_yaw_joint", "gimbal_pitch_joint",
)

TorqueCommand: TypeAlias = Mapping[str, float]
Vector3: TypeAlias = tuple[float, float, float]
Quaternion: TypeAlias = tuple[float, float, float, float]


@dataclass(frozen=True)
class JointState:
    name: str
    position_rad: float
    velocity_rad_s: float
    torque_nm: float  # Applied actuator effort from the last integrated substep.


@dataclass(frozen=True)
class BaseState:
    world_position_m: Vector3
    world_quaternion_wxyz: Quaternion
    world_linear_velocity_m_s: Vector3
    world_angular_velocity_rad_s: Vector3


@dataclass(frozen=True)
class ImuState:
    specific_force_m_s2: Vector3
    angular_velocity_rad_s: Vector3


@dataclass(frozen=True)
class State:
    step_index: int
    time_s: float
    joints: tuple[JointState, ...]
    base: BaseState
    imu: ImuState
    guards: tuple[str, ...] = ()

    def joint(self, name: str) -> JointState:
        return self.joints[JOINT_NAMES.index(name)]


class SimulationFault(RuntimeError):
    """Physics became invalid. Reset is required before the next step."""


class Backend(Protocol):
    @property
    def physics_hz(self) -> int: ...

    @property
    def state(self) -> State: ...

    def reset(self) -> State: ...
    def step(self, command: TorqueCommand, substeps: int) -> State: ...


class PhysicsSchedule:
    """Place each control deadline on the first physics tick at or after it."""

    def __init__(self, physics_hz: int, control_hz: float):
        if isinstance(physics_hz, bool) or not isinstance(physics_hz, Integral) or physics_hz <= 0:
            raise ValueError("physics_hz must be a positive integer")
        if (isinstance(control_hz, bool) or not isinstance(control_hz, Real)
                or not 0 < control_hz <= physics_hz):
            raise ValueError("control_hz must be positive and at most physics_hz")
        self._ratio = Fraction(int(physics_hz)) / Fraction(str(control_hz))

    def substeps(self, cycle: int) -> int:
        if isinstance(cycle, bool) or not isinstance(cycle, Integral) or cycle < 0:
            raise ValueError("cycle must be a nonnegative integer")
        return ceil((int(cycle) + 1) * self._ratio) - ceil(int(cycle) * self._ratio)


@dataclass(frozen=True)
class TorqueLimits:
    torque_caps: Mapping[str, float]
    speed_caps: Mapping[str, float]

    @classmethod
    def load(cls, dynamics_path: Path) -> "TorqueLimits":
        joints = yaml.safe_load(dynamics_path.read_text())["joints"]
        active = {name: spec for name, spec in joints.items() if spec["role"] == "active"}
        if set(active) != set(JOINT_NAMES):
            raise ValueError("V20 dynamics must define all six active joints")
        torque = {name: float(spec["command_torque_cap_nm"]) for name, spec in active.items()}
        speed = {name: float(spec["simulation_speed_cap_rad_s"]) for name, spec in active.items()}
        if any(not isfinite(value) or value <= 0 for caps in (torque, speed) for value in caps.values()):
            raise ValueError("Every active axis needs positive finite torque and speed limits")
        return cls(MappingProxyType(torque), MappingProxyType(speed))

    def protect(self, command: TorqueCommand, velocity: Mapping[str, float]):
        if not isinstance(command, Mapping) or command.keys() - self.torque_caps.keys():
            raise ValueError("Torque command must map known V20 motor names to N·m")
        efforts, guards = {}, []
        for name in JOINT_NAMES:
            value = command.get(name, 0.0)
            try:
                if isinstance(value, bool) or not isinstance(value, Real) or not isfinite(value):
                    raise ValueError
            except (ValueError, OverflowError):
                raise ValueError(f"Invalid finite torque for {name}") from None
            cap = self.torque_caps[name]
            effort = max(-cap, min(float(value), cap))
            if effort != value:
                guards.append(f"{name}:torque")
            speed = velocity.get(name, 0.0)
            # At or beyond the speed cap, still permit braking against motion.
            if abs(speed) >= self.speed_caps[name] and effort * speed > 0:
                effort = 0.0
                guards.append(f"{name}:speed")
            efforts[name] = effort
        return efforts, tuple(guards)
