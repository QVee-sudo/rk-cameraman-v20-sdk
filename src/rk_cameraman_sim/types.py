"""Public command, observation and evaluation data types."""
from dataclasses import dataclass
import math

import numpy as np

from .control.control_api import ImuState, State


@dataclass(frozen=True)
class MotionCommand:
    speed_m_s: float = 0.
    yaw_rate_rad_s: float = 0.
    hip_deg: float = 45.  # CAD posture convention at the existing controller boundary.
    level_roll: bool = False
    gimbal_yaw_rad: float = 0.
    gimbal_pitch_rad: float = 0.

    def __post_init__(self):
        if not all(map(math.isfinite, (self.speed_m_s, self.yaw_rate_rad_s, self.hip_deg,
                                       self.gimbal_yaw_rad, self.gimbal_pitch_rad))):
            raise ValueError("Motion command must be finite")


@dataclass(frozen=True)
class Odometry:
    time_s: float
    x_m: float
    y_m: float
    yaw_rad: float
    forward_speed_m_s: float
    left_speed_m_s: float
    yaw_rate_rad_s: float


@dataclass(frozen=True)
class Pose:
    position_m: tuple[float, float, float]
    quaternion_wxyz: tuple[float, float, float, float]


@dataclass(frozen=True)
class JointReading:
    name: str
    position_rad: float
    velocity_rad_s: float


@dataclass(frozen=True)
class Observation:
    step_index: int
    time_s: float
    odometry: Odometry
    base_in_odom: Pose
    imu: ImuState
    joints: tuple[JointReading, ...]
    command: MotionCommand
    speed_reference_m_s: float
    yaw_reference_rad_s: float
    guards: tuple[str, ...]
    odometry_valid: bool = True


@dataclass(frozen=True)
class CameraFrame:
    time_s: float
    rgb: np.ndarray
    depth_m: np.ndarray
    intrinsics: np.ndarray
    base_from_optical: np.ndarray


@dataclass(frozen=True)
class PersonPose:
    x_m: float
    y_m: float
    yaw_rad: float


@dataclass(frozen=True)
class TargetObservation:
    time_s: float
    forward_m: float
    left_m: float
    heading_rad: float


@dataclass(frozen=True)
class Truth:
    state: State
    axle_world_m: tuple[float, float, float]
    axle_forward_speed_m_s: float
    person: PersonPose | None
    person_clearance_m: float | None
    person_contacts: int
    room_contacts: int
