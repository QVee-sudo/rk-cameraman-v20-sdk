"""公开的指令、观测与评测数据类型。"""
from dataclasses import dataclass
import math

import numpy as np

from .control.control_api import ImuState, State


@dataclass(frozen=True)
class SafetyStop:
    """由指令来源置位或解除的安全停车。None 表示没有安全状态更新。"""

    active: bool
    reason: str = ""
    rapid: bool = True

    def __post_init__(self):
        if type(self.active) is not bool or type(self.rapid) is not bool or not isinstance(self.reason, str):
            raise ValueError("Invalid safety stop status")
        if self.active and not self.reason.strip():
            raise ValueError("An active safety stop requires a reason")


@dataclass(frozen=True)
class MotionCommand:
    speed_m_s: float = 0.
    yaw_rate_rad_s: float = 0.
    hip_deg: float = 45.  # 控制器接口沿用 CAD 的姿态约定。
    level_roll: bool = False
    gimbal_yaw_rad: float = 0.
    gimbal_pitch_rad: float = 0.
    stamp_s: float | None = None
    source: str = "direct"
    valid: bool = True
    safety_stop: SafetyStop | None = None
    sequence: int | None = None

    def __post_init__(self):
        if not all(map(math.isfinite, (self.speed_m_s, self.yaw_rate_rad_s, self.hip_deg,
                                       self.gimbal_yaw_rad, self.gimbal_pitch_rad))):
            raise ValueError("Motion command must be finite")
        if self.stamp_s is not None and (not math.isfinite(self.stamp_s) or self.stamp_s < 0.):
            raise ValueError("Motion command timestamp must be finite and nonnegative")
        if not isinstance(self.source, str) or not self.source.strip() or type(self.valid) is not bool:
            raise ValueError("Invalid motion command source or validity")
        if self.safety_stop is not None:
            if not isinstance(self.safety_stop, SafetyStop) or self.stamp_s is None:
                raise ValueError("Safety stop updates require a status and a timestamp")
        if self.sequence is not None and (self.stamp_s is None or type(self.sequence) is not int or self.sequence < 0):
            raise ValueError("A command sequence requires a timestamp and a nonnegative integer")


@dataclass(frozen=True)
class MotionSetpoint:
    """当前控制拍使用的完整参考，纵向位置沿行驶方向积分。"""

    position_m: float
    speed_m_s: float
    acceleration_m_s2: float
    pitch_rad: float
    pitch_rate_rad_s: float
    wheel_torque_ff_nm: float
    heading_rad: float
    yaw_rate_rad_s: float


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
    motion_reference: MotionSetpoint | None = None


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
