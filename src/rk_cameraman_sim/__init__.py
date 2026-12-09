"""RK-Cameraman V20 仿真 SDK。"""
from typing import TYPE_CHECKING

from .types import CameraFrame, MotionCommand, MotionSetpoint, Observation, Odometry, SafetyStop, TargetObservation, Truth

if TYPE_CHECKING:
    from .session import Simulation


def __getattr__(name):
    if name == "Simulation":
        from .session import Simulation
        return Simulation
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


__all__ = (
    "CameraFrame", "MotionCommand", "MotionSetpoint", "Observation", "Odometry", "SafetyStop", "Simulation",
    "TargetObservation", "Truth",
)
