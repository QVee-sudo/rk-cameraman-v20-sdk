"""RK-Cameraman V20 simulation SDK."""
from typing import TYPE_CHECKING

from .types import CameraFrame, MotionCommand, Observation, Odometry, TargetObservation, Truth

if TYPE_CHECKING:
    from .session import Simulation


def __getattr__(name):
    if name == "Simulation":
        from .session import Simulation
        return Simulation
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


__all__ = (
    "CameraFrame", "MotionCommand", "Observation", "Odometry", "Simulation", "TargetObservation", "Truth",
)
