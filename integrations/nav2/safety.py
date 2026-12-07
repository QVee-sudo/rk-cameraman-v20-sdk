"""Command validity checks shared with the local deployment tests."""

from dataclasses import dataclass
from enum import Enum
import math


# Forward m/s and yaw rad/s. The launcher uses the same caps for DWB and both command gates.
PACE_LIMITS = {"smoke": (.20, .80), "walking": (1.45, .35), "guided": (1.30, .35)}
GUIDED_STOP_HALF_WIDTH_M = .60


def command_limits(pace, speed=None):
    return PACE_LIMITS[pace] if speed is None else (speed, PACE_LIMITS[pace][1])


def front_stop_m(speed):
    # Envelope from curved braking trials plus latency, front overhang and margin.
    samples = ((1., 1.60), (1.30, 2.10), (1.45, 2.40), (2., 4.10), (3., 8.00))
    for (v0, d0), (v1, d1) in zip(samples, samples[1:]):
        if speed <= v1:
            return d0 + (d1-d0)*(speed-v0)/(v1-v0)
    return samples[-1][1]


class State(str, Enum):
    READY = "READY"
    DEPTH_STALE = "DEPTH_STALE"
    DEPTH_INVALID = "DEPTH_INVALID"
    ODOM_STALE = "ODOM_STALE"
    ODOM_INVALID = "ODOM_INVALID"
    TF_UNAVAILABLE = "TF_UNAVAILABLE"
    REFERENCE_STALE = "REFERENCE_STALE"
    REFERENCE_INVALID = "REFERENCE_INVALID"
    COMMAND_STALE = "COMMAND_STALE"
    COMMAND_INVALID = "COMMAND_INVALID"


@dataclass
class Timed:
    received: float = -math.inf
    valid: bool = True


@dataclass(frozen=True)
class InputTimeouts:
    depth: float = .20
    odom: float = .15
    reference: float = .60
    command: float = .15

    def check(self, now, depth, odom, reference, command):
        signals = (
            (depth, self.depth, State.DEPTH_STALE, State.DEPTH_INVALID),
            (odom, self.odom, State.ODOM_STALE, State.ODOM_INVALID),
            (reference, self.reference, State.REFERENCE_STALE, State.REFERENCE_INVALID),
            (command, self.command, State.COMMAND_STALE, State.COMMAND_INVALID),
        )
        for signal, timeout, stale, invalid in signals:
            if now - signal.received > timeout:
                return stale
            if not signal.valid:
                return invalid
        return State.READY


def supported_velocity(command, limits=PACE_LIMITS["smoke"]):
    speed, yaw_rate = command
    max_speed, max_yaw_rate = limits
    return 0. <= speed <= max_speed + 1e-6 and abs(yaw_rate) <= max_yaw_rate + 1e-6


def filter_velocity(state, filtered, raw, limits=PACE_LIMITS["smoke"]):
    if state != State.READY or not all(supported_velocity(command, limits) for command in (filtered, raw)):
        return 0., 0.
    # The monitor and raw messages can arrive in either order. An older output may only
    # reduce the current request, never override a new stop or drive the opposite way.
    for safe, requested in zip(filtered, raw):
        if safe * requested < 0. or abs(safe) > abs(requested) + 1e-6:
            return 0., 0.
    return filtered
