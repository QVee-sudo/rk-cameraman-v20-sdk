"""在 ROS 2 裁决消息与 SDK 运动指令间传递停车语义。"""

import math

from rk_cameraman_interfaces.msg import MotionCommand as MotionCommandMessage
from rk_cameraman_sim import MotionCommand, SafetyStop

from .velocity_safety import State, supported_velocity


MOTION_COMMAND_TOPIC = "/avoidance/motion_command"
NAVIGATION_SOURCE = "nav2_avoidance"
ORDINARY_REASONS = {"PLAN_ACCEPTED", "PLANNER_ZERO", "GOAL_REACHED"}
REFERENCE_INTERLOCKS = {State.REFERENCE_LIMIT_PENDING.value, State.REFERENCE_LIMIT_EXCEEDED.value,
                        "ALIGNMENT_SWITCH"}


def navigation_command(stamp, sequence, velocity, reason):
    stopped = reason not in ORDINARY_REASONS
    speed, yaw_rate = (0., 0.) if stopped else velocity
    return MotionCommandMessage(
        stamp=stamp, sequence=sequence, source=NAVIGATION_SOURCE,
        speed_m_s=speed, yaw_rate_rad_s=yaw_rate, valid=True,
        safety_stop=stopped, rapid_stop=stopped and reason not in REFERENCE_INTERLOCKS,
        reason=reason,
    )


class NavigationCommandInput:
    def __init__(self, limits, timeout_s):
        self.limits = limits
        self.timeout_s = timeout_s
        self.timeout_ns = round(timeout_s*1e9)
        self.invalid = MotionCommand(source=NAVIGATION_SOURCE, valid=False)
        self.command = self.invalid
        self.order = (-1, 0)
        self.wall_received_s = -math.inf
        self.command_ages_s = (math.inf, math.inf)

    def receive(self, message, sim_s, wall_s):
        stamp = message.stamp
        timestamp = stamp.sec*1_000_000_000 + stamp.nanosec
        order = timestamp, message.sequence
        velocity = message.speed_m_s, message.yaw_rate_rad_s
        if (message.source != NAVIGATION_SOURCE or not message.reason.strip()
                or stamp.sec < 0 or stamp.nanosec >= 1_000_000_000 or message.sequence == 0
                or order <= self.order or not 0 <= round(sim_s*1e9)-timestamp < self.timeout_ns
                or not supported_velocity(velocity, self.limits)
                or ((message.safety_stop or not message.valid) and velocity != (0., 0.))
                or (message.rapid_stop and not message.safety_stop)):
            return False
        self.order = order
        self.wall_received_s = wall_s
        self.command = MotionCommand(
            *velocity, stamp_s=timestamp/1e9, sequence=message.sequence,
            source=message.source, valid=message.valid,
            safety_stop=SafetyStop(message.safety_stop, message.reason, rapid=message.rapid_stop),
        )
        return True

    def current(self, sim_s, wall_s):
        stamp_age_ns = round(sim_s*1e9)-self.order[0]
        receipt_age_s = wall_s-self.wall_received_s
        self.command_ages_s = stamp_age_ns/1e9, receipt_age_s
        if receipt_age_s >= self.timeout_s or not 0 <= stamp_age_ns < self.timeout_ns:
            return self.invalid
        return self.command
