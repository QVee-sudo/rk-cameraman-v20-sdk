"""校验 ROS 2 导航裁决并转换为共享 SDK 指令。"""

import math

from rk_cameraman_nav2.motion_command import NAVIGATION_SOURCE
from rk_cameraman_nav2.recovery import authorized
from rk_cameraman_nav2.velocity_safety import supported_velocity
from rk_cameraman_sim import MotionCommand, SafetyStop


class NavigationCommandInput:
    def __init__(self, limits, timeout_s, *, visual_lockstep=False):
        self.visual_lockstep = visual_lockstep
        self.limits = limits
        self.timeout_s = timeout_s
        self.timeout_ns = round(timeout_s*1e9)
        self.invalid = MotionCommand(source=NAVIGATION_SOURCE, valid=False)
        self.command = self.invalid
        self.order = (-1, 0)
        self.accept_after_ns = -1
        self.wall_received_s = -math.inf
        self.command_ages_s = (math.inf, math.inf)

    def invalidate_through(self, sim_s):
        """丢弃当前指令及恢复交接时刻以前的迟到消息。"""
        self.accept_after_ns = max(self.accept_after_ns, round(sim_s*1e9))
        self.command = self.invalid
        self.wall_received_s = -math.inf

    def receive(self, message, sim_s, wall_s):
        stamp = message.stamp
        timestamp = stamp.sec*1_000_000_000 + stamp.nanosec
        order = timestamp, message.sequence
        velocity = message.speed_m_s, message.yaw_rate_rad_s
        if (message.source != NAVIGATION_SOURCE or not message.reason.strip()
                or stamp.sec < 0 or stamp.nanosec >= 1_000_000_000 or message.sequence == 0
                or order <= self.order or timestamp <= self.accept_after_ns
                or not 0 <= round(sim_s*1e9)-timestamp < self.timeout_ns
                or not (authorized(velocity, message.reason) if message.reason == 'SHORT_RETREAT'
                        else supported_velocity(velocity, self.limits))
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
        # receive() rejects future stamps. In lockstep the ROS source age
        # therefore also bounds the command's ROS residence time.
        if (not 0 <= stamp_age_ns < self.timeout_ns
                or (not self.visual_lockstep and receipt_age_s >= self.timeout_s)):
            return self.invalid
        return self.command
