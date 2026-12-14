"""封装包含导航裁决和停车语义的 ROS 2 消息。"""

from rk_cameraman_interfaces.msg import MotionCommand as MotionCommandMessage

from .velocity_safety import State
from .short_retreat import authorized


MOTION_COMMAND_TOPIC = "/avoidance/motion_command"
NAVIGATION_SOURCE = "nav2_avoidance"
ORDINARY_REASONS = {"PLAN_ACCEPTED", "PLANNER_ZERO", "GOAL_REACHED"}
REFERENCE_INTERLOCKS = {State.REFERENCE_LIMIT_PENDING.value, State.REFERENCE_LIMIT_EXCEEDED.value,
                        "ALIGNMENT_SWITCH"}


def navigation_command(stamp, sequence, velocity, reason):
    stopped = reason not in ORDINARY_REASONS and not authorized(velocity, reason)
    speed, yaw_rate = (0., 0.) if stopped else velocity
    return MotionCommandMessage(
        stamp=stamp, sequence=sequence, source=NAVIGATION_SOURCE,
        speed_m_s=speed, yaw_rate_rad_s=yaw_rate, valid=True,
        safety_stop=stopped, rapid_stop=stopped and reason not in REFERENCE_INTERLOCKS,
        reason=reason,
    )
