"""与本地部署测试共用的指令有效性检查。"""

from dataclasses import dataclass
from enum import Enum
import math

import numpy as np


# 前进速度单位为 m/s，偏航角速度单位为 rad/s。DWB 和两道指令检查使用同一组上限。
PACE_LIMITS = {"smoke": (.20, .80), "walking": (1.45, .35), "guided": (1.30, .35)}
GUIDED_STOP_HALF_WIDTH_M = .60
NEAR_STOP_M = .57
CONTROLLER_SPEED_TOPIC = "/avoidance/controller_speed_limit"
# 来自弯道制动测试，已计入延迟、前悬和安全余量。
_STOP_ENVELOPE = ((1., 1.60), (1.30, 2.10), (1.45, 2.40), (2., 4.10), (3., 8.00))


def command_limits(pace, speed=None):
    return PACE_LIMITS[pace] if speed is None else (speed, PACE_LIMITS[pace][1])


def front_stop_m(speed):
    for (v0, d0), (v1, d1) in zip(_STOP_ENVELOPE, _STOP_ENVELOPE[1:]):
        if speed <= v1:
            return d0 + (d1-d0)*(speed-v0)/(v1-v0)
    return _STOP_ENVELOPE[-1][1]


def dynamic_front_stop_m(speed):
    return NEAR_STOP_M + (1.60-NEAR_STOP_M)*speed if speed < 1. else front_stop_m(speed)


def speed_for_clearance(clearance):
    if not math.isfinite(clearance) or clearance <= NEAR_STOP_M:
        return 0.
    samples = ((0., NEAR_STOP_M), *_STOP_ENVELOPE)
    for (v0, d0), (v1, d1) in zip(samples, samples[1:]):
        if clearance <= d1:
            return v0 + (v1-v0)*(clearance-d0)/(d1-d0)
    return samples[-1][0]


def observed_forward_clearance(grid, xy, yaw, lookahead):
    # 横向 .24 m 覆盖车体与已有 costmap padding，障碍检查仍覆盖完整停车区宽度。
    step = grid.resolution*.45
    advance = np.arange(.23, lookahead+step, step)
    offsets = np.linspace(-GUIDED_STOP_HALF_WIDTH_M, GUIDED_STOP_HALF_WIDTH_M,
                          2*math.ceil(GUIDED_STOP_HALF_WIDTH_M/step)+1)
    head = np.array((math.cos(yaw), math.sin(yaw)))
    side = np.array((-head[1], head[0]))
    positions = np.asarray(xy) + advance[:, None, None]*head + offsets[:, None]*side
    indices = grid.indices(positions)
    in_grid = ((indices >= 0) & (indices < grid.costs.shape)).all(axis=-1)
    costs = np.full(in_grid.shape, -1, dtype=grid.costs.dtype)
    costs[in_grid] = grid.costs[tuple(indices[in_grid].T)]
    blocked = (costs >= 99).any(axis=1) | (costs[:, np.abs(offsets) <= .24] < 0).any(axis=1)
    hits = advance[blocked]
    return float(min(lookahead, hits[0]-step if len(hits) else lookahead))


class State(str, Enum):
    READY = "READY"
    DEPTH_STALE = "DEPTH_STALE"
    DEPTH_INVALID = "DEPTH_INVALID"
    ODOM_STALE = "ODOM_STALE"
    ODOM_INVALID = "ODOM_INVALID"
    TF_UNAVAILABLE = "TF_UNAVAILABLE"
    REFERENCE_STALE = "REFERENCE_STALE"
    REFERENCE_INVALID = "REFERENCE_INVALID"
    REFERENCE_LIMIT_PENDING = "REFERENCE_LIMIT_PENDING"
    REFERENCE_LIMIT_EXCEEDED = "REFERENCE_LIMIT_EXCEEDED"
    COMMAND_STALE = "COMMAND_STALE"
    COMMAND_INVALID = "COMMAND_INVALID"
    DYNAMIC_MAP_UNAVAILABLE = "DYNAMIC_MAP_UNAVAILABLE"
    DYNAMIC_CLEARANCE_STOP = "DYNAMIC_CLEARANCE_STOP"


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


class VisualReferenceLease:
    """以同一时戳拼合一次路径和限速，作废后等待下一次发布。"""

    def __init__(self):
        self.stamp = 0
        self.received = -math.inf
        self.path = None
        self.speed_m_s = None
        self.revoked = False

    @property
    def matched(self):
        return self.path is not None and self.speed_m_s is not None

    def receive(self, stamp, now, *, path=None, speed_m_s=None):
        if not stamp or stamp < self.stamp:
            return
        if stamp > self.stamp:
            self.stamp, self.received = stamp, now
            self.path, self.speed_m_s = None, None
            self.revoked = False
        if self.revoked:
            return
        if path is None and speed_m_s is None:
            self.path, self.speed_m_s = None, None
            self.revoked = True
        elif path is not None and self.path is None:
            self.path = path
        elif speed_m_s is not None and self.speed_m_s is None:
            self.speed_m_s = speed_m_s


def visual_velocity_limits(speed_m_s, limits):
    if not math.isfinite(speed_m_s) or speed_m_s <= 0.:
        return None
    speed = min(speed_m_s, limits[0])
    # Humble DWB 原生绝对限速按相同比例缩放线速度和角速度。
    return speed, limits[1]*(speed/limits[0])


def supported_velocity(command, limits=PACE_LIMITS["smoke"]):
    speed, yaw_rate = command
    max_speed, max_yaw_rate = limits
    return 0. <= speed <= max_speed + 1e-6 and abs(yaw_rate) <= max_yaw_rate + 1e-6


def filter_velocity(state, filtered, raw, limits=PACE_LIMITS["smoke"]):
    if state != State.READY or not all(supported_velocity(command, limits) for command in (filtered, raw)):
        return 0., 0.
    # 碰撞监控输出和原始指令可能乱序到达。旧输出仅可压低当前指令，
    # 新的停车指令和当前行驶方向优先。
    for safe, requested in zip(filtered, raw):
        if safe * requested < 0. or abs(safe) > abs(requested) + 1e-6:
            return 0., 0.
    return filtered
