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
# DWB 足迹最远的前角含 1 cm padding。用外接圆覆盖任意原地转角。
ROTATION_RADIUS_M = math.hypot(.23, .23)
ROTATION_HORIZON_S = .50
STOPPED_SPEED_M_S = .02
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


def braking_half_width_m(max_speed, *, dynamic_stop=True):
    # 低速使用足迹外接圆加约 5 cm 余量。较快工况沿用原制动走廊的宽度。
    return .38 if dynamic_stop and max_speed <= 1. else GUIDED_STOP_HALF_WIDTH_M


def corridor_guide_clearance_m(max_speed, *, dynamic_stop):
    return braking_half_width_m(max_speed, dynamic_stop=dynamic_stop) + .12


def observed_forward_clearance(grid, xy, yaw, lookahead, curvature_rad_m=0., *,
                               half_width=GUIDED_STOP_HALF_WIDTH_M, turning_distance=math.inf):
    """沿弧线及末端制动余量检查占用或中心视野缺失。"""
    # 横向 .24 m 覆盖车体与已有 costmap padding，障碍检查仍覆盖完整停车区宽度。
    step = grid.resolution*.45
    advance = np.arange(.23, lookahead+step, step)
    offsets = np.linspace(-half_width, half_width, 2*math.ceil(half_width/step)+1)
    arc = np.minimum(advance, turning_distance)
    turn = curvature_rad_m*arc
    mid = yaw + .5*turn
    chord = arc*np.sinc(turn/(2.*math.pi))
    centers = np.asarray(xy) + chord[:, None]*np.column_stack((np.cos(mid), np.sin(mid)))
    # 表中的近距余量属于末端净空，不能继续套入低速大曲率外推。
    centers += (advance-arc)[:, None]*np.column_stack((np.cos(yaw+turn), np.sin(yaw+turn)))
    side = np.column_stack((-np.sin(yaw+turn), np.cos(yaw+turn)))
    positions = centers[:, None, :] + offsets[None, :, None]*side[:, None, :]
    indices = grid.indices(positions)
    in_grid = ((indices >= 0) & (indices < grid.costs.shape)).all(axis=-1)
    costs = np.full(in_grid.shape, -1, dtype=grid.costs.dtype)
    costs[in_grid] = grid.costs[tuple(indices[in_grid].T)]
    blocked = (costs >= 99).any(axis=1) | (costs[:, np.abs(offsets) <= .24] < 0).any(axis=1)
    hits = advance[blocked]
    return float(min(lookahead, hits[0]-step if len(hits) else lookahead))


def rotation_is_blocked(grid, xy, yaw, measured_yaw_rate, commanded_yaw_rate):
    # 栅格单元角可能先于中心进入扫掠圆，多检查半格对角。
    radius = ROTATION_RADIUS_M + grid.resolution/math.sqrt(2.)
    position = np.asarray(xy)
    low = grid.indices(position-radius)
    high = grid.indices(position+radius)+1
    if (low < 0).any() or (high > grid.costs.shape).any() or grid.costs[tuple(grid.indices(position))] < 0:
        return True
    region = grid.costs[low[0]:high[0], low[1]:high[1]]
    occupied = grid.centers(np.argwhere(region >= 99)+low)
    if (np.linalg.norm(occupied-position, axis=1) <= radius).any():
        return True
    # 原地对正时侧后方可能没有深度观测。未知格只按当前线角运动能扫到的足迹检查。
    unknown = grid.centers(np.argwhere(region < 0)+low)-position
    rates = (0., measured_yaw_rate, commanded_yaw_rate)
    left = max(-math.pi, ROTATION_HORIZON_S*min(rates))
    right = min(math.pi, ROTATION_HORIZON_S*max(rates))
    samples = math.ceil((right-left)*ROTATION_RADIUS_M/grid.resolution)+2
    angles = yaw + np.linspace(left, right, samples)
    angles_sin, angles_cos = np.sin(angles), np.cos(angles)
    x = unknown[:, 0, None]*angles_cos + unknown[:, 1, None]*angles_sin
    y = -unknown[:, 0, None]*angles_sin + unknown[:, 1, None]*angles_cos
    return bool(((x >= -.19) & (x <= .23) & (np.abs(y) <= .23)).any())


def braking_clearance(grid, xy, yaw, odom_twist, command, max_speed, *, alignment=False):
    """检查候选速度及残余实速。返回净空、候选限速、所需前视和停车判定。"""
    vx, vy, measured_yaw_rate = odom_twist
    measured_speed = math.hypot(vx, vy)
    speed, yaw_rate = command
    half_width = braking_half_width_m(max(max_speed, measured_speed))
    turning_in_place = alignment or (speed == 0. and abs(yaw_rate) > .025)
    if (turning_in_place or abs(measured_yaw_rate) > .025) and rotation_is_blocked(
            grid, xy, yaw, measured_yaw_rate, yaw_rate):
        return None, 0., 0., True
    # 即使新指令没有前进，已在运动的车也需要保留原运动方向的制动空间。
    if measured_speed > STOPPED_SPEED_M_S:
        measured_reach = dynamic_front_stop_m(measured_speed)
        direction = yaw + math.atan2(vy, vx)
        curvature = measured_yaw_rate/measured_speed
        # V3 制动时偏航可先于纵向速度衰减。同时覆盖当前曲率、偏航衰减和直线残余运动。
        curves = (0., .5*curvature, curvature) if abs(curvature) > 1e-6 else (0.,)
        measured_clearance = min(observed_forward_clearance(
            grid, xy, direction, measured_reach+grid.resolution, curve,
            half_width=half_width, turning_distance=measured_reach-NEAR_STOP_M) for curve in curves)
        if measured_clearance <= measured_reach:
            return measured_clearance, 0., measured_reach, True

    if turning_in_place:
        return None, max_speed, 0., False

    curvature = yaw_rate/speed if speed > 0. else 0.
    lookahead = dynamic_front_stop_m(max_speed)+2.*grid.resolution
    command_reach = dynamic_front_stop_m(speed)
    clearance = observed_forward_clearance(
        grid, xy, yaw, lookahead, curvature, half_width=half_width, turning_distance=command_reach-NEAR_STOP_M)
    cap = math.floor(speed_for_clearance(clearance)*20.+1e-6)/20.
    return clearance, min(max_speed, cap), dynamic_front_stop_m(max(measured_speed, speed)), cap == 0.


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


def filter_velocity(state, filtered, raw, limits=PACE_LIMITS["smoke"], *, match_raw=False):
    if state != State.READY or not all(supported_velocity(command, limits) for command in (filtered, raw)):
        return 0., 0.
    # 动态制动只校验了当前原始指令。原生 STOP 只会原样通过或置零。
    if match_raw and filtered != raw:
        return 0., 0.
    # 碰撞监控输出和原始指令可能乱序到达。旧输出仅可压低当前指令，
    # 新的停车指令和当前行驶方向优先。
    for safe, requested in zip(filtered, raw):
        if safe * requested < 0. or abs(safe) > abs(requested) + 1e-6:
            return 0., 0.
    return filtered
