"""与本地部署测试共用的指令有效性检查。"""

from dataclasses import dataclass
from enum import Enum
import math

import numpy as np


# 前进速度单位为 m/s，偏航角速度单位为 rad/s。DWB 和两道指令检查使用同一组上限。
PACE_LIMITS = {"smoke": (.20, .80), "walking": (1.45, .35), "guided": (1.30, .80)}
NAV_LATERAL_ACCEL_M_S2 = 1.6
GUIDED_STOP_HALF_WIDTH_M = .60
NEAR_STOP_M = .57
PASSAGE_SPEED_M_S = .80
PASSAGE_HALF_WIDTH_M = .38
PASSAGE_FILTER_TOPIC = "navigation/passage/cmd_vel_filtered"
CONTROLLER_SPEED_TOPIC = "navigation/controller_speed_limit"
# Nav2 OccupancyGrid 的 99 是内切膨胀代价，100 是实占格。几何检查从实占格计算自身余量。
NAV2_LETHAL_COST = 100
# DWB 足迹最远的前角含 1 cm padding。用外接圆覆盖任意原地转角。
ROTATION_RADIUS_M = math.hypot(.23, .23)
ROTATION_STOP_RADIUS_M = ROTATION_RADIUS_M + .03
ROTATION_FILTER_TOPIC = "navigation/rotation/cmd_vel_filtered"
ROTATION_HORIZON_S = .50
STOPPED_SPEED_M_S = .02
ROTATION_DRIFT_MAX_SPEED_M_S = .05
ROTATION_DRIFT_SETTLE_S = 1.2
ROTATION_DRIFT_MARGIN_M = .015
SPIN_TRANSITION_SPEED_M_S = .60
SPIN_TRANSITION_YAW_RAD_S = NAV_LATERAL_ACCEL_M_S2/3.
NAV_LINEAR_ACCEL_M_S2 = .74
DWB_SPEED_PREVIEW_S = .10
_MAX_PLANNED_SPEED_M_S = 3.
# 2 m/s 以上按 V3 快停复测标定。包含观测和命令延迟、前悬及余量。
# 3 m/s 以上仍按实速查更长的包络，供过冲时的末级检查。
_STOP_ENVELOPE = ((0., NEAR_STOP_M), (1., 1.60), (1.30, 2.10), (1.45, 2.40), (2., 4.10),
                  (2.50, 5.55), (2.80, 6.25), (3., 6.85), (3.15, 7.25), (3.30, 8.00))


def command_limits(pace, speed=None, *, yaw_limit=None):
    default_speed, yaw = PACE_LIMITS[pace]
    speed = default_speed if speed is None else speed
    if yaw_limit is not None:
        if not 0. < yaw_limit <= (1.2 if pace == 'guided' else PACE_LIMITS['smoke'][1]):
            raise ValueError('偏航上限须在 当前试验档范围内')
        yaw = yaw_limit
    return speed, yaw


def motion_yaw_limit(yaw_limit, speed, measured_speed=0.):
    """同时约束侧向加速度与切到原地对正时的余速。"""
    measured_speed = abs(measured_speed)
    if abs(speed) <= 1e-6 and measured_speed > ROTATION_DRIFT_MAX_SPEED_M_S:
        # 余速还在时沿用旧转向试验已覆盖的角速度，近停后逐渐恢复原地转向能力。
        blend = min(1., (measured_speed-ROTATION_DRIFT_MAX_SPEED_M_S)
                    /(SPIN_TRANSITION_SPEED_M_S-ROTATION_DRIFT_MAX_SPEED_M_S))
        yaw_limit -= blend*max(0., yaw_limit-SPIN_TRANSITION_YAW_RAD_S)
    effective_speed = max(abs(speed), measured_speed)
    return min(yaw_limit, NAV_LATERAL_ACCEL_M_S2/effective_speed) if effective_speed else yaw_limit


def uses_rotation_zone(command, measured_speed):
    return command[0] == 0. and abs(command[1]) > .025 and measured_speed <= STOPPED_SPEED_M_S


def braking_distance_m(speed):
    for (v0, d0), (v1, d1) in zip(_STOP_ENVELOPE, _STOP_ENVELOPE[1:]):
        if speed <= v1:
            return d0 + (d1-d0)*(speed-v0)/(v1-v0)
    return _STOP_ENVELOPE[-1][1]


def obstacle_lookahead_m(speed):
    # 保留 2–3 m/s 档已验收的绕行前视，快停距离缩短时仍可提前发现障碍。
    fast_lookahead = 4.10 + (8.00-4.10)*(min(speed, 3.)-2.)
    return max(fast_lookahead, braking_distance_m(speed))


def speed_for_clearance(clearance):
    if not math.isfinite(clearance) or clearance <= NEAR_STOP_M:
        return 0.
    for (v0, d0), (v1, d1) in zip(_STOP_ENVELOPE, _STOP_ENVELOPE[1:]):
        if clearance <= d1:
            speed = v0 + (v1-v0)*(clearance-d0)/(d1-d0)
            return min(_MAX_PLANNED_SPEED_M_S, speed)
    return _MAX_PLANNED_SPEED_M_S


def planning_speed_cap(clearance, cap, measured_speed, *, commanded_speed=0.):
    """接近制动速度上限时，给 DWB 限速生效留出两拍行程。"""
    if (clearance is None or measured_speed < 1. or cap < .30
            or cap > max(measured_speed, commanded_speed)+.20):
        return cap
    preview = speed_for_clearance(clearance-DWB_SPEED_PREVIEW_S*measured_speed)
    # Humble 的零限速表示取消限速。停车仍由最终速度裁决执行。
    return min(cap, max(.05, math.floor(preview*20.+1e-6)/20.))


def passage_monitor_allowed(status, measured_speed, requested_speed):
    # 实速按平移速度模长计算。超过 1 m/s 或指令超限时，继续使用常规前进监控区。
    return (status == "PASSAGE" and 0. <= measured_speed <= 1.
            and 0. < requested_speed <= PASSAGE_SPEED_M_S + 1e-6)


def braking_half_width_m(max_speed):
    # 低速使用足迹外接圆加约 5 cm 余量。较快工况沿用原制动走廊的宽度。
    return PASSAGE_HALF_WIDTH_M if max_speed <= 1. else GUIDED_STOP_HALF_WIDTH_M


def corridor_guide_clearance_m(max_speed):
    # 规划留出低速跟踪偏差，最终足迹和制动保护另行按实测扫掠。
    return max(.60, braking_half_width_m(max_speed) + .12)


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
    blocked = (costs >= NAV2_LETHAL_COST).any(axis=1) | (costs[:, np.abs(offsets) <= .24] < 0).any(axis=1)
    hits = advance[blocked]
    return float(min(lookahead, hits[0]-step if len(hits) else lookahead))


def rotation_is_blocked(grid, xy, yaw, measured_yaw_rate, commanded_yaw_rate, *, drift_m=0.):
    # 栅格单元角可能先于中心进入扫掠圆，多检查半格对角。
    radius = ROTATION_RADIUS_M + grid.resolution/math.sqrt(2.)
    position = np.asarray(xy)
    extent = radius+math.sqrt(2.)*drift_m
    low = grid.indices(position-extent)
    high = grid.indices(position+extent)+1
    if (low < 0).any() or (high > grid.costs.shape).any() or grid.costs[tuple(grid.indices(position))] < 0:
        return True
    region = grid.costs[low[0]:high[0], low[1]:high[1]]
    occupied = grid.centers(np.argwhere(region >= NAV2_LETHAL_COST)+low)
    if (np.linalg.norm(occupied-position, axis=1) <= radius+drift_m).any():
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
    if not drift_m:
        return bool(((x >= -.19) & (x <= .23) & (np.abs(y) <= .23)).any())
    # 余动足迹与未知方格按四条分离轴检查，避免只看格心漏掉边缘相交。
    cos_abs, sin_abs = np.abs(angles_cos), np.abs(angles_sin)
    cell = .5*grid.resolution
    projection = cell*(cos_abs+sin_abs)
    half_x, half_y = .21+drift_m, .23+drift_m
    return bool(((np.abs(x-.02) <= half_x+projection)
                 & (np.abs(y) <= half_y+projection)
                 & (np.abs(unknown[:, 0, None]-.02*angles_cos) <= half_x*cos_abs+half_y*sin_abs+cell)
                 & (np.abs(unknown[:, 1, None]-.02*angles_sin) <= half_x*sin_abs+half_y*cos_abs+cell)).any())


def braking_clearance(grid, xy, yaw, odom_twist, command, max_speed, *, alignment=False):
    """检查候选速度及残余实速。返回净空、候选限速、所需前视和停车判定。"""
    vx, vy, measured_yaw_rate = odom_twist
    measured_speed = math.hypot(vx, vy)
    speed, yaw_rate = command
    half_width = braking_half_width_m(max(max_speed, measured_speed))
    turning_in_place = alignment or (speed == 0. and abs(yaw_rate) > .025)
    drift = 0.
    if speed == 0. and abs(yaw_rate) > .025 and STOPPED_SPEED_M_S < measured_speed <= ROTATION_DRIFT_MAX_SPEED_M_S:
        # 近停对正仍有位置保持和轮胎余动。按余动扩张扫掠足迹，
        # 车仍在运动时由前向 Collision Monitor 同时检查。
        drift = (ROTATION_DRIFT_MARGIN_M + ROTATION_DRIFT_SETTLE_S*measured_speed
                 + measured_speed**2/(2*NAV_LINEAR_ACCEL_M_S2))
    if (turning_in_place or abs(measured_yaw_rate) > .025) and rotation_is_blocked(
            grid, xy, yaw, measured_yaw_rate, yaw_rate, drift_m=drift):
        return None, 0., 0., True
    if drift:
        return None, max_speed, drift, False
    # 前向制动由 DWB 候选筛选负责。保留原地对正和转动时的余速检查。
    if not turning_in_place:
        return None, max_speed, 0., False
    measured_clearance, measured_reach = None, 0.
    # 即使新指令没有前进，已在运动的车也需要保留原运动方向的制动空间。
    if measured_speed > STOPPED_SPEED_M_S:
        measured_reach = braking_distance_m(measured_speed)
        direction = yaw + math.atan2(vy, vx)
        curvature = measured_yaw_rate/measured_speed
        # V3 制动时偏航可先于纵向速度衰减。同时覆盖当前曲率、偏航衰减和直线残余运动。
        curves = (0., .5*curvature, curvature) if abs(curvature) > 1e-6 else (0.,)
        if turning_in_place and abs(yaw_rate) > .025:
            # 线角联合指令按普通减速参考估计余速，另外预留平滑与控制滞后的行程。
            measured_reach = max(measured_reach, NEAR_STOP_M+.60*measured_speed
                                 +measured_speed**2/(2*NAV_LINEAR_ACCEL_M_S2))
            # 线速度下降后，同一偏航速度对应更大的曲率。覆盖从直行到减速弧线的扫掠。
            turn_curvature = yaw_rate/measured_speed
            curves = (*curves, .5*turn_curvature, turn_curvature, 1.5*turn_curvature, 2.*turn_curvature)
        measured_clearance = min(observed_forward_clearance(
            grid, xy, direction, measured_reach+grid.resolution, curve,
            half_width=half_width, turning_distance=measured_reach-NEAR_STOP_M) for curve in curves)
        if measured_clearance <= measured_reach:
            return measured_clearance, 0., measured_reach, True

    if turning_in_place:
        return measured_clearance, max_speed, measured_reach, False

    curvature = yaw_rate/speed if speed > 0. else 0.
    # 搜查范围覆盖规划预留。最终裁决仍由原始净空和制动包络决定。
    lookahead = braking_distance_m(max_speed)+2.*grid.resolution+DWB_SPEED_PREVIEW_S*max_speed
    command_reach = braking_distance_m(speed)
    clearance = observed_forward_clearance(
        grid, xy, yaw, lookahead, curvature, half_width=half_width, turning_distance=command_reach-NEAR_STOP_M)
    cap = math.floor(speed_for_clearance(clearance)*20.+1e-6)/20.
    return clearance, min(max_speed, cap), braking_distance_m(max(measured_speed, speed)), cap == 0.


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
    FALL_RECOVERY = "FALL_RECOVERY"


class ClearanceStopRelease:
    """高速净空停车后，用两组更新的观测确认放行。"""

    def __init__(self):
        self.blocked_at = None
        self.first_clear = None

    def hold(self, map_stamp, depth_stamp, *, trigger, clear):
        if trigger or (self.blocked_at is not None and not clear):
            self.blocked_at = map_stamp, depth_stamp
            self.first_clear = None
        if self.blocked_at is None:
            return False
        if clear and map_stamp > self.blocked_at[0] and depth_stamp > self.blocked_at[1]:
            if self.first_clear is None:
                self.first_clear = map_stamp, depth_stamp
            elif map_stamp > self.first_clear[0] and depth_stamp > self.first_clear[1]:
                self.blocked_at = self.first_clear = None
                return False
        return True


@dataclass
class Timed:
    received: float = -math.inf
    valid: bool = True


def input_age(now, received, ros_now=None):
    # A ROS stamp has nanosecond resolution. Avoid rounding a boundary such as
    # 4.4 - 4.2 up past the exact 200 ms limit. Keep the steady-clock path intact.
    if ros_now is None:
        return now - received
    return round(ros_now - received, 9) if ros_now >= received else math.inf


@dataclass(frozen=True)
class InputTimeouts:
    depth: float = .20
    odom: float = .15
    reference: float = .60
    command: float = .15

    def check(self, now, depth, odom, reference, command, *, ros_now=None):
        signals = (
            (depth, self.depth, State.DEPTH_STALE, State.DEPTH_INVALID),
            (odom, self.odom, State.ODOM_STALE, State.ODOM_INVALID),
            (reference, self.reference, State.REFERENCE_STALE, State.REFERENCE_INVALID),
            (command, self.command, State.COMMAND_STALE, State.COMMAND_INVALID),
        )
        for signal, timeout, stale, invalid in signals:
            if input_age(now, signal.received, ros_now) > timeout:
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
    return min(speed_m_s, limits[0]), limits[1]


def supported_velocity(command, limits=PACE_LIMITS["smoke"], *, measured_speed=0.):
    speed, yaw_rate = command
    max_speed, yaw_limit = limits
    return (0. <= speed <= max_speed + 1e-6 and math.isfinite(measured_speed)
            and abs(yaw_rate) <= motion_yaw_limit(yaw_limit, speed, measured_speed) + 1e-6)


def filter_velocity(state, filtered, raw, limits=PACE_LIMITS["smoke"], *, measured_speed=0.):
    # 制动净空按当前原始指令计算。过滤后的有效运动须使用同一组线角速度。
    if (state == State.READY and filtered == raw
            and supported_velocity(raw, limits, measured_speed=measured_speed)):
        return raw
    return 0., 0.


def detour_speed(grid, xy, yaw, heading_error, limit):
    """在绕行入口按当前车头方向留出改向距离。只改变 DWB 采样上限。"""
    if heading_error is None or abs(heading_error) <= .12 or limit <= .30:
        return limit
    # 仅检查当前行进方向上的实占格。旁侧已绕开的箱体不继续限速。
    cells = grid.centers(np.argwhere(grid.costs >= NAV2_LETHAL_COST))
    direction = np.array((math.cos(yaw), math.sin(yaw)))
    offsets = cells - xy
    along = offsets @ direction
    lateral = offsets[:, 1]*direction[0] - offsets[:, 0]*direction[1]
    corner = grid.resolution/math.sqrt(2.)
    ahead = along[(along > 0.) & (np.abs(lateral) <= ROTATION_STOP_RADIUS_M+corner)]
    if not len(ahead):
        return limit
    # 转弯前不能把即将获得的偏航当成已实现。额外预留角度修正与指令生效时间。
    distance = float(ahead.min()) - corner
    margin = min(1., (abs(heading_error)-.12)/.5)
    approach = speed_for_clearance(distance - .35*margin)
    return min(limit, max(.30, approach))
