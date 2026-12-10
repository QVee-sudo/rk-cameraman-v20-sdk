"""从二维人物框和底盘系视线计算跟随意图。"""
from dataclasses import dataclass, replace
from enum import Enum
import math


# 开阔地初始静立标定，比例为 (框宽/图宽)/(框高/图高)。
NOMINAL_NORMALIZED_BOX_ASPECT = .2434
NOMINAL_ASPECT_ROOT = math.sqrt(NOMINAL_NORMALIZED_BOX_ASPECT)
MAX_VISUAL_SPEED_M_S = 3.5
TURN_LOOKAHEAD_S = .30
MAX_BEARING_LEAD_RAD = .15
GIMBAL_NEAR_STOP_RAD = .32
HOLD_ALIGN_ENTER_RAD = .10
HOLD_ALIGN_EXIT_RAD = .07
HOLD_ALIGN_OUTWARD_RAD_S = .25


def bearing_from_box(box_xyxy, intrinsics, base_from_optical):
    """用同拍实测云台姿态将图像中心射线旋至车身坐标系。"""
    left, top, right, bottom = box_xyxy
    fx, fy, cx, cy = intrinsics
    if not all(map(math.isfinite, (*box_xyxy, *intrinsics))) or min(fx, fy) <= 0.:
        return None
    ray = (((left+right)*.5-cx)/fx, ((top+bottom)*.5-cy)/fy, 1.)
    forward, lateral = (sum(element*ray_i for element, ray_i in zip(row, ray))
                        for row in base_from_optical[:2])
    if not math.isfinite(forward) or not math.isfinite(lateral) or forward <= 0.:
        return None
    return math.atan2(lateral, forward)


class FollowMode(str, Enum):
    STOP = "STOP"
    FOLLOW = "FOLLOW"
    TURN_ONLY = "TURN_ONLY"


@dataclass(frozen=True)
class FollowIntent:
    mode: FollowMode
    speed_m_s: float = 0.
    yaw_rate_rad_s: float = 0.
    bearing_rad: float | None = None
    height_fraction: float | None = None
    filtered_height_fraction: float | None = None
    reason: str = ""
    area_scale: float | None = None
    filtered_area_scale: float | None = None
    control_height_fraction: float | None = None


@dataclass(frozen=True)
class FollowIntentSettings:
    target_height_fraction: float = .46
    size_gain_m_s: float = 4.
    size_integral_gain_m_s2: float = 2.8
    scale_rate_gain_m: float = 0.
    closing_gain_s: float = .8
    approach_stop_s: float = .65
    max_speed_m_s: float = .30
    size_stop_log: float = .035
    size_start_log: float = .075
    raw_size_stop_ratio: float = 1.035
    filter_tau_s: float = .24
    yaw_gain_s_inv: float = 1.4
    max_yaw_rate_rad_s: float = .35
    bearing_deadband_rad: float = .03
    turn_only_rad: float = .60
    bearing_hysteresis_rad: float = .08
    alignment_margin_rad: float = .24
    align_release_rad: float = .14
    scale_metric: str = "area"
    loss_grace_s: float = 0.
    confirmation_frames: int = 2
    early_alignment: bool = False

    def __post_init__(self):
        positive = (self.size_gain_m_s, self.max_speed_m_s, self.filter_tau_s,
                    self.yaw_gain_s_inv, self.max_yaw_rate_rad_s)
        if (any(not math.isfinite(value) or value <= 0. for value in positive)
                or not 0. <= self.size_integral_gain_m_s2 < math.inf
                or not 0. <= self.scale_rate_gain_m < math.inf
                or not 0. <= self.closing_gain_s < math.inf
                or not 0. <= self.approach_stop_s < math.inf
                or not 0. < self.target_height_fraction < 1.
                or not 0. <= self.size_stop_log < self.size_start_log < math.inf
                or not 1. <= self.raw_size_stop_ratio < math.inf
                or not 0. <= self.bearing_deadband_rad < self.turn_only_rad < math.pi/2
                or not 0. <= self.bearing_hysteresis_rad < self.turn_only_rad-self.bearing_deadband_rad
                or not self.bearing_deadband_rad < self.align_release_rad < self.alignment_margin_rad < math.pi/2
                or not 0. <= self.loss_grace_s <= .20
                or type(self.confirmation_frames) is not int or self.confirmation_frames < 2
                or self.scale_metric not in ("area", "height")):
            raise ValueError("视觉尺度、滤波或速度参数无效")


class FollowIntentController:
    """归一化框尺度决定前进意图，已补偿的底盘系视线决定方向。"""

    def __init__(self, settings=FollowIntentSettings()):
        self.settings = settings
        self.reset()

    def reset(self):
        self._time_s = None
        self._last_valid_s = None
        self._raw_bearing = None
        self._valid_frames = 0
        self._size_integral = 0.
        self._last = FollowIntent(FollowMode.STOP, reason="TARGET_LOST")

    def _stop(self, time_s, reason):
        self.reset()
        self._time_s = time_s
        self._last = FollowIntent(FollowMode.STOP, reason=reason)
        return self._last

    def update(self, time_s, box_xyxy, image_size=None, bearing_rad=None, *, gimbal_yaw_rad=0.):
        """bearing_rad 为已补偿的前半平面底盘视线角，左正右负。"""
        if not math.isfinite(time_s) or time_s < 0.:
            raise ValueError("视觉帧时间无效")
        settings = self.settings
        if self._time_s is not None:
            if time_s < self._time_s or time_s-self._time_s > .60:
                self.reset()
            elif time_s == self._time_s and box_xyxy is not None:
                return self._last
        if box_xyxy is None:
            if (self._valid_frames >= settings.confirmation_frames and self._last_valid_s is not None
                    and 0. < time_s-self._last_valid_s <= settings.loss_grace_s+1e-9):
                # 适配器仅保留尚未过期的上一条参考，不给失效观测续期。
                return replace(self._last, reason="TARGET_GAP")
            return self._stop(time_s, "TARGET_LOST")

        width, height = image_size
        left, top, right, bottom = box_xyxy
        values = (width, height, left, top, right, bottom)
        if (not all(map(math.isfinite, values))
                or not 0. <= left < right <= width or not 0. <= top < bottom <= height):
            return self._stop(time_s, "INVALID_IMAGE_GEOMETRY")
        using_area = settings.scale_metric == "area"
        horizontal_clip = left < 1. or right > width-1.
        if top < 1. or bottom > height-1. or (using_area and horizontal_clip):
            # 边缘裁切缩小可见面积，避免将截断误判为目标远离。
            if (settings.early_alignment and horizontal_clip and self._valid_frames >= settings.confirmation_frames
                    and bearing_rad is not None and settings.alignment_margin_rad <= abs(bearing_rad) < math.pi/2):
                steer = math.copysign(min(settings.max_yaw_rate_rad_s, settings.yaw_gain_s_inv*abs(bearing_rad)),
                                      bearing_rad)
                self._time_s = self._last_valid_s = time_s
                self._raw_bearing = bearing_rad
                self._size_integral = 0.
                self._last = FollowIntent(FollowMode.TURN_ONLY, yaw_rate_rad_s=steer,
                                          bearing_rad=bearing_rad, reason="BOX_CLIPPED_ALIGNMENT")
                return self._last
            return self._stop(time_s, "BOX_CLIPPED")
        if bearing_rad is None or not -math.pi/2 < bearing_rad < math.pi/2:
            return self._stop(time_s, "INVALID_BEARING")

        previous = self._last
        height_fraction = (bottom-top)/height
        area_scale = math.sqrt((right-left)/width*height_fraction)
        raw_bearing = bearing = bearing_rad
        dt = 0. if self._time_s is None else time_s-self._time_s
        if previous.filtered_height_fraction is None:
            filtered_height = height_fraction
            filtered_area = area_scale
        else:
            blend = -math.expm1(-dt/settings.filter_tau_s)
            filtered_height = previous.filtered_height_fraction + blend*(height_fraction-previous.filtered_height_fraction)
            filtered_area = previous.filtered_area_scale + blend*(area_scale-previous.filtered_area_scale)
            bearing = previous.bearing_rad + blend*(bearing-previous.bearing_rad)
        # 除以固定参考比例只调整尺度单位。对数比和变化率仍由面积决定。
        if using_area:
            control_height = area_scale/NOMINAL_ASPECT_ROOT
            filtered_control_height = filtered_area/NOMINAL_ASPECT_ROOT
            previous_control_scale = previous.filtered_area_scale
            filtered_control_scale = filtered_area
        else:
            control_height = height_fraction
            filtered_control_height = filtered_height
            previous_control_scale = previous.filtered_height_fraction
            filtered_control_scale = filtered_height
        self._time_s = self._last_valid_s = time_s
        previous_raw, self._raw_bearing = self._raw_bearing, raw_bearing
        self._valid_frames = min(self._valid_frames+1, settings.confirmation_frames)

        speed = yaw_rate = 0.
        mode, reason = FollowMode.STOP, "ACQUIRING"
        if self._valid_frames >= settings.confirmation_frames:
            turn_threshold = settings.turn_only_rad
            if previous.mode == FollowMode.TURN_ONLY:
                turn_threshold = min(settings.align_release_rad, turn_threshold-settings.bearing_hysteresis_rad)
            near_gimbal_limit = (abs(gimbal_yaw_rad) >= settings.alignment_margin_rad
                                 and abs(raw_bearing) >= settings.alignment_margin_rad
                                 and gimbal_yaw_rad*raw_bearing > 0. and raw_bearing*bearing > 0.)
            # 有行进空间时先走弧线。云台余量很小且视线偏离较大时才请求原地对正。
            gimbal_exhausted = (near_gimbal_limit and abs(gimbal_yaw_rad) >= GIMBAL_NEAR_STOP_RAD
                                and abs(raw_bearing) >= .8*settings.turn_only_rad)
            steering_bearing = bearing
            outward = (raw_bearing-previous_raw)/dt if previous_raw is not None else 0.
            lead = max(-MAX_BEARING_LEAD_RAD, min(MAX_BEARING_LEAD_RAD, outward*TURN_LOOKAHEAD_S))
            if raw_bearing*bearing > 0. and outward*raw_bearing > 0.:
                # 横移中的目标在下一帧会继续偏向侧面。只在同侧外移时加有限提前量。
                steering_bearing = raw_bearing+lead
            predicted_bearing = raw_bearing+lead
            parked_for_scale = previous.reason in ("SCALE_HOLD", "SCALE_APPROACH_STOP")
            holding_turn = (previous.reason == "VISIBLE_HOLD_ALIGNMENT" and
                            previous.bearing_rad*predicted_bearing > 0. and
                            abs(predicted_bearing) >= HOLD_ALIGN_EXIT_RAD)
            outward_at_hold = (parked_for_scale and abs(outward) >= HOLD_ALIGN_OUTWARD_RAD_S
                               and outward*predicted_bearing > 0.
                               and abs(predicted_bearing) >= HOLD_ALIGN_ENTER_RAD)
            hold_align = (settings.early_alignment and control_height >= .90*settings.target_height_fraction
                          and (outward_at_hold or holding_turn))
            near_edge = (settings.early_alignment and abs((left+right)*.5/width-.5) >= .30
                         and abs(raw_bearing) >= settings.alignment_margin_rad)
            at_follow_scale = (filtered_control_height >= settings.target_height_fraction
                               and (abs(bearing) >= settings.alignment_margin_rad or near_edge))
            if hold_align:
                bearing = steering_bearing = predicted_bearing
            elif near_edge and at_follow_scale:
                # 停在构图尺度附近时，角度跟踪可先于平移参考恢复。
                bearing = steering_bearing
            yaw_error = math.copysign(max(0., abs(steering_bearing)-settings.bearing_deadband_rad), steering_bearing)
            steer = math.copysign(min(settings.max_yaw_rate_rad_s, settings.yaw_gain_s_inv*abs(yaw_error)), yaw_error)
            growth = math.log(filtered_control_scale/previous_control_scale)/dt if previous_control_scale else 0.
            approach = previous.speed_m_s > .45 or previous.reason == "SCALE_APPROACH_STOP"
            if hold_align:
                mode, yaw_rate, reason = FollowMode.TURN_ONLY, steer, "VISIBLE_HOLD_ALIGNMENT"
            elif abs(bearing) >= turn_threshold or gimbal_exhausted or at_follow_scale:
                mode, yaw_rate = FollowMode.TURN_ONLY, steer
                reason = "GIMBAL_YAW_MARGIN" if near_gimbal_limit else "ALIGNMENT_REQUIRED"
            elif (approach and growth > .14
                    and math.log(settings.target_height_fraction/control_height) <= settings.approach_stop_s*growth):
                reason = "SCALE_APPROACH_STOP"
                if (near_gimbal_limit and outward*raw_bearing > 0. and previous.mode == FollowMode.FOLLOW
                        and control_height < .85*settings.target_height_fraction):
                    # 横移中的框短时变宽时先减速走弧线。框接近构图目标后仍让位给停车。
                    mode, reason, yaw_rate = FollowMode.FOLLOW, "LATERAL_APPROACH", steer
                    speed = min(.8*previous.speed_m_s, 1.3)
            else:
                # 对数比值衡量构图偏差，不将画面尺度换算为人与车的米制距离。
                size_error = math.log(settings.target_height_fraction/filtered_control_height)
                moving = previous.mode == FollowMode.FOLLOW
                reason = "SCALE_HOLD"
                # 框正在变小就提前跟进，框迅速变大就收回速度。保留小速率死区排除步态抖动。
                scale_rate = math.copysign(max(0., abs(growth)-.12), growth)
                scale_correction = max(-.65, min(.65, -settings.scale_rate_gain_m*scale_rate))
                departing = scale_correction > 0. and size_error > settings.size_stop_log
                # 尺度的小幅波动先过滤，显著过大则当帧撤销。
                scale_allows_motion = (filtered_control_height < settings.target_height_fraction
                                       and control_height < settings.raw_size_stop_ratio*settings.target_height_fraction)
                if scale_allows_motion and (moving or departing or size_error > settings.size_start_log):
                    error = size_error-settings.size_stop_log
                    proportional = settings.size_gain_m_s*error
                    # 仅积分图像尺度误差，补偿跟随移动目标时的稳态构图偏差。
                    # 正向限幅时停止继续积累，失观测或到位后清除历史量。
                    if error < 0. or proportional+self._size_integral+scale_correction < settings.max_speed_m_s:
                        correction = self._size_integral + settings.size_integral_gain_m_s2*error*dt
                        self._size_integral = max(0., min(settings.max_speed_m_s, correction))
                    # 人物框变大时提前收回前进量。使用滤波后的对数尺度变化率，
                    # 保持接近时的减速判据独立于人物的真实距离。
                    goal = (proportional+self._size_integral+scale_correction)/(1.+settings.closing_gain_s*max(0., growth))
                    forward_weight = max(0., math.cos(max(abs(bearing), abs(steering_bearing))))
                    speed = max(0., min(settings.max_speed_m_s, goal))*forward_weight
                    if speed > 0.:
                        mode, reason, yaw_rate = FollowMode.FOLLOW, "FOLLOWING", steer
            if mode == FollowMode.STOP and near_gimbal_limit:
                mode, yaw_rate, reason = FollowMode.TURN_ONLY, steer, "GIMBAL_YAW_MARGIN"
        if mode != FollowMode.FOLLOW:
            self._size_integral = 0.
        self._last = FollowIntent(mode, speed, yaw_rate, bearing, height_fraction, filtered_height, reason,
                                  area_scale=area_scale, filtered_area_scale=filtered_area,
                                  control_height_fraction=control_height)
        return self._last
