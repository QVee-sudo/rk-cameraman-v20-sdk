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
# 对连续横移补偿视线角速度，角度前馈受偏航上限约束。
SIGHT_FILTER_S = .20
SIGHT_RATE_GAIN = .80
TURN_MIN_SPEED_FRACTION = .28
HOLD_ALIGN_ENTER_RAD = .10
HOLD_ALIGN_EXIT_RAD = .07
HOLD_ALIGN_OUTWARD_RAD_S = .25
# 将图像尺度变化率换成速度修正的标定增益，不使用目标距离或地图位置。
PACE_SCALE_GAIN_M = 2.4
PACE_FILTER_S = .18
PACE_CHANGE_DEADBAND_S_INV = .08
PACE_MOVING_M_S = .18
# 人物框迅速放大时，按抵达构图尺度的时间连续收速。时间单位为秒。
# 只收回远距离追赶的速度余量。按目标框高归一化，避免把绝对像素写死。
CHASE_TAPER_START = .37
CHASE_TAPER_GAIN = 2.0
CHASE_CRUISE_FRACTION = .60
APPROACH_STOP_S = 1.20
APPROACH_TAPER_S = 1.40


def bearing_from_box(box_xyxy, intrinsics, base_from_optical, *, allow_side=False):
    """用同拍实测云台姿态将图像中心射线旋至车身坐标系。"""
    left, top, right, bottom = box_xyxy
    fx, fy, cx, cy = intrinsics
    if not all(map(math.isfinite, (*box_xyxy, *intrinsics))) or min(fx, fy) <= 0.:
        return None
    ray = (((left+right)*.5-cx)/fx, ((top+bottom)*.5-cy)/fy, 1.)
    forward, lateral = (sum(element*ray_i for element, ray_i in zip(row, ray))
                        for row in base_from_optical[:2])
    if not math.isfinite(forward) or not math.isfinite(lateral) or math.hypot(forward, lateral) < 1e-8 or (forward <= 0. and not allow_side):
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
    pan_margin_rad: float = GIMBAL_NEAR_STOP_RAD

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
        self._crop_count = 0
        self._world_sight = None
        self._sight_rate = 0.
        self._valid_frames = 0
        self._size_integral = 0.
        self._approach_risk = 0.
        self._crossing_risk = 0.
        self._turn_exit_s = 0.
        self._pace_m_s = 0.
        self._scale_rate_s_inv = 0.
        self._last = FollowIntent(FollowMode.STOP, reason="TARGET_LOST")

    def set_target_height_fraction(self, target):
        if target != self.settings.target_height_fraction:
            self.settings = replace(self.settings, target_height_fraction=target)
            # 位置变化仍沿用当前图像滤波和锁定状态，旧尺度的积分不再适用。
            self._size_integral = 0.

    def _stop(self, time_s, reason):
        self.reset()
        self._time_s = time_s
        self._last = FollowIntent(FollowMode.STOP, reason=reason)
        return self._last

    def _cropped_direction(self, time_s, bearing, horizontal_clip):
        """身份关联通过后，连续看到完整左右边界才重建方向。禁止用残框恢复前进。"""
        settings = self.settings
        dt = time_s-self._time_s if self._time_s is not None else 0.
        continuous = 0. < dt <= .20+1e-9 and self._crop_count > 0
        count = self._crop_count if continuous else 0
        confirmed = count >= settings.confirmation_frames
        if horizontal_clip and not confirmed:
            return self._stop(time_s, "BOX_CLIPPED")
        rate = (bearing-self._raw_bearing)/dt if continuous else 0.
        keep_turn = continuous and self._last.mode == FollowMode.TURN_ONLY
        self._stop(time_s, "BOX_CLIPPED")
        self._crop_count = min(settings.confirmation_frames, count+1)
        self._raw_bearing = bearing
        if self._crop_count < settings.confirmation_frames:
            return self._last
        # 只对离开中心的视线提前。向中心回摆的目标不必追着原方向旋转。
        outward = rate*bearing > 0.
        lookahead = min(MAX_BEARING_LEAD_RAD, abs(rate)*TURN_LOOKAHEAD_S) if outward else 0.
        angle = abs(bearing)+lookahead
        if angle >= settings.alignment_margin_rad and (outward or keep_turn):
            yaw = min(settings.max_yaw_rate_rad_s, settings.yaw_gain_s_inv*angle)
            self._last = FollowIntent(FollowMode.TURN_ONLY, yaw_rate_rad_s=math.copysign(yaw, bearing),
                                      bearing_rad=bearing, reason="BOX_CLIPPED_ALIGNMENT")
        return self._last

    @property
    def sight_rate_rad_s(self):
        return self._sight_rate

    def update_for_planner(self, *args, **kwargs):
        """给局部规划器的速度上限与方向建议，允许 DWB 在同一拍比较直行、转弯和旋转。"""
        return self.update(*args, **kwargs, joint_planning=True)

    def update(self, time_s, box_xyxy, image_size=None, bearing_rad=None, *, gimbal_yaw_rad=0.,
               measured_forward_speed_m_s=None, base_yaw_rad=None, joint_planning=False):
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
        # 侧后方仍能取景。只允许经连续观测确认的原地转向，不能产生平移参考。
        if joint_planning and bearing_rad is not None and math.pi/2 <= abs(bearing_rad) < math.pi:
            if (self._raw_bearing is None or self._raw_bearing*bearing_rad <= 0.
                    or self._time_s is None or time_s-self._time_s > .20+1e-9):
                self.reset()
            self._time_s = self._last_valid_s = time_s
            self._raw_bearing = bearing_rad
            self._valid_frames += 1
            self._size_integral = self._sight_rate = 0.
            self._last = FollowIntent(FollowMode.STOP, reason="SIDE_CONFIRM")
            if self._valid_frames >= settings.confirmation_frames:
                self._last = FollowIntent(FollowMode.TURN_ONLY, bearing_rad=bearing_rad,
                    yaw_rate_rad_s=math.copysign(settings.max_yaw_rate_rad_s, bearing_rad), reason="SIDE_ALIGN")
            return self._last
        using_area = settings.scale_metric == "area"
        horizontal_clip = left < 1. or right > width-1.
        if top < 1. or bottom > height-1. or (using_area and horizontal_clip):
            # 边缘裁切缩小可见面积，避免将截断误判为目标远离。
            # 顶部或底部裁边也会破坏面积测量，但仍可用可信的水平角做纯对正。
            moving_across = (base_yaw_rad is not None and math.isfinite(base_yaw_rad)
                             and bearing_rad is not None and abs(bearing_rad) >= .8*settings.turn_only_rad)
            if (settings.early_alignment and (horizontal_clip or moving_across)
                    and self._valid_frames >= settings.confirmation_frames
                    and bearing_rad is not None and settings.alignment_margin_rad <= abs(bearing_rad) < math.pi/2):
                steer = math.copysign(min(settings.max_yaw_rate_rad_s, settings.yaw_gain_s_inv*abs(bearing_rad)),
                                      bearing_rad)
                self._time_s = self._last_valid_s = time_s
                self._raw_bearing = bearing_rad
                self._size_integral = 0.
                self._last = FollowIntent(FollowMode.TURN_ONLY, yaw_rate_rad_s=steer,
                                          bearing_rad=bearing_rad, reason="BOX_CLIPPED_ALIGNMENT")
                return self._last
            if (settings.early_alignment and base_yaw_rad is not None and math.isfinite(base_yaw_rad)
                    and bearing_rad is not None and abs(bearing_rad) < math.pi/2):
                return self._cropped_direction(time_s, bearing_rad, horizontal_clip)
            return self._stop(time_s, "BOX_CLIPPED")
        self._crop_count = 0
        if bearing_rad is None or not -math.pi/2 < bearing_rad < math.pi/2:
            return self._stop(time_s, "INVALID_BEARING")
        if measured_forward_speed_m_s is not None and not math.isfinite(measured_forward_speed_m_s):
            return self._stop(time_s, "INVALID_BASE_SPEED")

        if base_yaw_rad is not None and not math.isfinite(base_yaw_rad):
            return self._stop(time_s, "INVALID_BASE_YAW")
        previous = self._last
        height_fraction = (bottom-top)/height
        area_scale = math.sqrt((right-left)/width*height_fraction)
        raw_bearing = bearing = bearing_rad
        dt = 0. if self._time_s is None else time_s-self._time_s
        # 将同拍机身朝向加回相对视线，避免把底盘本身的转动当成人物横移。
        sight = None if base_yaw_rad is None else base_yaw_rad+bearing_rad
        if (sight is None or self._world_sight is None or not 0. < dt <= .20+1e-9
                or previous.filtered_height_fraction is None):
            self._sight_rate = 0.
        else:
            rate = math.remainder(sight-self._world_sight, math.tau)/dt
            bound = 2. if joint_planning else settings.max_yaw_rate_rad_s
            bounded = min(bound, max(-bound, rate))
            self._sight_rate += -math.expm1(-dt/SIGHT_FILTER_S)*(bounded-self._sight_rate)
        self._world_sight = sight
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
        growth = 0.
        if previous_control_scale:
            growth = math.log(filtered_control_scale/previous_control_scale)/dt
            self._scale_rate_s_inv += blend*(growth-self._scale_rate_s_inv)
        else:
            self._scale_rate_s_inv = 0.

        speed = yaw_rate = 0.
        exit_s, self._turn_exit_s = self._turn_exit_s, 0.
        mode, reason = FollowMode.STOP, "ACQUIRING"
        if self._valid_frames >= settings.confirmation_frames:
            near_gimbal_limit = (abs(gimbal_yaw_rad) >= settings.alignment_margin_rad
                                 and abs(raw_bearing) >= settings.alignment_margin_rad
                                 and gimbal_yaw_rad*raw_bearing > 0. and raw_bearing*bearing > 0.)
            # 有行进空间时先走弧线。云台余量很小且视线偏离较大时才请求原地对正。
            gimbal_exhausted = (near_gimbal_limit and abs(gimbal_yaw_rad) >= settings.pan_margin_rad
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
            moving_arc = (settings.early_alignment and measured_forward_speed_m_s is not None
                          and not near_edge and not hold_align and not at_follow_scale
                          and max(control_height, filtered_control_height) < .90*settings.target_height_fraction)
            if moving_arc and previous.mode == FollowMode.FOLLOW and measured_forward_speed_m_s > .20:
                # 车在转、人物仍完整可见时保留弧线。出画、构图过近和大偏角仍要求停车或对正。
                # 同侧视线扫速已接近偏航上限时，保留对正余量，避免车头跟不上云台。
                sweeping = (raw_bearing*self._sight_rate > 0.
                            and abs(self._sight_rate) >= .70*settings.max_yaw_rate_rad_s)
                if abs(raw_bearing) < settings.turn_only_rad and not sweeping:
                    gimbal_exhausted = False
            turn_threshold = settings.turn_only_rad
            if previous.mode == FollowMode.TURN_ONLY:
                turn_threshold -= settings.bearing_hysteresis_rad
                # 目标向限位内侧回到视野时，云台可以朝内退让，留出继续转向的空间。
                gimbal_has_room = (abs(gimbal_yaw_rad) < settings.pan_margin_rad
                                   or (raw_bearing*gimbal_yaw_rad > 0.
                                       and abs(raw_bearing) + settings.bearing_deadband_rad < abs(gimbal_yaw_rad)))
                # 完整的框持续变小且云台已有余量时，允许沿弧线追距并继续对正。
                moving_alignment = (settings.early_alignment and measured_forward_speed_m_s is not None
                                    and self._scale_rate_s_inv < -PACE_CHANGE_DEADBAND_S_INV
                                    and control_height <= filtered_control_height < .90*settings.target_height_fraction
                                    and gimbal_has_room and not near_edge
                                    and max(abs(raw_bearing), abs(steering_bearing)) < turn_threshold)
                if not moving_alignment:
                    turn_threshold = min(settings.align_release_rad, turn_threshold)
            approach = previous.speed_m_s > .45 or previous.reason == "SCALE_APPROACH_STOP"
            # 完整、未到构图尺度且仍有前进量的目标交给 DWB 连续选速。
            # 近人、裁边、无有效观测时沿用严格的禁止平移语义。
            if (joint_planning and measured_forward_speed_m_s is not None and base_yaw_rad is not None
                    and not hold_align and not at_follow_scale and
                    max(control_height, filtered_control_height) < settings.target_height_fraction):
                speed = self._follow_pace(dt, measured_forward_speed_m_s, bearing, steering_bearing,
                                          control_height, filtered_control_height, growth)
                # 人物折返时转身会使框宽缩小。用独立的框高变化率校验面积给出的速度，
                # 按逆框高短时线性变化估算达到目标尺度的时间，全程只用二维图像。
                # 记录显著逼近的短期风险。转身令框突然变窄时不要立刻再次加速。
                # 框持续变小时风险按时间衰减，不能依赖持续识别单一姿态。
                self._approach_risk *= math.exp(-dt/.8)
                # 近景按实际可见框高连续收掉追赶余量。人物转身变窄时，面积会低估接近程度。
                # 保留远景的追赶能力，不使用目标米制位置。
                fill = max(height_fraction, filtered_height)
                # 接近构图尺度时不要在人物停步前继续冲到最高速。滤波后的框高
                # 限制追赶量，原有面积主反馈、快速逼近、遮挡及裁边保护继续生效。
                excess = max(0., filtered_height/settings.target_height_fraction - CHASE_TAPER_START)
                chase = max(CHASE_CRUISE_FRACTION, 1.-CHASE_TAPER_GAIN*excess)
                speed = min(speed, settings.max_speed_m_s*chase)
                speed = min(speed, settings.max_speed_m_s * max(.54, 1.-3.5*max(0., fill-.30)))
                if previous.filtered_height_fraction and 0. < dt <= .20+1e-9:
                    rise = math.log(filtered_height/previous.filtered_height_fraction)/dt
                    # 小框从箱体上方露出时只有高度突增。用连续的原始框高做二次确认，
                    # 避免滤波器在框已稳定后仍把上一拍的突变外推成持续接近。
                    if fill < .32 and previous.height_fraction:
                        immediate = math.log(height_fraction/previous.height_fraction)/dt
                        rise = min(rise, max(0., immediate), .32)
                    if rise > PACE_CHANGE_DEADBAND_S_INV:
                        remaining = 1.-height_fraction/settings.target_height_fraction
                        time_left = remaining/rise
                        fraction = min(1., max(0., (time_left-APPROACH_STOP_S)/APPROACH_TAPER_S))
                        speed = min(speed, settings.max_speed_m_s*fraction)
                        if fill > .32 and time_left < 1.7:
                            self._approach_risk = 1.
                if self._approach_risk > 0.:
                    speed = min(speed, settings.max_speed_m_s*(1.-self._approach_risk))
                # 目标刚横穿视野时，其运动方向仍不确定。用最近视线横扫量和框高共同
                # 限制重新冲向人物的速度。小框远离或连续直行时自然恢复，可继续绕行。
                sweep = min(1., max(0., (abs(raw_bearing)-.40)/.35))
                near = min(1., max(0., (fill-.18)/.07))
                # 视野中仍占较大比例时保留横穿风险，小框跑远则在约半秒内解除。
                memory_s = .5+7.5*near
                self._crossing_risk = max(sweep, self._crossing_risk-dt/memory_s)
                # 在车头已转回目标方向时优先防止冲入其折返路线，侧向绕行仍留出速度。
                aligned = min(1., max(.0, (1.-abs(raw_bearing))/.65))
                conflict = min(1., 2.5*self._crossing_risk)*near*aligned
                speed = min(speed, settings.max_speed_m_s*(1.-.80*conflict))
                yaw_rate = steer
                # 静止对正时，人物转身导致框变窄。短暂的小前进量不应反复撤销正在执行的转向。
                # 视线回正、需要明显追距或已经向前运动时，仍交给 DWB 连续选弧线。
                if (previous.mode == FollowMode.TURN_ONLY and previous.bearing_rad*raw_bearing > 0.
                        and abs(raw_bearing) >= settings.turn_only_rad
                        and measured_forward_speed_m_s < .05 and speed >= .01):
                    # 人仍在同侧向外走且框高已接近构图尺度，先给车头转动空间。
                    receding_sideways = (outward*raw_bearing > 0. and fill >= .85*settings.target_height_fraction)
                    if speed <= .45 or receding_sideways:
                        self._turn_exit_s = exit_s + dt
                        if self._turn_exit_s < .30 or measured_forward_speed_m_s < -.02:
                            speed = 0.
                if speed >= .01:
                    mode, reason = FollowMode.FOLLOW, "FOLLOWING"
                elif abs(raw_bearing) >= settings.alignment_margin_rad:
                    mode, speed, reason = FollowMode.TURN_ONLY, 0., "VISIBLE_HOLD_ALIGNMENT"
                else:
                    speed, yaw_rate, reason = 0., 0., "SCALE_HOLD"
            elif hold_align:
                mode, yaw_rate, reason = FollowMode.TURN_ONLY, steer, "VISIBLE_HOLD_ALIGNMENT"
            elif abs(bearing) >= turn_threshold or gimbal_exhausted or at_follow_scale:
                mode, yaw_rate = FollowMode.TURN_ONLY, steer
                reason = "GIMBAL_YAW_MARGIN" if near_gimbal_limit else "ALIGNMENT_REQUIRED"
            elif measured_forward_speed_m_s is not None:
                speed = self._follow_pace(dt, measured_forward_speed_m_s, bearing, steering_bearing,
                                          control_height, filtered_control_height, growth)
                if moving_arc and speed > 0.:
                    # 有效外移视线优先转向。收速起点取云台余量警戒角的一半，
                    # 结束于原地对正角。速度只减不增，仍由 DWB 判定可行性。
                    angle = max(abs(bearing), abs(steering_bearing))
                    start = .5*settings.alignment_margin_rad
                    fraction = min(1., max(0., (angle-start)/(settings.turn_only_rad-start)))
                    # 绕行时画面里的人可能长期偏在一侧。只有完整小框、视线扫速低时，
                    # 才减轻由偏角引入的收速。保留尺度追近、横穿对正和底盘可行性检查。
                    if base_yaw_rad is not None and previous.mode == FollowMode.FOLLOW:
                        scale = max(control_height, filtered_control_height)
                        far = min(1., max(0., (.43-scale)/.10))
                        slow_sweep = max(0., 1.-abs(self._sight_rate)/(.6*settings.max_yaw_rate_rad_s))
                        fraction *= 1.-.65*far*slow_sweep
                    cap = settings.max_speed_m_s*(1.-(1.-TURN_MIN_SPEED_FRACTION)*fraction)
                    speed = min(speed, cap)
                    if self._sight_rate*steer > 0. and raw_bearing*steer > 0.:
                        lead_weight = min(1., abs(raw_bearing)/start)
                        desired = abs(steer)+SIGHT_RATE_GAIN*lead_weight*abs(self._sight_rate)
                        steer = math.copysign(min(settings.max_yaw_rate_rad_s, desired), steer)
                if speed > 0.:
                    mode, reason, yaw_rate = FollowMode.FOLLOW, "FOLLOWING", steer
                elif (settings.early_alignment and abs(raw_bearing) >= settings.alignment_margin_rad
                      and (outward*raw_bearing > 0. or previous.mode == FollowMode.TURN_ONLY)):
                    # 尺度控制要求停止接近时，保留当拍偏航目标，避免横穿时把两轴同时清零。
                    bearing = predicted_bearing
                    mode, yaw_rate, reason = FollowMode.TURN_ONLY, steer, "VISIBLE_HOLD_ALIGNMENT"
                else:
                    reason = "SCALE_HOLD"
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
        # 逼近时，v=0、ω≠0 是移动对正请求，会中断已开始的整车停车。
        # 小偏差交由云台；横移、裁边、大转角和云台余量不足时仍由底盘转向。
        if (joint_planning and mode == FollowMode.TURN_ONLY and reason == "VISIBLE_HOLD_ALIGNMENT"
                and measured_forward_speed_m_s is not None and measured_forward_speed_m_s > .20
                and height_fraction >= .55*settings.target_height_fraction
                and self._scale_rate_s_inv > PACE_CHANGE_DEADBAND_S_INV
                and abs(self._sight_rate) < HOLD_ALIGN_OUTWARD_RAD_S
                and abs(raw_bearing) < settings.turn_only_rad and not near_edge
                and abs(gimbal_yaw_rad) < settings.pan_margin_rad - settings.alignment_margin_rad):
            mode, speed, yaw_rate, reason = FollowMode.STOP, 0., 0., "SCALE_APPROACH_STOP"
        if mode != FollowMode.FOLLOW:
            self._size_integral = 0.
            self._pace_m_s = 0.
        self._last = FollowIntent(mode, speed, yaw_rate, bearing, height_fraction, filtered_height, reason,
                                  area_scale=area_scale, filtered_area_scale=filtered_area,
                                  control_height_fraction=control_height)
        return self._last

    def _follow_pace(self, dt, forward_speed, bearing, steering_bearing, raw_scale, scale, growth):
        settings = self.settings
        # 框放大表示相对接近，把自身沿视线的速度减去接近量，估计应保留的跟速。
        rate = math.copysign(max(0., abs(growth)-PACE_CHANGE_DEADBAND_S_INV), growth)
        radial_speed = max(0., forward_speed)*math.cos(bearing)
        pace_sample = min(settings.max_speed_m_s, max(0., radial_speed-PACE_SCALE_GAIN_M*rate))
        blend = -math.expm1(-dt/PACE_FILTER_S)
        self._pace_m_s += blend*(pace_sample-self._pace_m_s)

        error = math.log(settings.target_height_fraction/scale)
        if growth > 0.:
            # 逼近时用较近的一帧和短前视提前收掉追赶速度。
            error = min(error, math.log(settings.target_height_fraction/raw_scale))-.42*rate
        if self._pace_m_s < PACE_MOVING_M_S:
            start_error = settings.size_stop_log if self._last.mode == FollowMode.FOLLOW else settings.size_start_log
            if error <= start_error:
                return 0.
        correction = settings.size_gain_m_s*(error-settings.size_stop_log)
        forward_weight = max(0., math.cos(max(abs(bearing), abs(steering_bearing))))
        return min(settings.max_speed_m_s, max(0., self._pace_m_s+correction))*forward_weight
