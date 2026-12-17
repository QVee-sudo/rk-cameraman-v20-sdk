"""依赖像素和云台编码器的两轴视觉伺服。"""

import math
from dataclasses import dataclass

SEARCH_HOLD_S = .50
SEARCH_TIMEOUT_S = 3.
SEARCH_FRAME_MAX_GAP_S = .30
SEARCH_LIMIT_MARGIN_RAD = .015


@dataclass(frozen=True)
class ServoResult:
    state: str
    error: tuple[float, float] | None
    target_rad: tuple[float, float]
    limited: bool


def _clip(value, lower, upper):
    return min(upper, max(lower, value))


class GimbalServo:
    """由图像误差生成角速率，积分后给底层角度控制器。"""

    def __init__(self, *, kp=(2.3, 2.), center=(.5, .5), deadband=.015, filter_tau_s=.12,
                 angle_limits_rad=(.34, .115), rate_limits_rad_s=(.35, .14),
                 lead_rad=(.11, .07), loss_strategy="hold", anticipation=0.):
        # 软限位与速率按 SDK 默认云台控制包络取值。
        for values in (kp, angle_limits_rad, rate_limits_rad_s, lead_rad):
            if len(values) != 2 or any(not math.isfinite(v) or v <= 0. for v in values):
                raise ValueError("云台两轴参数须为有限正数")
        if len(center) != 2 or any(not 0. <= v <= 1. for v in center):
            raise ValueError("构图中心须位于归一化图像内")
        if not 0. <= deadband < .5 or not math.isfinite(filter_tau_s) or filter_tau_s <= 0.:
            raise ValueError("图像死区或滤波时间常数无效")
        if loss_strategy not in ("hold", "search"):
            raise ValueError("失锁策略应为 hold 或 search")
        self.kp, self.center = kp, center
        self.deadband, self.filter_tau_s = deadband, filter_tau_s
        self.angle_limits_rad, self.rate_limits_rad_s, self.lead_rad = angle_limits_rad, rate_limits_rad_s, lead_rad
        self.loss_strategy = loss_strategy
        self.anticipation = anticipation
        self.reset()

    @classmethod
    def tracking(cls, **kwargs):
        # 独立调用时沿用湖滨标定值。联调时由启动包传入底盘公布的云台能力。
        angles = kwargs.pop("angle_limits_rad", (math.radians(135), math.radians(15)))
        rates = kwargs.pop("rate_limits_rad_s", (6., 4.))
        return cls(kp=(6., 3.), filter_tau_s=.065, angle_limits_rad=angles, rate_limits_rad_s=rates,
                   lead_rad=tuple(rate*.10 for rate in rates), anticipation=.72, **kwargs)

    def reset(self):
        self._relative_rate = 0.
        self._time_s = None
        self._last = None
        self._last_bearing_rad = None
        self._lost_at_s = None
        self._sweeping_back = False

    def _lost_goal(self, time_s, dt, measured_rad, search_allowed):
        previous = self._last
        if self._lost_at_s is None:
            self._lost_at_s = time_s
            # 图像里的编码器角度早于执行时刻。贴边漏检时保留上拍已发出的转动，
            # 最多转到最后一次看到的视线，不用旧编码器把云台拉回，也不继续预测。
            if (self.anticipation and previous and previous.error and abs(previous.error[0]) >= .20
                    and self._last_bearing_rad is not None and self.loss_strategy == "search"):
                yaw, pitch = measured_rad
                pending = previous.target_rad[0] - yaw
                offset = self._last_bearing_rad - yaw
                if pending * offset > 0.:
                    step = min(abs(pending), abs(offset), self.lead_rad[0])
                    return "LOST", (yaw + math.copysign(step, offset), pitch)
            return "LOST", measured_rad
        if (self.loss_strategy == "hold" or not self._last_bearing_rad
                or previous.state == "SEARCH_EXHAUSTED"):
            return previous.state, previous.target_rad

        elapsed = time_s-self._lost_at_s
        yaw, pitch = previous.target_rad
        if elapsed >= SEARCH_TIMEOUT_S-1e-9:
            return "SEARCH_EXHAUSTED", (measured_rad[0], pitch)
        # 短遮挡先保持。由同拍里程计确认底盘停稳后才允许转动云台。
        if elapsed <= SEARCH_HOLD_S:
            return "LOST", previous.target_rad
        if not search_allowed:
            return "LOST", (measured_rad[0], pitch)

        direction = math.copysign(1., self._last_bearing_rad)
        if self._sweeping_back:
            direction = -direction
        limit = self.angle_limits_rad[0]
        if direction*yaw >= limit and direction*measured_rad[0] >= limit-SEARCH_LIMIT_MARGIN_RAD:
            if self._sweeping_back:
                return "SEARCH_EXHAUSTED", (measured_rad[0], pitch)
            direction = -direction
            self._sweeping_back = True
        # 正在触及机械范围内的软限位时等待反馈，避免只凭指令就提前掉头。
        step = min(1.2, self.rate_limits_rad_s[0])*min(dt, elapsed-SEARCH_HOLD_S)
        lead = self.lead_rad[0]
        yaw = _clip(yaw+direction*step, measured_rad[0]-lead, measured_rad[0]+lead)
        return "SEARCHING", (yaw, pitch)

    def update(self, time_s: float, center_xy: tuple[float, float] | None,
               image_size: tuple[int, int], measured_rad: tuple[float, float], *,
               target_bearing_rad: float | None = None, search_allowed: bool = True) -> ServoResult:
        """处理一个图像时刻，位置、误差及角度分别以像素、图像比例及弧度表示。"""
        if not math.isfinite(time_s) or time_s < 0. or len(measured_rad) != 2 or not all(map(math.isfinite, measured_rad)):
            raise ValueError("图像时刻或云台编码器无效")
        if target_bearing_rad is not None and not math.isfinite(target_bearing_rad):
            raise ValueError("底盘相对目标视线角无效")
        if len(image_size) != 2 or any(not math.isfinite(v) or v <= 0. for v in image_size):
            raise ValueError("图像尺寸无效")
        if center_xy is not None and (
            len(center_xy) != 2 or any(not 0. <= value <= size for value, size in zip(center_xy, image_size))
        ):
            raise ValueError("人物框中心须位于图像内")

        if self._time_s is not None:
            frame_gap = time_s-self._time_s
            if frame_gap < 0. or (self.loss_strategy == "search" and frame_gap > SEARCH_FRAME_MAX_GAP_S):
                self.reset()
            elif frame_gap == 0.:
                return self._last
        dt = 1./15. if self._time_s is None else min(.20, time_s-self._time_s)
        self._time_s = time_s
        previous = self._last
        if center_xy is None:
            error = None
            state, goal = self._lost_goal(time_s, dt, measured_rad, search_allowed)
        else:
            state = "TRACKING"
            # 同拍车体系视线差等于世界视线变化减底盘实际转角。
            # 不能用框中心差代替，否则相机回中会被误判为人物反向。
            if (self._last_bearing_rad is None or target_bearing_rad is None
                    or not previous or previous.error is None or frame_gap > .20+1e-9):
                self._relative_rate = 0.
            else:
                rate = math.remainder(target_bearing_rad-self._last_bearing_rad, math.tau)/dt
                self._relative_rate += -math.expm1(-dt/.10)*(_clip(rate,-2.5,2.5)-self._relative_rate)
            self._last_bearing_rad = target_bearing_rad
            self._lost_at_s = None
            self._sweeping_back = False
            raw = tuple(pixel/size-desired for pixel, size, desired in zip(center_xy, image_size, self.center))
            reanchored = previous is None or previous.error is None
            blend = -math.expm1(-dt/self.filter_tau_s)
            error = raw if reanchored else tuple(e+blend*(r-e) for e, r in zip(previous.error, raw))
            anchor = measured_rad if reanchored or self.anticipation else previous.target_rad
            goals = []
            for e, angle, base, kp, rate_cap, lead in zip(
                error, measured_rad, anchor, self.kp, self.rate_limits_rad_s, self.lead_rad
            ):
                # 光学 x 向右、y 向下。V20 正 Yaw 向左，正 Pitch 向上。
                active_error = math.copysign(max(0., abs(e)-self.deadband), e)
                ahead = self.anticipation*self._relative_rate if not goals else 0.
                rate = _clip(ahead-kp*active_error, -rate_cap, rate_cap)
                # 每帧收回编码器已落后的部分，避免限位或滞后时累计目标。
                step = rate*dt
                if self.anticipation and not goals and not reanchored:
                    # 相机 15 Hz、观测 10 Hz，间隔交替为 67/133 ms。以 100 ms 估计
                    # 下一次修正时刻，仍用真实间隔限斜率。外移未结束时不撤回同向目标。
                    last = previous.target_rad[0]
                    desired = angle + rate*.10
                    # 人框离开中心区且视线继续向外时，逐步跟上当前视线，避免滤波滞后到出画。
                    # 回中或只有细小抖动时保留原伺服，实际步长和编码器前置量仍受限。
                    if target_bearing_rad is not None and raw[0]*ahead < 0.:
                        edge = _clip((abs(raw[0])-.20)/.15, 0., 1.)
                        weight = edge*min(1., abs(self._relative_rate))
                        desired += weight*(target_bearing_rad + ahead*.10 - desired)
                    if (last-angle)*rate>0. and rate*active_error<0. and rate*ahead>0.:
                        desired = max(last,desired) if rate>0. else min(last,desired)
                    base = last
                    step = _clip(desired-base,-rate_cap*dt,rate_cap*dt)
                goals.append(_clip(base+step, angle-lead, angle+lead))
            goal = goals
        target = tuple(_clip(a, -limit, limit) for a, limit in zip(goal, self.angle_limits_rad))
        limited = any(abs(a) >= limit for a, limit in zip(target, self.angle_limits_rad))
        self._last = ServoResult(state, error, target, limited)
        return self._last
