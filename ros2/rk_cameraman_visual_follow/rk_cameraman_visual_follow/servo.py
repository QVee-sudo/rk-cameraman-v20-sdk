"""依赖像素和云台编码器的两轴视觉伺服。"""

from dataclasses import dataclass
import math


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
                 lead_rad=(.11, .07)):
        # 软限位与速率按 SDK 默认云台控制包络取值。
        for values in (kp, angle_limits_rad, rate_limits_rad_s, lead_rad):
            if len(values) != 2 or any(not math.isfinite(v) or v <= 0. for v in values):
                raise ValueError("云台两轴参数须为有限正数")
        if len(center) != 2 or any(not 0. <= v <= 1. for v in center):
            raise ValueError("构图中心须位于归一化图像内")
        if not 0. <= deadband < .5 or not math.isfinite(filter_tau_s) or filter_tau_s <= 0.:
            raise ValueError("图像死区或滤波时间常数无效")
        self.kp, self.center = kp, center
        self.deadband, self.filter_tau_s = deadband, filter_tau_s
        self.angle_limits_rad, self.rate_limits_rad_s, self.lead_rad = angle_limits_rad, rate_limits_rad_s, lead_rad
        self.reset()

    def reset(self):
        self._time_s = None
        self._last = None

    def update(self, time_s: float, center_xy: tuple[float, float] | None,
               image_size: tuple[int, int], measured_rad: tuple[float, float]) -> ServoResult:
        """处理一个图像时刻，位置、误差及角度分别以像素、图像比例及弧度表示。"""
        if not math.isfinite(time_s) or time_s < 0. or len(measured_rad) != 2 or not all(map(math.isfinite, measured_rad)):
            raise ValueError("图像时刻或云台编码器无效")
        if len(image_size) != 2 or any(not math.isfinite(v) or v <= 0. for v in image_size):
            raise ValueError("图像尺寸无效")
        if center_xy is not None and (
            len(center_xy) != 2 or any(not 0. <= value <= size for value, size in zip(center_xy, image_size))
        ):
            raise ValueError("人物框中心须位于图像内")

        if self._time_s is not None:
            if time_s < self._time_s:
                self.reset()
            elif time_s == self._time_s:
                return self._last
        dt = 1./15. if self._time_s is None else min(.20, time_s-self._time_s)
        self._time_s = time_s
        previous = self._last
        if center_xy is None:
            # 丢失首帧在实测角度停住。后续无观测帧保持同一个目标。
            if previous is not None and previous.state == "LOST":
                return previous
            error = None
            goal = measured_rad
        else:
            raw = tuple(pixel/size-desired for pixel, size, desired in zip(center_xy, image_size, self.center))
            reanchored = previous is None or previous.error is None
            blend = -math.expm1(-dt/self.filter_tau_s)
            error = raw if reanchored else tuple(e+blend*(r-e) for e, r in zip(previous.error, raw))
            anchor = measured_rad if reanchored else previous.target_rad
            goals = []
            for e, angle, base, kp, rate_cap, lead in zip(
                error, measured_rad, anchor, self.kp, self.rate_limits_rad_s, self.lead_rad
            ):
                # 光学 x 向右、y 向下。V20 正 Yaw 向左，正 Pitch 向上。
                active_error = math.copysign(max(0., abs(e)-self.deadband), e)
                rate = _clip(-kp*active_error, -rate_cap, rate_cap)
                # 每帧收回编码器已落后的部分，避免限位或滞后时累计目标。
                goals.append(_clip(base+rate*dt, angle-lead, angle+lead))
            goal = goals
        target = tuple(_clip(a, -limit, limit) for a, limit in zip(goal, self.angle_limits_rad))
        limited = any(abs(a) >= limit for a, limit in zip(target, self.angle_limits_rad))
        self._last = ServoResult("LOST" if error is None else "TRACKING", error, target, limited)
        return self._last
