"""按主体水平运动预测生成湖滨跟拍意图。仅使用已关联的公开观测。

沿用 K0、U0 拍摄位置、P57 车体云台协同和 P59 测距切换公式。
参考生成、有效期、导航和制动由现有 ROS 链路负责。
"""

from dataclasses import dataclass
import math

import numpy as np

from .follow_intent import FollowIntent, FollowMode, SIGHT_FILTER_S
from .subject_depth import DepthSample, body_depth_sample, calibration, optical_ray
from .subject_motion import HorizontalK0, RangeSwitch


@dataclass(frozen=True)
class SubjectPlan:
    intent: FollowIntent
    gimbal_rad: tuple[float, float]
    sight_rate_rad_s: float
    diagnostics: dict


def _clip(value, bound):
    return max(-bound, min(bound, value))


def _deadband(value, width):
    return value - _clip(value, width)


def _yaw(ray):
    if math.hypot(*ray[:2]) < 1e-8:
        raise ValueError("不能从竖直射线求水平朝向")
    return math.atan2(ray[1], ray[0])


class SubjectPlanner:
    def __init__(self, *, max_speed_m_s, max_yaw_rad_s, gimbal_limits_rad,
                 gimbal_rates_rad_s=(3., 1.)):
        if (len(gimbal_limits_rad) != 2 or len(gimbal_rates_rad_s) != 2
                or not all(0. < v < math.inf for v in (
                    max_speed_m_s, max_yaw_rad_s, *gimbal_limits_rad, *gimbal_rates_rad_s))):
            raise ValueError("无效的速度或云台限制")
        self.max_speed = max_speed_m_s
        self.max_rate = max_yaw_rad_s
        self.limits = gimbal_limits_rad
        self.rates = gimbal_rates_rad_s
        self.reset()

    def reset(self):
        self._stamp_ns = self._gimbal = self._depth_seen = None
        self._forget_target()

    def _forget_target(self):
        self._target = self._sight = self._initial_ray = None
        self._count = 0
        self._sight_rate = 0.
        self._advancing = False
        self._switch = RangeSwitch(self.max_speed)
        self._filter = HorizontalK0()

    def _gimbal_goal(self, dt, measured, requested):
        # 以曝光间隔限制相邻目标角。首帧及长断流后以实测值为起点。
        start = self._gimbal if self._gimbal is not None and dt <= .30 else measured
        self._gimbal = tuple(
            _clip(a + _clip(b - a, rate * min(dt, .20)), limit)
            for a, b, rate, limit in zip(start, requested, self.rates, self.limits)
        )
        return self._gimbal

    def _sample(self, stamp_ns, frame, k, camera, box):
        if frame is None:
            return DepthSample(None, "no_pair")
        delta = stamp_ns - frame.stamp_ns
        if delta < 0 or delta > 100_000_000:
            return DepthSample(None, "future_depth" if delta < 0 else "stale_depth")
        if self._depth_seen is not None and frame.stamp_ns <= self._depth_seen:
            return DepthSample(None, "repeated_depth")
        self._depth_seen = frame.stamp_ns
        return body_depth_sample(frame, k, camera, box)

    def _coordinate(self, forward, side, pan, measured_pan, cap, bearing, fraction):
        # P57 的起停迟滞与 P59 BrakingCoordinator（理想执行器 brake=3）。
        # 这里只生成意图与限速，车轮实际速度和路径仍由导航裁决。
        if forward <= .065:
            self._advancing = False
        elif forward >= .15:
            self._advancing = True
        speed = yaw = 0.
        if self._advancing:
            taper = max(0., 1. - max(0., abs(pan) - .22) / .13)
            speed = min(cap, min(self.max_speed, math.sqrt(6. * max(0., forward - .065))) * taper)
            # 湖滨水平构图居中，移除旧图宽 55% 对应的 .085 rad 偏置。
            yaw = 1.65 * _deadband(pan + _clip(.18 * side, .075), .035)
        relief = _deadband(pan, .20)
        if relief:
            yaw = 2.4 * relief
        if measured_pan * yaw < 0. and abs(measured_pan) > .27 and pan * measured_pan > 0.:
            yaw = 0.
        yaw = _clip(yaw, self.max_rate)
        if speed >= .01:  # 参考发布端向下取整至厘米每秒。
            return FollowIntent(FollowMode.FOLLOW, speed, yaw, bearing, fraction,
                                reason="SUBJECT_RECENTER" if relief else "SUBJECT_ADVANCE")
        if yaw and bearing:
            # 现有原地转向路径读取 bearing_rad，不能只给角速度。
            return FollowIntent(FollowMode.TURN_ONLY, 0., yaw, bearing, fraction, reason="SUBJECT_ALIGN")
        return FollowIntent(FollowMode.STOP, reason="SUBJECT_HOLD")

    def update(self, *, stamp_ns, target_id, bbox_xyxy, image_size, rgb_k, odom_from_optical,
               depth, pose, gimbal_rad, servo_target_rad, follow_distance_m):
        """处理一帧 RGB。bbox 为像素边界 xyxy，pose 为 odom 中的 x、y、偏航角。"""
        if (not isinstance(stamp_ns, int) or stamp_ns < 0 or len(pose) != 3
                or len(gimbal_rad) != 2 or len(servo_target_rad) != 2
                or not all(map(math.isfinite, (*pose, *gimbal_rad, *servo_target_rad)))
                or not 0. < follow_distance_m < math.inf):
            raise ValueError("无效的跟拍输入")
        dt = 1. / 15. if self._stamp_ns is None else (stamp_ns - self._stamp_ns) / 1e9

        def missing(reason):
            self._forget_target()
            angles = self._gimbal_goal(max(dt, 0.), gimbal_rad, servo_target_rad)
            return SubjectPlan(FollowIntent(FollowMode.STOP, reason=reason), angles, 0.,
                               dict(method="missing", z=None, cap=0., vx=None, vy=None,
                                    depth_reason=reason, age=None, anchorCount=0, sigma=None))

        if dt <= 0.:
            return missing("NONMONOTONIC_RGB")
        self._stamp_ns = stamp_ns
        if bbox_xyxy is None or not isinstance(target_id, str) or not target_id.strip():
            return missing("TARGET_LOST")
        if self._target != target_id or dt > .30:
            self._forget_target()
        self._target = target_id
        width, height = image_size
        left, top, right, bottom = map(float, bbox_xyxy)
        if not (0. <= left < right <= width < math.inf and 0. <= top < bottom <= height < math.inf):
            return missing("INVALID_IMAGE_GEOMETRY")
        intact = 0. < left and right < width and 0. < top and bottom < height
        u, v = (left + right) / 2., (top + bottom) / 2.
        try:
            k, camera = calibration(rgb_k, odom_from_optical)
            rotation = camera[:3, :3]
            ray = rotation @ optical_ray(k, u, v)
            sight = _yaw(ray)
            # P57 水平构图使用同拍姿态；湖滨采用图宽 50%，俯仰沿用公共伺服。
            center_yaw = _yaw(rotation @ optical_ray(k, .50 * width, v))
            pan = math.remainder(sight - pose[2] + _yaw(rotation[:, 2]) - center_yaw, math.tau)
        except (ValueError, TypeError):
            return missing("INVALID_RGB_CALIBRATION")
        angles = self._gimbal_goal(dt, gimbal_rad, (pan, servo_target_rad[1]))
        bearing = math.remainder(sight - pose[2], math.tau)
        if self._sight is None or dt > .20:
            self._sight_rate = 0.
            self._count = 0
        else:
            rate = _clip(math.remainder(sight - self._sight, math.tau) / dt, 2.)
            self._sight_rate += -math.expm1(-dt / SIGHT_FILTER_S) * (rate - self._sight_rate)
        self._sight = sight
        was_confirmed = self._count == 3
        self._count = min(3, self._count + 1)

        sample = self._sample(stamp_ns, depth, k, camera, bbox_xyxy)
        depth_ns = depth.stamp_ns if depth is not None else None
        decision = self._switch.update(stamp_ns, bottom - top, float(k[1, 1]), intact,
                                       depth_ns=depth_ns, depth_z=sample.z, was_confirmed=was_confirmed)
        report = dict(method=decision.method, z=decision.z, cap=decision.cap, age=decision.age,
                      anchorCount=decision.anchors, sigma=decision.sigma, depth_reason=sample.reason,
                      depth_ns=depth_ns, support=sample.support, total=sample.total,
                      vx=None, vy=None, bearing_rad=bearing, pan_rad=pan, confirmations=self._count)
        if decision.z is not None:
            origin = camera[:3, 3]
            # 光轴深度已经变换到 RGB 相机，配合同一帧中心射线更新 K0。
            state = self._filter.update(stamp_ns, origin, ray, decision.z, decision.sigma)
            if self._initial_ray is None:
                self._initial_ray = -ray[:2] / np.linalg.norm(ray[:2])
            # U0 的 0.5 秒预测终点和初始拍摄方向，距离由当前跟距参数指定。
            # 与 native_forecast_path 一样扣除当前相机至轮轴的平面偏移。
            goal = state[:2] + .5 * state[2:] + follow_distance_m * self._initial_ray
            dx, dy = goal - origin[:2]
            c, s = math.cos(pose[2]), math.sin(pose[2])
            forward, side = float(c * dx + s * dy), float(-s * dx + c * dy)
            report.update(x=float(state[0]), y=float(state[1]), vx=float(state[2]), vy=float(state[3]),
                          forward_m=forward, side_m=side)

        if decision.cap <= 0. or self._count < 3:
            self._advancing = False
            reason = "SUBJECT_CAMERA_ONLY" if decision.cap <= 0. else "ACQUIRING"
            intent = FollowIntent(FollowMode.STOP, reason=reason)
        else:
            intent = self._coordinate(forward, side, pan, gimbal_rad[0], decision.cap, bearing,
                                      (bottom - top) / height)
        return SubjectPlan(intent, angles, self._sight_rate, report)
