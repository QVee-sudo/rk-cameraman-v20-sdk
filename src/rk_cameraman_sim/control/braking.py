"""统一的俯仰轨迹制动与连续退出策略。"""
import math
from typing import NamedTuple

import numpy as np
from scipy.interpolate import BPoly


class BrakeTarget(NamedTuple):
    position: float
    speed: float
    pitch: float
    pitch_rate: float
    torque: float


class _PitchPlan:
    def __init__(self, coefficients, start, curve):
        self.coefficients = coefficients
        self.start = start
        self.curve = curve
        self.rate = curve.derivative()
        self.curvature = self.rate.derivative()
        self.area = curve.antiderivative()
        self.first_moment = self.area.antiderivative()
        self.elapsed = 0.
        self.duration = float(curve.x[-1])

    @property
    def finished(self):
        return self.elapsed >= self.duration-1e-10

    def sample(self, dt=0.):
        self.elapsed = min(self.duration, self.elapsed+dt)
        t = self.elapsed
        pitch, rate = float(self.curve(t)), float(self.rate(t))
        lean_acceleration, pitch_coupling, a_pitch, b_pitch = self.coefficients
        position, speed, pitch0, rate0 = self.start
        # 站立模型满足 v_dot = k * pitch + c * pitch_ddot。
        speed_ref = speed+lean_acceleration*float(self.area(t))+pitch_coupling*(rate-rate0)
        position_ref = (position+(speed-pitch_coupling*rate0)*t
                        +lean_acceleration*float(self.first_moment(t)) + pitch_coupling*(pitch-pitch0))
        torque = (float(self.curvature(t))-a_pitch*pitch)/b_pitch
        return BrakeTarget(position_ref, speed_ref, pitch, rate, torque)

    def release(self, duration):
        target = self.sample()
        start = [target.pitch, target.pitch_rate, float(self.curvature(self.elapsed))]
        curve = BPoly.from_derivatives([0., duration], [start, [0., 0., 0.]])
        return _PitchPlan(self.coefficients, target[:4], curve)

    def peak_feedforward_nm(self):
        times = np.linspace(0., self.duration, 25)
        _, _, a_pitch, b_pitch = self.coefficients
        feedforward = (self.curvature(times)-a_pitch*self.curve(times))/b_pitch
        return float(np.max(np.abs(feedforward)))


class AutomaticBrake:
    """根据零速请求和当前运动状态生成停车参考。"""

    handoff_s = .90
    low_speed_limit_m_s = .35
    enhanced_peak_scale = .90
    enhanced_build_scale = .90
    enhanced_pitch_rate_limit = .35
    traction_release_s = .45

    def __init__(self, model):
        a, b = np.asarray(model["A_c"]), np.asarray(model["B_c"]).ravel()
        coupling = b[1]/b[3]
        self.coefficients = (a[1, 2]-coupling*a[3, 2], coupling, a[3, 2], b[3])
        self.reset()

    def reset(self):
        self._plan = None
        self._releasing = False
        self._last_request = 0.
        self._ready_ticks = 0
        self._rest_time = 0.
        self.state = "NORMAL"
        self.reason = "driving"
        self.traction_limited = False

    def _profile(self, speed):
        if abs(speed) <= self.low_speed_limit_m_s:
            return .6 + 13. * abs(speed), .28, .44
        if speed < 0.:
            # 倒车制动时的载荷转移会更早触发髋关节保护。
            return min(14., 6. + 3. * abs(speed)), .75, .65
        approach = min(1., max(0., (speed - 2.2) / .8))
        rated = min(1., max(0., (speed - 3.) / .6))
        # 接近额定速度时延长制动建立时间，为机身形成制动倾角留出余量。
        return 18. + 2. * approach, .42 + .10 * approach + .10 * rated, .65 + .07 * approach

    def _can_start(self, reference, speed, pitch, rate):
        if speed * reference.speed <= 0.:
            return False
        acceleration = abs(reference._last_acceleration)
        if abs(speed) <= self.low_speed_limit_m_s:
            # 低速滤波趋近稳态时仍有微小残差，按实用的匀速条件判定。
            return (.09 <= abs(speed) and abs(reference.speed) >= .08 and acceleration <= .001
                    and abs(pitch) <= math.radians(2.) and abs(rate) <= .20)
        return (abs(reference.speed) > 1. and acceleration < 1e-8
                and abs(pitch) <= math.radians(4.) and abs(rate) <= .25)

    def _stop_plan(self, position, speed, pitch, rate):
        pitch_deg, ramp, release = self._profile(speed)
        peak = -math.copysign(math.radians(pitch_deg), speed)
        return self._speed_plan((position, speed, pitch, rate), 0., peak, ramp, release)

    def _speed_plan(self, state, goal, peak, ramp, release, *, curvature=0.):
        _, speed, pitch, rate = state
        start, hold, end = [pitch, rate, curvature], [peak, 0., 0.], [0., 0., 0.]
        leading = BPoly.from_derivatives([0., ramp], [start, hold]).integrate(0., ramp)
        trailing = BPoly.from_derivatives([0., release], [hold, end]).integrate(0., release)
        gain, coupling, _, _ = self.coefficients
        plateau = ((goal-speed+coupling*rate)/gain-leading-trailing)/peak
        if plateau <= 0.:
            return None
        curve = BPoly.from_derivatives([0., ramp, ramp+plateau, ramp+plateau+release],
                                       [start, hold, hold, end])
        return _PitchPlan(self.coefficients, state, curve)

    def _enhanced_plan(self, applied):
        pitch_deg, build, release = self._profile(applied.speed)
        peak = -math.copysign(math.radians(pitch_deg)*self.enhanced_peak_scale, applied.speed)
        _, _, a_pitch, b_pitch = self.coefficients
        # 用上一拍前馈反推起点曲率，使位置、速度、倾角、倾角速度及前馈连续。
        curvature = a_pitch*applied.pitch+b_pitch*applied.torque
        return self._speed_plan(applied[:4], 0., peak, build*self.enhanced_build_scale, release,
                                curvature=curvature)

    def _resume_plan(self, applied, observation, wheel_budget):
        _, speed, pitch, rate = observation
        aligned_pitch = math.copysign(1., speed)*pitch
        # 准入允许已经建立制动倾角的车身，仍限制向行驶方向的前倾。
        if (applied is None or abs(speed) < 1. or speed*applied.speed <= 0.
                or abs(speed-applied.speed) > .25
                or not math.radians(-7.) <= aligned_pitch <= math.radians(4.)
                or abs(rate) > self.enhanced_pitch_rate_limit):
            self._ready_ticks = 0
            self.reason = "settling"
            return None
        self._ready_ticks += 1
        if self._ready_ticks < 3:
            return None
        self._ready_ticks = 0
        plan = self._enhanced_plan(applied)
        if plan is None:
            self.reason = "short_remaining_stop"
            return None
        if plan.peak_feedforward_nm() > 2*.85*wheel_budget:
            self.reason = "wheel_torque_budget"
            return None
        self.reason = "enhanced"
        return plan

    def prepare(self, reference, request, observation, straight, *, stopping, supported,
                yaw_rate, applied, wheel_budget, traction_residual):
        """处理停车请求，并在结束制动参考时返回行驶参考的起点。"""
        _, speed, pitch, rate = observation
        self.traction_limited = stopping and (
            self.traction_limited or (abs(speed) > .35 and abs(traction_residual) > .5)
        )
        speed_limit, yaw_limit = (.04, .06) if self.state == "STOPPED" else (.025, .04)
        resting = (stopping and abs(speed) <= speed_limit and abs(yaw_rate) <= yaw_limit
                   and abs(pitch) <= math.radians(4.) and abs(rate) <= .25
                   and not self.traction_limited)
        self._rest_time = self._rest_time+reference.dt if resting else 0.
        self.state = ("STOPPED" if self._rest_time >= .5 else "BRAKING") if stopping else "NORMAL"
        interrupted = (not stopping or not supported or abs(yaw_rate) > .16
                       or abs(pitch) > math.radians(22.) or abs(rate) > 1.5
                       or (applied is not None and abs(speed-applied.speed) > .5)
                       or self.traction_limited)
        anchor = None
        if self._plan is not None:
            if self._plan.finished and (interrupted or self._releasing):
                anchor = self._plan.sample()
                self._plan, self._releasing = None, False
                self.reason = "handoff"
            elif interrupted and not self._releasing:
                duration = self.traction_release_s if self.traction_limited else self.handoff_s
                self._plan = self._plan.release(duration)
                self._releasing = True
                self.reason = "release"
        elif stopping and straight and not self.traction_limited:
            if self._last_request and self._can_start(reference, speed, pitch, rate):
                self._plan = self._stop_plan(reference.position, speed, pitch, rate)
                self.reason = "steady" if self._plan is not None else "short_remaining_stop"
            elif self.state == "BRAKING":
                self._plan = self._resume_plan(applied, observation, wheel_budget)
            else:
                self.reason = "holding"
        else:
            self._ready_ticks = 0
            self.reason = "awaiting_heading_or_support" if stopping else "driving"
        if self.traction_limited:
            self.reason = "traction_mismatch"
        self._last_request = request
        return anchor

    def target(self, dt):
        if self._plan is not None:
            return self._plan.sample(dt)
        return None
