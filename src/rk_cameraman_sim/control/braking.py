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

    def within_limits(self, pitch, rate, torque):
        times = np.linspace(0., self.duration, 25)
        return (float(np.max(np.abs(self.curve(times)))) <= pitch
                and float(np.max(np.abs(self.rate(times)))) <= rate
                and self.peak_feedforward_nm() <= torque)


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
        self._plan_goal = 0.
        self._releasing = False
        self._last_request = 0.
        self._ready_ticks = 0
        self._stop_time = 0.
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

    def _stop_plan(self, position, speed, pitch, rate, *, rapid=True, wheel_budget=math.inf):
        pitch_deg, ramp, release = self._profile(speed)
        peak = -math.copysign(math.radians(pitch_deg), speed)
        state = position, speed, pitch, rate
        if rapid and speed >= 2.5:
            plan = self._speed_plan(state, 0., peak, ramp, release, staged_entry=True)
            # 给实测俯仰角速度留出跟踪余量，避免新曲线触发原有中断保护。
            if plan is not None and plan.within_limits(abs(peak)+1e-9, 1.45, 2*.85*wheel_budget):
                return plan
        return self._speed_plan(state, 0., peak, ramp, release)

    def _speed_plan(self, state, goal, peak, ramp, release, *, curvature=0., staged_entry=False):
        _, speed, pitch, rate = state
        start, hold, end = [pitch, rate, curvature], [peak, 0., 0.], [0., 0., 0.]
        if staged_entry:
            # 经过小倾角过渡点以限制快速建姿引起的短时正加速度。
            ramp *= .869
            release *= .851
            delta = peak-pitch
            waypoint = [pitch+.256*delta, 1.266*delta/ramp, 0.]
            build_times, build_targets = [0., .365*ramp, ramp], [start, waypoint, hold]
        else:
            build_times, build_targets = [0., ramp], [start, hold]
        leading = BPoly.from_derivatives(build_times, build_targets).integrate(0., ramp)
        trailing = BPoly.from_derivatives([0., release], [hold, end]).integrate(0., release)
        gain, coupling, _, _ = self.coefficients
        plateau = ((goal-speed+coupling*rate)/gain-leading-trailing)/peak
        if plateau <= 0.:
            return None
        curve = BPoly.from_derivatives([*build_times, ramp+plateau, ramp+plateau+release],
                                       [*build_targets, hold, end])
        return _PitchPlan(self.coefficients, state, curve)

    def _enhanced_plan(self, applied):
        pitch_deg, build, release = self._profile(applied.speed)
        peak = -math.copysign(math.radians(pitch_deg)*self.enhanced_peak_scale, applied.speed)
        _, _, a_pitch, b_pitch = self.coefficients
        # 用上一拍前馈反推起点曲率，使位置、速度、倾角、倾角速度及前馈连续。
        curvature = a_pitch*applied.pitch+b_pitch*applied.torque
        # 沿用原速度积分与力矩检查。建立段自身不能越过实测角速度保护门槛。
        for factor in (1., 1.15, 1.30):
            plan = self._speed_plan(applied[:4], 0., peak, build*self.enhanced_build_scale*factor, release,
                                    curvature=curvature)
            if plan is None or np.max(np.abs(plan.rate(np.linspace(0., plan.duration, 65)))) <= 1.45:
                return plan
        return None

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

    def _release_plan(self, wheel_budget):
        # 只在请求恢复运动且底盘仍处于受控状态时，按姿态和轮矩余量选退出时长。
        start = self._plan.sample()
        for duration in (.25, .35, .50, .65):
            candidate = self._plan.release(duration)
            if candidate.within_limits(max(abs(start.pitch), math.radians(20.)),
                                       max(abs(start.pitch_rate), .85), 2*.85*wheel_budget):
                return candidate
        return self._plan.release(self.handoff_s)

    def _rejoin_plan(self, applied, goal, observation, wheel_budget):
        _, speed, pitch, rate = observation
        if (applied is None or abs(goal) < .35 or speed*goal <= 0. or abs(speed-applied.speed) > .25
                or abs(pitch) > math.radians(20.) or abs(rate) > .9):
            return None
        gain, coupling, a_pitch, b_pitch = self.coefficients
        curvature = a_pitch*applied.pitch+b_pitch*applied.torque
        start = [applied.pitch, applied.pitch_rate, curvature]
        desired_area = (goal-applied.speed+coupling*applied.pitch_rate)/gain
        for build, release in ((.20, .32), (.28, .38), (.36, .48), (.46, .58)):
            # 五次多项式的积分对中间倾角为线性，解出能抵达新速度的倾角。
            bias = .5*build*start[0]+build**2*start[1]/10.+build**3*start[2]/120.
            peak = 2.*(desired_area-bias)/(build+release)
            if abs(peak) > math.radians(12.):
                continue
            curve = BPoly.from_derivatives([0., build, build+release], [start, [peak, 0., 0.], [0., 0., 0.]])
            plan = _PitchPlan(self.coefficients, applied[:4], curve)
            if plan.within_limits(max(abs(applied.pitch), math.radians(18.)),
                                  max(abs(applied.pitch_rate), .95), 2*.85*wheel_budget):
                return plan
        return None

    def _moving_plan(self, applied, goal, observation, wheel_budget):
        _, speed, pitch, rate = observation
        if applied is None or speed*goal <= 0. or abs(goal) < .35:
            return None
        direction = math.copysign(1., speed)
        decrement = direction*(applied.speed-goal)
        if (decrement < .35 or abs(speed-applied.speed) > .25
                or not math.radians(-10.) <= direction*pitch <= math.radians(6.) or abs(rate) > .45):
            return None
        _, build, release = self._profile(applied.speed)
        _, _, a_pitch, b_pitch = self.coefficients
        curvature = a_pitch*applied.pitch+b_pitch*applied.torque
        # 速度差较小时减小目标倾角，给回正阶段留出速度余量。
        peak = -direction*math.radians(min(15., 6.+4.*decrement))
        plan = self._speed_plan(applied[:4], goal, peak, build, release, curvature=curvature)
        if plan is not None and plan.peak_feedforward_nm() <= 2*.85*wheel_budget:
            return plan
        return None

    def prepare(self, reference, request, observation, straight, *, stopping, supported,
                yaw_rate, applied, wheel_budget, traction_residual, turn_request=0., rapid_stop=True):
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
        self._stop_time = self._stop_time+reference.dt if stopping else 0.
        # 限速／路径重配联锁从首拍开始减速。持续超过两个 20 Hz 指令周期才建立大倾角。
        boost_allowed = rapid_stop or self._stop_time >= .11
        constrained = (not supported or abs(yaw_rate) > .16
                       or abs(pitch) > math.radians(22.) or abs(rate) > 1.5
                       or (applied is not None and abs(speed-applied.speed) > .5)
                       or self.traction_limited)
        moving = (not stopping and supported and abs(traction_residual) <= .5
                  and abs(pitch) <= math.radians(22.) and abs(rate) <= 1.5
                  and max(abs(yaw_rate), abs(turn_request)) <= .45
                  and abs(speed)*max(abs(yaw_rate), abs(turn_request)) <= 1.35)
        braking_to_motion = self._plan_goal != 0. and not self._releasing
        reasserted_stop = (self._releasing and rapid_stop and abs(self._last_request) > .02
                           and abs(speed) >= 2.2)
        target_changed = not stopping and abs(request-self._plan_goal) > .12
        interrupted = ((constrained or not stopping) if not braking_to_motion else not moving) or target_changed
        anchor = None
        if self._plan is not None:
            if self._plan.finished and (interrupted or self._releasing or braking_to_motion):
                anchor = self._plan.sample()
                self._plan, self._releasing = None, False
                self._plan_goal = 0.
                self.reason = "handoff"
            elif (braking_to_motion or reasserted_stop) and stopping and straight and not constrained and boost_allowed:
                # 新停令可提前结束回正，从上一拍实际参考接回制动。
                plan = self._enhanced_plan(applied)
                if plan is not None and plan.peak_feedforward_nm() <= 2*.85*wheel_budget:
                    self._plan, self._plan_goal, self._releasing = plan, 0., False
                    self.reason = "enhanced"
                elif not self._releasing:
                    self._plan = self._release_plan(wheel_budget)
                    self._releasing = True
                    self.reason = "release"
            elif interrupted and not self._releasing:
                plan = self._rejoin_plan(applied, request, observation, wheel_budget) if moving else None
                if plan is not None:
                    self._plan, self._plan_goal = plan, request
                    self.reason = "motion_rejoin"
                elif not constrained or (braking_to_motion and moving):
                    self._plan = self._release_plan(wheel_budget)
                    self._releasing = True
                    self.reason = "release"
                else:
                    duration = self.traction_release_s if self.traction_limited else self.handoff_s
                    self._plan = self._plan.release(duration)
                    self._releasing = True
                    self.reason = "release"
        elif stopping and straight and not self.traction_limited and boost_allowed:
            if self._last_request and self._can_start(reference, speed, pitch, rate):
                self._plan = self._stop_plan(reference.position, speed, pitch, rate,
                                             rapid=rapid_stop, wheel_budget=wheel_budget)
                self.reason = "steady" if self._plan is not None else "short_remaining_stop"
            elif self.state == "BRAKING":
                self._plan = self._resume_plan(applied, observation, wheel_budget)
            else:
                self.reason = "holding"
        else:
            self._ready_ticks = 0
            self.reason = ("driving" if not stopping else
                           "reference_interlock" if not boost_allowed else "awaiting_heading_or_support")
            if moving:
                self._plan = self._moving_plan(applied, request, observation, wheel_budget)
                if self._plan is not None:
                    self._plan_goal = request
                    self.reason = "moving_deceleration"
        if self.traction_limited:
            self.reason = "traction_mismatch"
        self._last_request = request
        return anchor

    def target(self, dt):
        if self._plan is not None:
            return self._plan.sample(dt)
        return None
