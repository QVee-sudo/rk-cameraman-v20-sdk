"""与仿真引擎解耦的速度参考生成和车轮力矩分配。"""
from collections import deque
from dataclasses import dataclass, field, replace
import math

import numpy as np
from scipy.spatial.transform import Rotation

from ..types import MotionSetpoint
from .braking import BrakeTarget
from .gimbal_limits import ANGLES, SLEW, limit_effort
from .control_api import BaseState, State


WHEELS = ("left_wheel_joint", "right_wheel_joint")
STOP_RELEASE_JERK = .9  # m/s³


def clip(value, cap):
    return max(-cap, min(cap, value))


def turn_rate_limit(speed, maximum_rate, lateral_acceleration):
    return lateral_acceleration/max(abs(speed), lateral_acceleration/maximum_rate)


@dataclass(frozen=True)
class TurnLimits:
    rate_rad_s: float
    acceleration_rad_s2: float
    lateral_acceleration_m_s2: float
    rate_feedback: float = .08


@dataclass
class _StopTail:
    direction: float
    speed: float
    deceleration: float
    plateau_s: float
    elapsed_s: float = 0.

    @property
    def in_release_ramp(self):
        return self.elapsed_s >= self.plateau_s

    @property
    def end_s(self):
        return self.plateau_s+self.deceleration/STOP_RELEASE_JERK

    def step(self, dt):
        self.elapsed_s += dt
        if self.elapsed_s < self.plateau_s:
            return self.direction*(self.speed-self.deceleration*self.elapsed_s)
        # 线性减小减速度幅值时，剩余速度按二次曲线变化，
        # 并在斜坡末端前单调降至零。
        remaining_time = max(0., self.end_s-self.elapsed_s)
        return self.direction*.5*STOP_RELEASE_JERK*remaining_time**2


@dataclass
class MotionReference:
    dt: float
    speed: float = 0.
    yaw_rate: float = 0.
    position: float = 0.
    yaw: float = 0.
    speed_limit: float = .25
    acceleration_limit: float = .30
    speed_smoothing_s: float = 0.
    speed_ramp_share: float = 0.
    speed_window_s: float = 0.
    yaw_rate_limit: float = .9
    yaw_acceleration_limit: float = 1.5
    smooth_stop: bool = False
    _ramp_speed: float | None = field(default=None, init=False, repr=False)
    _smoothed_speed: float | None = field(default=None, init=False, repr=False)
    _speed_window: deque | None = field(default=None, init=False, repr=False)
    _stop_tail: _StopTail | None = field(default=None, init=False, repr=False)
    _stop_ticks: int | None = field(default=None, init=False, repr=False)
    _last_acceleration: float = field(default=0., init=False, repr=False)
    _smooth_restart: bool = field(default=False, init=False, repr=False)

    @property
    def releasing_stop(self):
        return self._stop_tail is not None and self._stop_tail.in_release_ramp

    def _update_stop_tail(self, speed):
        if speed:
            if self._stop_tail is not None:
                if self._stop_tail.in_release_ramp and self.speed:
                    # 先完成短时制动退出，避免制动直接切到全加速斜坡时
                    # 出现俯仰尖峰。
                    return
                if self._stop_tail.in_release_ramp:
                    self._smooth_restart = self._stop_tail.elapsed_s-self._stop_tail.end_s < .2
                    self._speed_window = None
                    self._ramp_speed = self._smoothed_speed = self.speed
                self._stop_tail = None
            self._stop_ticks = 0
        elif self._stop_ticks is not None:
            if self._stop_ticks == 0 and abs(self._last_acceleration) > 1e-9:
                self._stop_ticks = None
                return
            if self._stop_ticks == round(self.speed_window_s/self.dt):
                direction = math.copysign(1., self.speed)
                deceleration = self.acceleration_limit
                tail_speed = deceleration**2/(2*STOP_RELEASE_JERK)
                # 沿用已验证的制动起始段。达到全减速度后，且仍有足够余速
                # 完成平滑退出时，才接入制动末段。
                if (deceleration > 0. and abs(self.speed) >= tail_speed and
                        abs(direction*self._last_acceleration+deceleration) < 1e-9):
                    plateau = (abs(self.speed)-tail_speed)/deceleration
                    self._stop_tail = _StopTail(direction, abs(self.speed), deceleration, plateau)
            self._stop_ticks += 1

    def _command_speed(self, speed):
        max_speed_change = self.acceleration_limit*self.dt
        ramp_speed = self.speed if self._ramp_speed is None else self._ramp_speed
        self._ramp_speed = ramp_speed + clip(clip(speed, self.speed_limit)-ramp_speed, max_speed_change)
        next_speed = self._ramp_speed
        if self.speed_window_s:
            # 斜坡的最后一批样本退出窗口后，有限窗口均值达到恒定目标，
            # 同时保持斜率上限。
            if self._speed_window is None:
                size = max(1, round(self.speed_window_s/self.dt))
                self._speed_window = deque([ramp_speed]*size, maxlen=size)
            self._speed_window.append(next_speed)
            filtered = math.fsum(self._speed_window)/len(self._speed_window)
            next_speed = filtered + self.speed_ramp_share*(next_speed-filtered)
        elif self.speed_smoothing_s:
            # 混合限速率曲线与滤波曲线，两者都满足相同的加速度限制，
            # 速度指令反向时也适用。
            weight = -math.expm1(-self.dt/self.speed_smoothing_s)
            filtered = self.speed if self._smoothed_speed is None else self._smoothed_speed
            self._smoothed_speed = filtered + weight*(next_speed-filtered)
            next_speed = self._smoothed_speed + self.speed_ramp_share*(next_speed-self._smoothed_speed)
        return next_speed

    def update(self, speed, yaw_rate):
        if self.smooth_stop and self.speed_window_s:
            self._update_stop_tail(speed)
        if self._stop_tail is None:
            next_speed = self._command_speed(speed)
            if self._smooth_restart:
                # 机身仍在从制动姿态恢复时可能收到新的行驶指令，
                # 此时减小起步加速度的初始跃变。
                step = next_speed-self.speed
                self._smooth_restart = abs(step) > 1e-9
                if self._smooth_restart:
                    next_speed = self.speed-step*math.expm1(-self.dt/.15)
        else:
            stock_speed = self._command_speed(0.)
            tail_speed = self._stop_tail.step(self.dt)
            next_speed = tail_speed if self.releasing_stop else stock_speed
        next_rate = self.yaw_rate + clip(clip(yaw_rate, self.yaw_rate_limit)-self.yaw_rate,
                                        self.yaw_acceleration_limit*self.dt)
        self.position += .5*self.dt*(self.speed+next_speed)
        self.yaw += .5*self.dt*(self.yaw_rate+next_rate)
        self._last_acceleration = (next_speed-self.speed)/self.dt
        self.speed, self.yaw_rate = next_speed, next_rate
        return self._last_acceleration


def acceleration_trim(model):
    """求取轮轴以恒定加速度运动所需的俯仰角和车轮总力矩。"""
    a, b = np.asarray(model["A_c"]), np.asarray(model["B_c"])
    # 矩阵索引 1 和 3 分别对应轮轴加速度和俯仰角加速度。
    # 固定倾角产生轮轴加速度时，俯仰角加速度应保持为零。
    return np.linalg.solve(np.column_stack((a[[1, 3], 2], b[[1, 3], 0])), [1., 0.])


def balance_priority(common, differential, cap):
    common = clip(common, cap)
    delta = clip(differential, cap-abs(common))
    return common-delta, common+delta


def differential_hip_targets(average_deg, roll_rad, rate_rad_s, minimum_deg, maximum_deg):
    # 左侧安装点升高时，缩短左腿可降低该侧。
    room = min(.9, average_deg-minimum_deg, maximum_deg-average_deg)
    correction = clip(math.degrees(.75*roll_rad+.045*rate_rad_s), room)
    return average_deg+correction, average_deg-correction


def heading_kinematics(attitude, angular_velocity):
    forward = attitude.as_matrix()[:, 0]
    yaw = math.atan2(forward[1], forward[0])
    deriv = np.cross(angular_velocity, forward)
    rate = (forward[0]*deriv[1]-forward[1]*deriv[0])/float(forward[:2] @ forward[:2])
    return yaw, float(rate)


def heading_frame(state: State):
    base = state.base
    attitude = Rotation.from_quat(base.world_quaternion_wxyz, scalar_first=True)
    yaw, rate = heading_kinematics(attitude, base.world_angular_velocity_rad_s)
    local = Rotation.from_euler("z", -yaw)
    return replace(state, base=BaseState(tuple(local.apply(base.world_position_m)),
                   tuple((local*attitude).as_quat(scalar_first=True)),
                   tuple(local.apply(base.world_linear_velocity_m_s)),
                   tuple(local.apply(base.world_angular_velocity_rad_s)))), yaw, rate


class UnifiedMotionReferenceGenerator:
    """从最后的有效参考续接运动目标，输出纵向、姿态和航向参考。"""

    def __init__(self, dt, brake, trim, turn_limits):
        self.ref = MotionReference(dt)
        self.brake, self.trim = brake, trim
        self.acceleration = 0.
        self.applied = None
        if turn_limits:
            self.ref.yaw_rate_limit = turn_limits.rate_rad_s
            self.ref.yaw_acceleration_limit = turn_limits.acceleration_rad_s2

    def advance(self, forward, yaw_rate, observation, straight, supported, rate, wheel_budget,
                residual, rapid_stop, equilibrium_pitch):
        anchor = self.brake.prepare(
            self.ref, forward, observation, straight, stopping=not (forward or yaw_rate),
            supported=supported, yaw_rate=rate, applied=self.applied,
            wheel_budget=wheel_budget, traction_residual=residual, turn_request=yaw_rate,
            rapid_stop=rapid_stop,
        )
        if anchor is not None:
            self.ref = replace(self.ref, position=anchor.position, speed=anchor.speed)
            self.acceleration = 0.
        acceleration = self.ref.update(forward, yaw_rate)
        previous_acceleration = self.acceleration
        target = self.brake.target(self.ref.dt)
        # 高速急停等待俯仰准入时，尽快撤掉上一段正加速度留下的前倾参考。
        settling_stop = (target is None and rapid_stop and not (forward or yaw_rate)
                         and supported and not self.brake.traction_limited
                         and observation[1] >= 2.2 and previous_acceleration > 0.)
        time_constant = .06 if settling_stop else .12
        self.acceleration += (1-math.exp(-self.ref.dt/time_constant))*(acceleration-self.acceleration)
        if target is None:
            lean, drive_torque = self.trim*self.acceleration
            target = BrakeTarget(self.ref.position, self.ref.speed, lean, 0., drive_torque)
        else:
            gain, coupling, a_pitch, b_pitch = self.brake.coefficients
            acceleration = gain*target.pitch+coupling*(a_pitch*target.pitch+b_pitch*target.torque)
        self.applied = target
        setpoint = MotionSetpoint(target.position, target.speed, acceleration, equilibrium_pitch+target.pitch,
                                  target.pitch_rate, target.torque, self.ref.yaw, self.ref.yaw_rate)
        return target, previous_acceleration, setpoint


class MotionController:
    """将经过整形的参考量以前馈方式送入已有的中间腿姿控制器。"""

    def __init__(self, policy, postures, wheel_cap, dt, gimbal_pitch_kd, trim, turn_limits=None, *,
                 brake, gimbal_damping):
        self.policy, self.postures, self.wheel_cap = policy, postures, wheel_cap
        self.turn_limits = turn_limits
        self.reference = UnifiedMotionReferenceGenerator(dt, brake, trim, turn_limits)
        self.gimbal_pitch_kd = gimbal_pitch_kd
        self.gimbal_damping = gimbal_damping
        self.position = 0.
        self.previous_speed = None
        self.trim = trim
        self.stop_pitch_rate = 0.
        self.stop_release_weight = 0.
        self.gimbal_setpoints = [0., 0.]
        self.roll_hip_offset_deg = 0.
        self._previous_base_velocity = None
        self.traction_residual = 0.

    @property
    def brake(self):
        return self.reference.brake

    @property
    def ref(self):
        return self.reference.ref

    @ref.setter
    def ref(self, reference):
        self.reference.ref = reference

    @property
    def acceleration(self):
        return self.reference.acceleration

    @acceleration.setter
    def acceleration(self, acceleration):
        self.reference.acceleration = acceleration

    @property
    def _applied_reference(self):
        return self.reference.applied

    def _update_traction_residual(self, state, yaw, attitude):
        velocity = np.asarray(state.base.world_linear_velocity_m_s)
        if self._previous_base_velocity is not None:
            direction = np.array([math.cos(yaw), math.sin(yaw), 0.])
            wheel_acceleration = (velocity-self._previous_base_velocity) @ direction / self.ref.dt
            # 前向轴在水平面内，重力在该轴的投影为零。比较同一基座点的加速度。
            inertial_acceleration = (attitude @ state.imu.specific_force_m_s2)[0]
            residual = wheel_acceleration-inertial_acceleration
            self.traction_residual += -math.expm1(-self.ref.dt/.035)*(residual-self.traction_residual)
        self._previous_base_velocity = velocity

    def command(self, state, forward, yaw_rate, hip_deg, *, level_roll=False, gimbal=(0., 0.), rapid_stop=True):
        local, yaw, rate = heading_frame(state)
        heading, target_pitch = self.postures.T
        hip_deg = max(heading[0], min(hip_deg, heading[-1]))
        hips = dict.fromkeys(self.policy.legs, hip_deg)
        offset = 0.
        if level_roll:
            orientation = Rotation.from_quat(local.base.world_quaternion_wxyz, scalar_first=True).as_matrix()
            roll = math.atan2(orientation[2, 1], orientation[2, 2])
            left, _ = differential_hip_targets(
                hip_deg, roll, local.base.world_angular_velocity_rad_s[0], heading[0], heading[-1])
            offset = left-hip_deg
        if level_roll or self.roll_hip_offset_deg:
            # 限制调平修正量的变化率，避免 IMU 启动瞬态引起髋关节指令阶跃。
            room = min(hip_deg-heading[0], heading[-1]-hip_deg)
            self.roll_hip_offset_deg = clip(self.roll_hip_offset_deg +
                                            clip(offset-self.roll_hip_offset_deg, 4.*self.ref.dt), room)
            hips["left"] += self.roll_hip_offset_deg
            hips["right"] -= self.roll_hip_offset_deg
        measured = []
        for side, leg in self.policy.legs.items():
            name = f"{side}_hip_joint"
            measured.append(math.degrees(state.joint(name).position_rad)+leg.cad_zero_deg)
            self.policy.nominal_q[name] = math.radians(hips[side]-leg.cad_zero_deg)
        self.policy.theta_eq = float(np.interp(np.mean(measured), heading, target_pitch))
        observation, attitude = self.policy._observe(local)
        self._update_traction_residual(state, yaw, attitude)
        speed = observation[1]
        if self.previous_speed is None:
            self.ref.yaw = yaw
        else:
            # 沿实时航向积分带方向的轮轴位移。原地转向时，
            # 保留此前在固定坐标系中累积的位置误差方向。
            self.position += .5*self.ref.dt*(self.previous_speed+speed)
        self.previous_speed = speed
        if self.turn_limits:
            # 行驶与转向组合时，即便底盘仍处于静止，
            # 也按目标巡航速度计算允许的转向范围。
            requested_speed = min(abs(forward), self.ref.speed_limit)
            cap = turn_rate_limit(max(abs(speed), abs(self.ref.speed), requested_speed), self.turn_limits.rate_rad_s,
                                  self.turn_limits.lateral_acceleration_m_s2)
            yaw_rate = clip(yaw_rate, cap)
        supported = (hip_deg == 45. and not level_roll
                     and all(abs(angle-45.) <= 1. for angle in measured))
        straight = supported and not yaw_rate and abs(rate) < .12
        yaw_rate_gain = self.turn_limits.rate_feedback if self.turn_limits else .08
        yaw_error = math.remainder(self.ref.yaw-yaw, math.tau)
        differential = .40*yaw_error + yaw_rate_gain*(self.ref.yaw_rate-rate)
        wheel_budget = self.wheel_cap-abs(clip(differential, .22))
        target, previous_acceleration, setpoint = self.reference.advance(
            forward, yaw_rate, observation, straight, supported, rate, wheel_budget,
            self.traction_residual, rapid_stop, self.policy.theta_eq,
        )
        position_ref, speed_ref, lean, pitch_rate_ref, drive_torque = target
        error = observation.copy()
        error[:2] = self.position-position_ref, speed-speed_ref
        error[2] -= lean
        error[3] -= pitch_rate_ref
        if self.ref.smooth_stop:
            lean_rate = self.trim[0]*(self.acceleration-previous_acceleration)/self.ref.dt
            self.stop_pitch_rate += -math.expm1(-self.ref.dt/.22)*(lean_rate-self.stop_pitch_rate)
            if self.ref.releasing_stop:
                blend = max(0., 1.-abs(self.ref.speed)/.65)
                self.stop_release_weight = blend**2*(3.-2.*blend)
            else:
                # 收到新的行驶指令时，逐步撤销制动退出阶段的修正量。
                self.stop_release_weight = max(0., self.stop_release_weight-self.ref.dt/.12)
            error[3] -= self.stop_release_weight*self.stop_pitch_rate
        # 髋关节与云台指令继续由同一支撑控制策略生成。
        effort, _ = self.policy._support_effort(local, attitude)
        pitch = local.joint("gimbal_pitch_joint")
        effort[pitch.name] += (.05-self.gimbal_pitch_kd)*pitch.velocity_rad_s
        for i, (name, goal, cap, slew) in enumerate(zip(
                ("gimbal_yaw_joint", "gimbal_pitch_joint"), gimbal, ANGLES, SLEW)):
            self.gimbal_setpoints[i] += clip(clip(goal, cap)-self.gimbal_setpoints[i], self.ref.dt*slew)
            effort[name] = limit_effort(
                effort[name]+2.*self.gimbal_setpoints[i], local.joint(name), i,
                .05 if i == 0 else self.gimbal_pitch_kd, self.gimbal_damping[name],
                self.policy.gimbal_feedforward[name])
        common = float(drive_torque-self.policy.gain @ error)/2.
        yaw_error = math.remainder(self.ref.yaw-yaw, math.tau)
        differential = .40*yaw_error + yaw_rate_gain*(self.ref.yaw_rate-rate)
        effort.update(zip(WHEELS, balance_priority(common, clip(differential, .22), self.wheel_cap)))
        return effort, dict(speed=float(speed), speed_ref=speed_ref, position=self.position,
                            position_ref=position_ref, yaw=yaw, yaw_ref=self.ref.yaw, yaw_rate=rate,
                            yaw_rate_ref=self.ref.yaw_rate, hip_target=float(hip_deg),
                            left_hip_target=float(hips["left"]), right_hip_target=float(hips["right"]),
                            gimbal_yaw_ref_rad=self.gimbal_setpoints[0], gimbal_pitch_ref_rad=self.gimbal_setpoints[1],
                            pitch_error=float(observation[2]), pitch_feedforward=float(lean),
                            motion_setpoint=setpoint, acceleration_ref=setpoint.acceleration_m_s2,
                            pitch_rate_ref=setpoint.pitch_rate_rad_s, brake_feedforward_nm=setpoint.wheel_torque_ff_nm,
                            wheel_common=float(common), differential=float(differential),
                            brake_state=self.brake.state, brake_reason=self.brake.reason,
                            brake_wheel_budget_nm=wheel_budget,
                            brake_traction_confidence="limited" if self.brake.traction_limited else "nominal",
                            brake_acceleration_residual_m_s2=float(self.traction_residual))
