"""在已有平衡控制器基础上实现的纯传感器倒地恢复实验功能。"""
from dataclasses import dataclass, replace
import math

import numpy as np
from scipy.spatial.transform import Rotation

from .control_api import JOINT_NAMES
from .sensor_state import PlanarOdometryError, SensorOdometry, attitude_from_up
from ..types import JointReading, MotionCommand


@dataclass(frozen=True)
class RiseAction:
    hips_before: float
    hips_after: float
    wheels_before: float
    wheels_after: float
    switch_s: float


FRONT = RiseAction(32., 58., 1., -1., .24)
REAR = RiseAction(38., 58., -1., 1., .21)
SEATED = RiseAction(58., 58., -1., -1., .13)
MAX_RECOVERY_S = 8.
# 从可选择起身动作的倾角开始，优先收回云台，不再保持侧向视线。
UPRIGHT_Z = math.cos(math.radians(35.))
ZERO_EFFORT = dict.fromkeys(JOINT_NAMES, 0.)
NEUTRAL = MotionCommand()


def select_action(up, *, retry):
    if up[2] >= UPRIGHT_Z or up[2] < -.45 or abs(up[1]) > abs(up[0]):
        return None
    if up[0] < 0.:
        return replace(REAR, switch_s=.38) if retry else REAR
    return SEATED if (up[2] > .5) != retry else FRONT


def landed_up(imu):
    force = np.asarray(imu.specific_force_m_s2)
    norm = np.linalg.norm(force)
    if math.hypot(*imu.angular_velocity_rad_s) > .22 or not 8.3 <= norm <= 11.3:
        return None
    return force/norm


def up_z(observation):
    _, x, y, _ = observation.base_in_odom.quaternion_wxyz
    return 1.-2.*(x*x+y*y)


class FallRecovery:
    """SDK 每请求一步，就执行一次倒地恢复或常规平衡控制。"""

    def __init__(self, sim):
        self.sim = sim
        self.reset()

    def reset(self):
        self.phase = "drive"
        self.reason = None
        self.attempts = 0
        self.recovery_started = None
        self.balance_started = None
        self.gimbal_hold = None
        self.quiet_since = None
        self.steep_ticks = 0
        self.landed_ticks = 0
        self.orientation = None

    def step(self, command, *, release_neutral=True):
        sim = self.sim
        if self.phase == "paused":
            return sim.observation
        if self.recovery_started is not None and sim.time_s-self.recovery_started >= MAX_RECOVERY_S-1e-9:
            self.phase, self.reason = "paused", "Self-righting deadline reached"
            return sim.observation
        if self.phase == "settle":
            return (yield from self._settle())
        if self.phase == "rise":
            return (yield from self._rise())
        if self.phase in ("neutral", "balance", "capture"):
            # 只保留接管前的编码器角度，底盘始终零指令。交接拍也不能让云台跳回正前方。
            release = self.phase == "neutral" and release_neutral and command is not None and not (
                command.speed_m_s or command.yaw_rate_rad_s)
            command = NEUTRAL
            if self.gimbal_hold is not None:
                yaw, pitch = self.gimbal_hold
                command = replace(NEUTRAL, gimbal_yaw_rad=yaw, gimbal_pitch_rad=pitch)
            if release:
                self.reset()
        if self.phase in ("balance", "capture"):
            if up_z(sim.observation) >= math.cos(math.radians(15.)):
                sim._controller.ref.position = sim._controller.position
        try:
            obs = yield from sim._step_motion(command)
        except PlanarOdometryError:
            self._wait_to_rise("Wheel axis outside planar odometry range")
            return self._unavailable_odom(self._sample())

        vertical = up_z(obs)
        if vertical < math.cos(math.radians(85.)):
            self._wait_to_rise("Tilt exceeded 85 degrees")
        elif self.phase in ("balance", "capture"):
            self._check_balance(obs, vertical)
        elif self.phase == "drive" and vertical < math.cos(math.radians(20.)):
            self._begin_balance("balance")
        if self.phase in ("settle", "paused"):
            return self._unavailable_odom(self._sample())
        return sim.observation

    def _begin_balance(self, phase):
        self.phase = phase
        self.gimbal_hold = None
        if phase == "balance" and up_z(self.sim.observation) >= UPRIGHT_Z:
            self.gimbal_hold = tuple(self.sim._sensor_state.joint(name).position_rad
                                     for name in ("gimbal_yaw_joint", "gimbal_pitch_joint"))
        self.balance_started = self.sim.time_s
        self.quiet_since = None
        self.steep_ticks = 0
        controller = self.sim._controller
        # 恢复控制重新建立姿态参考，清除上一次运动的制动轨迹。
        controller.brake.reset()
        controller.reference.applied = None
        controller.ref.position = controller.position
        controller.ref.yaw_rate = 0.
        controller.previous_speed = None

    def _check_balance(self, obs, vertical):
        if vertical < UPRIGHT_Z:
            self.gimbal_hold = None
        speed = abs(self.sim._controller.previous_speed)
        gravity = math.hypot(*obs.imu.specific_force_m_s2)
        gyro = math.hypot(*obs.imu.angular_velocity_rad_s)
        steady = (vertical >= math.cos(math.radians(8.)) and speed <= .15 and gyro <= .35
                  and 8.3 <= gravity <= 11.3 and not obs.guards)
        if not steady:
            self.quiet_since = None
        elif self.quiet_since is None:
            self.quiet_since = obs.time_s
        elif obs.time_s-self.quiet_since >= .5-1e-9:
            self.phase, self.reason = "neutral", None
            self.recovery_started = None
            return

        if self.phase == "balance" and self.sim._drive["speed_limit"] <= 3.6:
            severe = vertical < math.cos(math.radians(65.))
            self.steep_ticks = self.steep_ticks+1 if severe else 0
            if self.steep_ticks >= round(.30*self.sim.control_hz):
                self._wait_to_rise("Severe tilt persisted")
                return
        if obs.time_s-self.balance_started >= 3.-1e-9:
            self._wait_to_rise("Balance capture timed out")

    def _wait_to_rise(self, reason):
        self.gimbal_hold = None
        self.reason = reason
        if self.attempts >= 2:
            self.phase = "paused"
            return
        self.phase = "settle"
        self.wait_started = self.sim.time_s
        self.landed_ticks = 0
        self.orientation = None
        if self.recovery_started is None:
            self.recovery_started = self.wait_started

    def _sample(self):
        return self.sim._read_frame()

    def _step_effort(self, effort):
        yield from self.sim._advance(effort)
        return self._sample()

    def _settle(self):
        frame = self._sample()
        up = landed_up(frame.imu)
        self.landed_ticks = self.landed_ticks+1 if up is not None else 0
        if self.sim.time_s-self.wait_started >= 4.2-1e-9:
            self.phase, self.reason = "paused", "IMU did not settle"
            return self._unavailable_odom(frame)
        if self.landed_ticks < round(.12*self.sim.control_hz):
            return self._unavailable_odom((yield from self._step_effort(ZERO_EFFORT)))

        action = select_action(up, retry=self.attempts > 0)
        if action is None:
            self.phase, self.reason = "paused", "No validated action for this attitude"
            return self._unavailable_odom(frame)
        self.action = action
        self.phase, self.reason = "rise", None
        self.attempts += 1
        self.rise_started = self.sim.time_s
        yaw = self.sim._estimator.orientation.as_euler("xyz")[2]
        self.orientation = attitude_from_up(up, yaw)
        return (yield from self._rise(frame))

    def _rise(self, frame=None):
        sim = self.sim
        frame = self._sample() if frame is None else frame
        elapsed = sim.time_s-self.rise_started
        action = self.action
        hips, wheels = (action.hips_before, action.wheels_before) if elapsed < action.switch_s else (
            action.hips_after, action.wheels_after)
        effort = {}
        for side, leg in sim._legs.items():
            name = f"{side}_hip_joint"
            joint = frame.joint(name)
            desired = math.radians(hips-leg.cad_zero_deg)
            effort[name] = 20.*(desired-joint.position_rad)-.5*joint.velocity_rad_s
            name = f"{side}_wheel_joint"
            effort[name] = wheels*sim._torque_caps[name]
        for joint in frame.joints[4:]:
            effort[joint.name] = -2.*joint.position_rad-.05*joint.velocity_rad_s
        after = yield from self._step_effort(effort)
        gyro = np.asarray(frame.imu.angular_velocity_rad_s)+np.asarray(after.imu.angular_velocity_rad_s)
        self.orientation *= Rotation.from_rotvec(.5*gyro/sim.control_hz)
        if elapsed >= action.switch_s and self.orientation.as_matrix()[2, 2] >= math.cos(math.radians(12.)):
            self._handoff()
            return sim.observation
        if sim.time_s-self.rise_started >= 1.45-1e-9:
            self._wait_to_rise("Actuation did not reach capture attitude")
        return self._unavailable_odom(after)

    def _handoff(self):
        sim = self.sim
        old = sim._estimator
        estimator = SensorOdometry(old.legs, old.radius, old.attitude_time_s)
        estimator.orientation = self.orientation
        estimator.aligned = True
        # 执行电机恢复动作时，保留里程计原点，并保持上次的平移量。
        estimator.axle_position = old.axle_position.copy()
        sim._estimator = estimator
        sim._sample()
        sim._command = NEUTRAL
        sim.stop()
        sim._observation = sim._observe({})
        controller = sim._controller
        controller.ref = replace(controller.ref, speed=0., position=0., yaw_rate=0., yaw=0.)
        controller.position = controller.acceleration = 0.
        self._begin_balance("capture")

    def _unavailable_odom(self, frame):
        sim = self.sim
        old = sim.observation
        pose = old.base_in_odom
        if self.orientation is not None:
            orientation = sim._odom_from_initial*self.orientation
            pose = replace(pose, quaternion_wxyz=tuple(orientation.as_quat(scalar_first=True)))
        odom = replace(old.odometry, time_s=sim.time_s, forward_speed_m_s=0., left_speed_m_s=0., yaw_rate_rad_s=0.)
        joints = tuple(JointReading(j.name, j.position_rad, j.velocity_rad_s) for j in frame.joints)
        sim._observation = replace(old, time_s=sim.time_s, step_index=frame.step_index, imu=frame.imu, joints=joints,
                                   odometry=odom, base_in_odom=pose, odometry_valid=False, command=NEUTRAL,
                                   speed_reference_m_s=0., yaw_reference_rad_s=0., guards=sim._state.guards,
                                   motion_reference=None)
        return sim.observation
