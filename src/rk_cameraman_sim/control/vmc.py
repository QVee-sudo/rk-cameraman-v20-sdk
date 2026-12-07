"""V20 四连杆微分运动学和髋关节准静态力映射。"""
from dataclasses import dataclass

import numpy as np

from .four_bar import Leg, pitch, xz

# 在 ROS 坐标系 X 朝前、Z 朝上的平面内，d R_y(q)/dq = S R_y(q)。
S = np.array([[0., 1.], [-1., 0.]])


def differential(leg: Leg, q: float):
    auxiliary, knee, wheel = leg.solve(q)
    shin = q + knee
    c = leg.a + pitch(q) @ (leg.c0 - leg.a)
    bd = pitch(auxiliary) @ (leg.d0 - leg.b)
    d = leg.b + bd
    cd = d - c
    dc = S @ (c - leg.a)
    # 对确定实际 D 点关节的两个圆约束分别求导。
    dd = np.linalg.solve(np.vstack([bd, cd]), [0., cd @ dc])
    daux = (S @ bd) @ dd / (bd @ bd)
    dshin = (S @ cd) @ (dd - dc) / (cd @ cd)
    dw = dc + dshin * (S @ (xz(wheel) - c))
    return auxiliary, shin, c, dc, wheel, dw, daux, dshin


def kinematics(leg: Leg, q: float):
    """返回基座坐标系下的轮心 XYZ、完整 dW/dq 向量及 d(-Wz)/dq。"""
    _, _, _, _, wheel, dw, _, _ = differential(leg, q)
    return wheel, np.array([dw[0], 0., dw[1]]), -float(dw[1])


def leg_gravity(leg: Leg, q: float, side: str, inertials, gravity_xz):
    """计算机身基座固定时四条腿部连杆的势能及其导数。"""
    return _gravity_from_geometry(leg, q, side, inertials, gravity_xz, differential(leg, q))


def _gravity_from_geometry(leg, q, side, inertials, gravity_xz, geometry):
    aux, shin, c, dc, wheel, dw, daux, dshin = geometry
    energy = gradient = 0.0
    zero = np.zeros(2)
    for link, origin, velocity, angle, rate in (
        ("thigh", leg.a, zero, q, 1.0),
        ("auxiliary", leg.b, zero, aux, daux),
        ("shin", c, dc, shin, dshin),
        ("wheel", xz(wheel), dw, shin, dshin),
    ):
        inertial = inertials[f"{side}_{link}"]
        arm = pitch(angle) @ xz(inertial["center_of_mass_m"])
        mass = inertial["mass_kg"]
        energy -= mass * (gravity_xz @ (origin + arm))
        gradient -= mass * (gravity_xz @ (velocity + rate * (S @ arm)))
    return float(energy), float(gradient)


@dataclass(frozen=True)
class Support:
    stiffness_n_m: float = 1500.
    damping_n_s_m: float = 30.
    min_force_n: float = 0.
    max_force_n: float = 75.

    def hip_torque(self, leg, side, inertials, q, qd, nominal_q, normal_n, world_up_in_base):
        geometry = differential(leg, q)
        wheel, dw = geometry[4:6]
        jac, jh = np.array([dw[0], 0., dw[1]]), -float(dw[1])
        nominal_h = -leg.solve(nominal_q)[2][2]
        force = np.clip(normal_n + self.stiffness_n_m * (nominal_h + wheel[2])
                        - self.damping_n_s_m * jh * qd, self.min_force_n, self.max_force_n)
        _, gravity = _gravity_from_geometry(leg, q, side, inertials, -9.81 * xz(world_up_in_base), geometry)
        # F 是地面对机器人的外力，电机输出与 J^T F 方向相反。
        return float(gravity - jac @ (force * world_up_in_base)), float(force)
