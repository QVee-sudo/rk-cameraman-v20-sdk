"""仿真云台的指令行程和最大参考角速度，单位 rad、rad/s。"""
import math

ANGLES = (math.radians(135), math.radians(15))
SLEW = (6., 4.)
# 端点收速时间和卸力容差。保留 ±135° 输入及参考，避免静态偏置将电机持续压在止挡上。
YAW_APPROACH_S = .065
YAW_UNLOAD_RAD = math.radians(.3)


def limit_effort(torque, joint, axis, kd, damping, hold):
    """约束位置环驱动力，保留原电机保护作为最后一道检查。"""
    speed = SLEW[axis]
    # 位置误差过大时，限制驱动力至匀速所需的阻尼力矩，避免积分步内反复触发速度保护。
    rate = joint.velocity_rad_s
    center = hold - kd*rate
    budget = (kd + damping)*speed
    torque = min(center+budget, max(center-budget, torque))
    if axis == 0:
        # 偏航端点就是机械边界。根据编码器剩余角度收速，端点卸掉向外的静态偏置。
        sign = math.copysign(1., joint.position_rad)
        remaining = ANGLES[0]-abs(joint.position_rad)-YAW_UNLOAD_RAD
        approach = (kd+damping)*remaining/YAW_APPROACH_S - sign*kd*rate
        torque = sign*min(sign*torque, approach)
    return torque
