"""将当前仿真人物的名义跟随距离换算为二维构图尺度。"""
import math


FOLLOW_DISTANCE_PARAMETER = "follow_distance_m"
# 轮轴到人物中心的正面静立标定距离乘以等效框尺度。
SIM_SCALE_DISTANCE_M = 1.407


def simulation_target_scale(distance_m):
    if not math.isfinite(distance_m) or distance_m <= SIM_SCALE_DISTANCE_M:
        raise ValueError(f"期望跟随距离须为大于 {SIM_SCALE_DISTANCE_M} m 的有限数值")
    return SIM_SCALE_DISTANCE_M / distance_m
