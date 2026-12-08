"""由自身里程计和跟随意图生成前向二维参考几何。"""
from dataclasses import dataclass
import math

from .follow_intent import FollowIntent, FollowMode


@dataclass(frozen=True)
class ReferencePathSettings:
    horizon_s: float = 3.0
    min_length_m: float = 1.1
    max_length_m: float = 2.05
    additional_preview_m: float = .80
    small_box_fraction: float = .33
    large_box_fraction: float = .43
    spacing_m: float = .10
    max_curvature_rad_m: float = .35/1.30

    def __post_init__(self):
        values = (self.horizon_s, self.min_length_m, self.max_length_m,
                  self.spacing_m, self.max_curvature_rad_m)
        if (any(not math.isfinite(value) or value <= 0. for value in values)
                or self.min_length_m > self.max_length_m or not 0. <= self.additional_preview_m < math.inf
                or not 0. < self.small_box_fraction < self.large_box_fraction < 1.):
            raise ValueError("参考路径时域、长度、采样间隔或曲率无效")


def build_reference_path(pose: tuple[float, float, float], intent: FollowIntent, settings=ReferencePathSettings()):
    """从 odom 车身姿态展开直线或限曲率弧线，结果为米和弧度。"""
    if intent.mode != FollowMode.FOLLOW or intent.speed_m_s <= 0.:
        # 零速与待对正均撤回参考。避免通过重叠路径点要求 DWB 原地转向。
        return ()
    start_x, start_y, heading = pose
    if not all(map(math.isfinite, (*pose, intent.speed_m_s, intent.yaw_rate_rad_s))):
        raise ValueError("里程计或运动意图无效")

    # 框较小时允许稍长的前向预览，框接近目标尺度时收回该余量。
    # 此处调整的是规划视距，几何路径的起点始终取机器人自己的里程计。
    height = intent.height_fraction if intent.height_fraction is not None else settings.large_box_fraction
    preview = (settings.large_box_fraction-height)/(settings.large_box_fraction-settings.small_box_fraction)
    length_limit = settings.max_length_m+settings.additional_preview_m*max(0., min(1., preview))
    length = min(length_limit, max(settings.min_length_m, intent.speed_m_s*settings.horizon_s))
    requested_curvature = intent.yaw_rate_rad_s/intent.speed_m_s
    # Humble 的绝对速度上限同时按比例缩放偏航速度，曲率须落在同一采样包络内。
    curvature = math.copysign(min(abs(requested_curvature), settings.max_curvature_rad_m), requested_curvature)
    count = max(1, math.ceil(length/settings.spacing_m))
    poses = [(start_x, start_y, heading)]
    for index in range(1, count+1):
        distance = length*index/count
        half_turn = curvature*distance/2
        chord = 2*math.sin(half_turn)/curvature if curvature else distance
        poses.append((start_x+chord*math.cos(heading+half_turn),
                      start_y+chord*math.sin(heading+half_turn),
                      math.remainder(heading+2*half_turn, math.tau)))
    return tuple(poses)
