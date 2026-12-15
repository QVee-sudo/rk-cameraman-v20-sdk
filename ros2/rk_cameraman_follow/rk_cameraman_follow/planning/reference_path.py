"""由自身里程计和跟随意图生成平面参考几何。"""
import math
from dataclasses import dataclass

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
    max_alignment_yaw_rad: float = .65
    fast_preview_start: float = .24
    fast_preview_span: float = .06
    prediction_horizon_s: float = 1.7

    def __post_init__(self):
        values = (self.prediction_horizon_s, self.horizon_s, self.min_length_m, self.max_length_m,
                  self.spacing_m, self.max_curvature_rad_m)
        if (any(not math.isfinite(value) or value <= 0. for value in values)
                or self.min_length_m > self.max_length_m or not 0. <= self.additional_preview_m < math.inf
                or not 0. < self.small_box_fraction < self.large_box_fraction < 1.
                or not 0. < self.fast_preview_span < self.fast_preview_start < 1.
                or not 0. < self.max_alignment_yaw_rad <= math.pi/2):
            raise ValueError("参考路径时域、长度、采样间隔、曲率或对正角度无效")


def build_reference_path(pose: tuple[float, float, float], intent: FollowIntent, settings=ReferencePathSettings(),
                         *, reachable_speed_m_s=None):
    """从 odom 位姿生成原地对正、直线或受限弧线参考，使用米与弧度。"""
    if intent.mode == FollowMode.TURN_ONLY:
        if not intent.bearing_rad or not math.isfinite(intent.bearing_rad) or intent.speed_m_s != 0.:
            return ()
        if not all(map(math.isfinite, pose)):
            raise ValueError("里程计无效")
        x, y, heading = pose
        limit = settings.max_alignment_yaw_rad
        delta = min(limit, max(-limit, intent.bearing_rad))
        return (pose, (x, y, math.remainder(heading+delta, math.tau)))
    if intent.mode != FollowMode.FOLLOW or intent.speed_m_s <= 0.:
        return ()
    start_x, start_y, heading = pose
    if not all(map(math.isfinite, (*pose, intent.speed_m_s, intent.yaw_rate_rad_s))):
        raise ValueError("里程计或运动意图无效")

    # 框较小时允许稍长的前向预览，框接近目标尺度时收回该余量。
    # 此处调整的是规划视距，几何路径的起点始终取机器人自己的里程计。
    height = intent.control_height_fraction
    if height is None:
        height = intent.height_fraction if intent.height_fraction is not None else settings.large_box_fraction
    preview = (settings.large_box_fraction-height)/(settings.large_box_fraction-settings.small_box_fraction)
    # 高速预览只给远小框。中等框仍保持原长度，避免局部引导把前方人物当作绕行目标。
    far_weight = max(0., min(1., (settings.small_box_fraction-height)/.06))
    base_preview = settings.max_length_m+settings.additional_preview_m*max(0., min(1., preview))
    fast_preview = min(.80, settings.prediction_horizon_s*max(0., intent.speed_m_s-1.))
    if intent.speed_m_s > 1.45:
        # 远处目标的高速参考覆盖 DWB 1.7 s 预测及 0.8 m 前向裁剪余量。
        # 仅在更小的图像尺度平滑启用长预瞄，减少近处人物落入路径终段而被引导绕行。
        sprint_weight = max(0., min(1., (settings.fast_preview_start-height)/settings.fast_preview_span))
        extra = max(0., intent.speed_m_s*settings.prediction_horizon_s+.80-base_preview-fast_preview)
        fast_preview += sprint_weight*extra
    length_limit = base_preview+far_weight*fast_preview
    length = min(length_limit, max(settings.min_length_m, intent.speed_m_s*settings.horizon_s))
    if reachable_speed_m_s is not None and not 0. < reachable_speed_m_s < math.inf:
        raise ValueError("当拍可达速度无效")
    # 用预测窗内可达的线速度将偏航意图转换为曲率，低速起步时也能及时转向。
    curve_speed = min(intent.speed_m_s, reachable_speed_m_s) if reachable_speed_m_s is not None else intent.speed_m_s
    requested_curvature = intent.yaw_rate_rad_s/curve_speed
    curvature = math.copysign(min(abs(requested_curvature), settings.max_curvature_rad_m), requested_curvature)
    count = max(1, math.ceil(length/settings.spacing_m))
    # 低速急弯允许更小的半径。截断远端预览，避免路径切线指回车后。
    if abs(curvature)*length > math.pi/2:
        length = (math.pi/2)/abs(curvature)
    poses = [(start_x, start_y, heading)]
    for index in range(1, count+1):
        distance = length*index/count
        half_turn = curvature*distance/2
        chord = 2*math.sin(half_turn)/curvature if curvature else distance
        poses.append((start_x+chord*math.cos(heading+half_turn),
                      start_y+chord*math.sin(heading+half_turn),
                      math.remainder(heading+2*half_turn, math.tau)))
    return tuple(poses)
