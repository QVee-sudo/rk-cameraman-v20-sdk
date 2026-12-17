"""用公开相机标定与曝光时的 odom 位姿，把机身深度投影到云台 RGB。"""

from dataclasses import dataclass
from functools import lru_cache

import numpy as np


def calibration(k, odom_from_optical):
    """两路 CameraInfo 均为校正后针孔相机，像素中心使用整数坐标。"""
    camera = np.asarray(k, dtype=float).reshape(3, 3)
    pose = np.asarray(odom_from_optical, dtype=float).reshape(4, 4)
    rotation = pose[:3, :3]
    if (not np.isfinite(camera).all() or min(camera[0, 0], camera[1, 1]) <= 0.
            or camera[0, 1] != 0. or camera[1, 0] != 0.
            or not np.allclose(camera[2], (0., 0., 1.))
            or not np.isfinite(pose).all() or not np.allclose(pose[3], (0., 0., 0., 1.))
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6)
            or np.linalg.det(rotation) <= 0.):
        raise ValueError("无效的相机标定或位姿")
    return camera, pose


def optical_ray(k, u, v):
    """图像边缘坐标 → 右、下、前。保留轴向分量 1，须乘光轴 Z。"""
    return np.array(((u - .5 - k[0, 2]) / k[0, 0], (v - .5 - k[1, 2]) / k[1, 1], 1.))


@lru_cache(maxsize=2)
def _rays(height, width, fx, fy, cx, cy):
    # 只缓存标定，不能在失锁或换人后沿用任何像素。
    v, u = np.indices((height, width), dtype=float)
    rays = np.stack(((u - cx) / fx, (v - cy) / fy, np.ones_like(u)), axis=-1)
    rays.setflags(write=False)
    return rays


@dataclass(frozen=True)
class DepthSample:
    z: float | None
    reason: str
    support: int = 0
    total: int = 0


def body_depth_sample(frame, rgb_k, rgb_pose, bbox_xyxy):
    """取投到 RGB 框中心 20% 的机身回波中位数，单位为 RGB 光轴米。

    两路相机可能有基线、不同朝向和时间差。各自使用曝光时刻的变换。
    此变换补偿相机运动，不估计曝光间隔内的主体运动，也不验证像素身份。
    """
    try:
        k, pose = calibration(frame.k, frame.odom_from_optical)
        image = frame.meters()
        height, width = image.shape
    except (ValueError, TypeError, BufferError):
        return DepthSample(None, "invalid_depth_geometry")
    valid = np.isfinite(image) & (image > 0.)
    if not valid.any():
        return DepthSample(None, "no_valid_depth")

    rays = _rays(height, width, k[0, 0], k[1, 1], k[0, 2], k[1, 2])
    rotation = rgb_pose[:3, :3].T @ pose[:3, :3]
    origin = rgb_pose[:3, :3].T @ (pose[:3, 3] - rgb_pose[:3, 3])
    direction = rays @ rotation.T
    left, top, right, bottom = bbox_xyxy
    u, v = (left + right) / 2., (top + bottom) / 2.
    du, dv = (right - left) * .1, (bottom - top) * .1
    lo = optical_ray(rgb_k, u - du, v - dv)
    hi = optical_ray(rgb_k, u + du, v + dv)

    def central(depth):
        # 在 RGB 归一化平面做半开区间检验。只保留两相机前方的点。
        x, y, z = (origin[i] + depth * direction[:, :, i] for i in range(3))
        inside = ((depth > 0.) & (z > 0.)
                  & (lo[0] * z <= x) & (x < hi[0] * z)
                  & (lo[1] * z <= y) & (y < hi[1] * z))
        return inside, z

    observed, z = central(np.where(valid, image, 0.))
    if not observed.any():
        return DepthSample(None, "no_roi_returns")
    candidate = float(np.median(z[observed]))
    center = rotation.T @ (candidate * optical_ray(rgb_k, u, v) - origin)
    if (center[2] <= 0.
            or not 0. <= k[0, 0] * center[0] / center[2] + k[0, 2] + .5 < width
            or not 0. <= k[1, 1] * center[1] / center[2] + k[1, 2] + .5 < height):
        return DepthSample(None, "center_outside_depth")

    # 两相机采样密度不同。以候选中位数所在平面与机身射线交点计应有
    # 样本数，缺测保留在分母；平面交点只判断覆盖，绝不作为实测距离。
    dz = direction[:, :, 2]
    virtual = np.divide(candidate - origin[2], dz, out=np.zeros_like(dz), where=np.abs(dz) > 1e-9)
    expected, _ = central(virtual)
    support = int(np.count_nonzero(observed & expected))
    total = int(np.count_nonzero(expected))
    if not total or support * 2 < total:
        return DepthSample(None, "insufficient_roi_support", support, total)
    return DepthSample(candidate, "projected", support, total)
