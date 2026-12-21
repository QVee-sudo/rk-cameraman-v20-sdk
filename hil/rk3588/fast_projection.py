"""只给 HIL 点云发布使用，复用投影缓冲区，调用方必须在下一帧前完成序列化。"""

import ctypes as c
from pathlib import Path

import numpy as np
from rk_cameraman_sim_bridge.depth_projection import (
    BASE_FROM_OPTICAL,
    CAMERA_POSITION,
    DepthProjection,
)
from scipy.spatial.transform import Rotation

lib = c.CDLL(str(Path(__file__).with_name("project.so").resolve()))


def ptr(dtype):
    return np.ctypeslib.ndpointer(dtype=dtype, flags="C_CONTIGUOUS")


f, d = ptr(np.float32), ptr(np.float64)
lib.project.argtypes = [c.c_int] * 4 + [c.c_float, f, d, d, d, d, c.c_double, d, d, f, ptr(np.int32)]
lib.project.restype = None


lib.near_points.argtypes = [c.c_int, d, d]
lib.obstacles.argtypes = [c.c_int, d, d, d, f]


fit_floor = c.CDLL(str(Path(__file__).with_name("floor.so").resolve())).fit_floor
fit_floor.argtypes = [d, c.c_int, d, d, d]


def floor_plane(samples):
    if not len(samples):
        return np.zeros(3)
    samples = np.ascontiguousarray(samples, dtype=np.float64)
    if samples.ndim != 2 or samples.shape[1] != 3:
        raise ValueError("地面样本必须是 N×3 坐标")
    x_fit, y_fit, z_fit = samples.T
    if np.ptp(x_fit) < 0.55 or np.ptp(y_fit) < 0.45:
        return np.zeros(3)
    plane = np.empty(3)
    if fit_floor(samples, len(samples), np.empty(len(samples)), np.empty(len(samples)), plane):
        return plane
    design = np.column_stack((x_fit, y_fit, np.ones_like(x_fit)))
    plane = np.linalg.lstsq(design, z_fit, rcond=None)[0]
    for _ in range(2):
        residual = z_fit - design @ plane
        center = np.median(residual)
        limit = max(0.006, 3.0 * np.median(np.abs(residual - center)))
        keep = np.abs(residual - center) <= limit
        if keep.mean() < 0.60:
            return np.zeros(3)
        plane = np.linalg.lstsq(design[keep], z_fit[keep], rcond=None)[0]
    if np.linalg.norm(plane[:2]) > 0.12 or abs(plane[2]) > 0.12:
        return np.zeros(3)
    return plane


class Clouds(DepthProjection):
    def __init__(self, *args):
        super().__init__(*args)
        h, w, _ = self.rays.shape
        self.xyz = np.empty((h * w, 3))
        self.fit = np.empty(((h * w + 2) // 3, 3))
        self.ob = np.empty_like(self.xyz, dtype=np.float32)
        self.level = np.empty_like(self.xyz)
        self.clear = np.empty((h * w, 3), np.float32)
        self.counts = np.zeros(2, np.int32)
        self.mount = BASE_FROM_OPTICAL.as_matrix()
        self.offset = np.asarray(CAMERA_POSITION, dtype=np.float64)

    def clouds(self, image, base):
        if image.shape != self.rays.shape[:2]:
            raise ValueError("深度尺寸与射线表不一致")
        rotation = Rotation.from_quat(np.roll(base.quaternion_wxyz, -1))
        if self.refine_floor:
            roll, pitch, _ = rotation.as_euler("xyz")
            rotation = Rotation.from_euler("xyz", (roll, pitch, 0.0))
        lib.project(
            *image.shape,
            self.ray_rows,
            self.ray_cols,
            self.max_range,
            image,
            self.rays,
            self.mount,
            rotation.as_matrix(),
            self.offset,
            base.position_m[2],
            self.xyz,
            self.level,
            self.clear,
            self.counts,
        )
        n, k = self.counts
        m = lib.near_points(n, self.level, self.fit) if self.refine_floor else 0
        plane = floor_plane(self.fit[:m])
        count = lib.obstacles(n, self.level, self.xyz, plane, self.ob)
        return self.clear[:k], self.ob[:count]
