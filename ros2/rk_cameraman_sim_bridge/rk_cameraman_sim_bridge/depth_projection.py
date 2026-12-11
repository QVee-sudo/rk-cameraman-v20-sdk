"""仿真和 ARM64 硬件在环共用的深度投影与 ROS 消息。"""

import numpy as np
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Quaternion, Transform, TransformStamped, Vector3
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2, PointField

from .ground_returns import heights_above_floor

DEPTH_FRAME = "base_depth_optical"
DEPTH_HZ = 10
WIDTH, HEIGHT = 160, 120
# 实机双目左侧校正投影 P1，标定分辨率为 1280×1080。
_P1_SIZE = (1280, 1080)
_P1_FOCAL = (535.5570658103352, 535.5570658103352)
_P1_CENTER = (648.0674896240234, 522.5430755615234)
CAMERA_POSITION = (.140, 0., -.02742)
# 相机光学坐标轴在机器人坐标系中依次指向右、下、前。相机向下倾斜以观察地面。
BASE_FROM_OPTICAL = Rotation.from_euler("y", 18., degrees=True) * Rotation.from_matrix(
    [[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]]
)
XYZ_FIELDS = [
    PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1)
    for i, name in enumerate(("x", "y", "z"))
]


def depth_intrinsics(width=WIDTH, height=HEIGHT):
    """全幅缩放校正深度图，保留原有成像角度和像素中心约定。"""
    sx, sy = width/_P1_SIZE[0], height/_P1_SIZE[1]
    fx, fy = _P1_FOCAL
    cx, cy = _P1_CENTER
    return np.array([[fx*sx, 0., (cx+.5)*sx-.5],
                     [0., fy*sy, (cy+.5)*sy-.5],
                     [0., 0., 1.]])


def stamp(time_s):
    nanoseconds = round(time_s * 1e9)
    seconds, nanoseconds = divmod(nanoseconds, 10**9)
    return Time(sec=seconds, nanosec=nanoseconds)


def transform(header, child, position, rotation):
    x, y, z, w = rotation.as_quat().tolist()
    px, py, pz = map(float, position)
    return TransformStamped(
        header=header, child_frame_id=child,
        transform=Transform(translation=Vector3(x=px, y=py, z=pz),
                            rotation=Quaternion(x=x, y=y, z=z, w=w)),
    )


def point_cloud(header, points):
    data = np.ascontiguousarray(points, dtype="<f4")
    return PointCloud2(header=header, height=1, width=len(data), fields=XYZ_FIELDS,
                       is_bigendian=False, point_step=12, row_step=12*len(data),
                       is_dense=True, data=data.tobytes())


class DepthProjection:
    def __init__(self, max_range, pace, speed=0., width=WIDTH, height=HEIGHT):
        self.max_range = max_range
        self.refine_floor = pace == "guided"
        high_speed = self.refine_floor and speed > 1.45
        self.ray_rows, self.ray_cols = (3, 1) if high_speed else ((2, 2) if self.refine_floor else (3, 3))
        self.intrinsics = depth_intrinsics(width, height)
        fx, _, cx, _, fy, cy, *_ = self.intrinsics.ravel()
        u, v = np.meshgrid(np.arange(width), np.arange(height))
        self.rays = np.stack(((u-cx)/fx, (v-cy)/fy, np.ones_like(u)), axis=-1)

    def project(self, depth, observation):
        valid = np.isfinite(depth) & (depth >= .06) & (depth <= self.max_range)
        # 用有回波的射线清除沿途的占用，保留无回波像素对应的未知空间。
        # 仅对用于清除的射线降采样，保留全部障碍点供安全监督器检查。
        points = (self.rays * depth[..., None])
        base = observation.base_in_odom
        orientation = Rotation.from_quat(np.roll(base.quaternion_wxyz, -1))
        samples = points[valid]
        if self.refine_floor:
            roll, pitch, _ = orientation.as_euler("xyz")
            orientation = Rotation.from_euler("xyz", (roll, pitch, 0.))
        aligned = orientation.apply(BASE_FROM_OPTICAL.apply(samples) + CAMERA_POSITION)
        aligned[:, 2] += base.position_m[2]
        heights = heights_above_floor(aligned) if self.refine_floor else aligned[:, 2]
        obstacles = samples[(heights > .025) & (heights < .65)]
        clearing = points[::self.ray_rows, ::self.ray_cols][valid[::self.ray_rows, ::self.ray_cols]]
        if valid.mean() < .05:
            clearing = clearing[:0]
        return np.where(valid, depth, np.nan), clearing, obstacles
