"""Depth projection and ROS messages shared by simulation and ARM64 HIL."""

import math

import numpy as np
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Quaternion, Transform, TransformStamped, Vector3
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2, PointField

from .ground_returns import heights_above_floor

DEPTH_FRAME = "base_depth_optical"
DEPTH_HZ = 15
WIDTH, HEIGHT = 160, 120
FOV_Y_DEG = 65.0
CAMERA_POSITION = (.140, 0., -.02742)
# In robot axes the optical axes point right, down and forward. Tilt down to observe the floor.
BASE_FROM_OPTICAL = Rotation.from_euler("y", 18., degrees=True) * Rotation.from_matrix(
    [[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]]
)
XYZ_FIELDS = [
    PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1)
    for i, name in enumerate(("x", "y", "z"))
]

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
        self.focal = height / (2 * math.tan(math.radians(FOV_Y_DEG)/2))
        self.cx, self.cy = (width - 1)/2, (height - 1)/2
        u, v = np.meshgrid(np.arange(width), np.arange(height))
        self.rays = np.stack(((u-self.cx)/self.focal, (v-self.cy)/self.focal, np.ones_like(u)), axis=-1)

    def project(self, depth, observation):
        valid = np.isfinite(depth) & (depth >= .06) & (depth <= self.max_range)
        # Actual hit endpoints provide ray clearing. Preserve no-return pixels as unobserved.
        # Decimation applies to free rays only so a sparse obstacle stays visible to the supervisor.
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
