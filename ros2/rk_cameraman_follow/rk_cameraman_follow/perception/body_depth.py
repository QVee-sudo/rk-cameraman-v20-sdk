"""Optional body camera input. Never assume registration with the gimbal RGB."""
from dataclasses import dataclass
import math
import numpy as np


@dataclass(frozen=True)
class DepthFrame:
    stamp_ns: int
    frame_id: str
    image: object
    k: tuple
    odom_from_optical: tuple

    def meters(self):
        """Read-only optical Z, respecting ROS row pitch and byte order."""
        image = self.image
        pixels = np.ndarray((image.height, image.width), dtype=">f4" if image.is_bigendian else "<f4",
                            buffer=memoryview(image.data).toreadonly(), strides=(image.step, 4))
        return pixels


class DepthBuffer:
    """Exact depth/calibration pair, at or before the RGB time, at most one 10 Hz period old."""
    def __init__(self):
        self.clear()

    def clear(self):
        self.pairs = {}

    def put(self, kind, msg):
        stamp = msg.header.stamp
        tick = stamp.sec * 1_000_000_000 + stamp.nanosec
        if tick <= 0 or not msg.header.frame_id:
            return
        self.pairs.setdefault(tick, {})[kind] = msg
        while len(self.pairs) > 6:
            del self.pairs[min(self.pairs)]

    def sample(self, rgb_ns, after_ns, lookup):
        tick = max((t for t, pair in self.pairs.items()
                    if after_ns < t <= rgb_ns and "image" in pair and "info" in pair), default=0)
        if not tick or rgb_ns - tick > 100_000_000:
            return None, "no_recent_pair"
        pair = self.pairs[tick]
        image, info = pair["image"], pair["info"]
        k = tuple(info.k)
        if (image.header.frame_id != info.header.frame_id
                or (image.width, image.height) != (info.width, info.height)
                or image.encoding != "32FC1" or min(image.width, image.height) <= 0
                or image.step < 4 * image.width or len(image.data) != image.step * image.height
                or len(k) != 9 or not all(map(math.isfinite, k)) or min(k[0], k[4]) <= 0):
            return None, "invalid_depth_or_calibration"
        pose = lookup(image.header)
        if pose is None or len(pose) != 16 or not all(map(math.isfinite, pose)):
            return None, "missing_depth_tf"
        return DepthFrame(tick, image.header.frame_id, image, k, tuple(pose)), "available"


class BodyDepthInput:
    def __init__(self, node):
        from sensor_msgs.msg import CameraInfo, Image
        from rclpy.qos import qos_profile_sensor_data
        from tf2_ros import Buffer, TransformListener

        self.cache = DepthBuffer()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node)
        for name, kind, cls in (("image_raw", "image", Image), ("camera_info", "info", CameraInfo)):
            node.create_subscription(cls, "camera/depth/" + name,
                                     lambda m, key=kind: self.cache.put(key, m),
                                     qos_profile_sensor_data)

    def pose(self, header):
        from rclpy.time import Time
        from tf2_ros import TransformException
        from scipy.spatial.transform import Rotation

        try:
            t = self.tf.lookup_transform("odom", header.frame_id, Time.from_msg(header.stamp)).transform
            q, p = t.rotation, t.translation
            matrix = np.eye(4)
            matrix[:3, :3] = Rotation.from_quat((q.x, q.y, q.z, q.w)).as_matrix()
            matrix[:3, 3] = (p.x, p.y, p.z)
            return matrix.reshape(-1).tolist()
        except (TransformException, ValueError):
            return None
