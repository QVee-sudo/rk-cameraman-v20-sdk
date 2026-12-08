"""将同拍视觉意图发布为 Nav2 几何路径与速度上限。"""
import csv
from dataclasses import replace
import math
from typing import NamedTuple

from geometry_msgs.msg import PoseStamped
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry, Path
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from .follow_intent import FollowIntentController, FollowMode
from .reference_path import build_reference_path


class ReferenceFrame(NamedTuple):
    pose: tuple[float, float, float]
    intrinsics: tuple[float, float, float, float]
    base_from_optical: object
    base_is_still: bool = False


def publish_reference(path_pub, limit_pub, stamp, poses, cap):
    header = Header(stamp=stamp, frame_id="odom")
    path = Path(header=header)
    if poses and math.isfinite(cap) and cap > 0.:
        for x, y, yaw in poses:
            pose = PoseStamped(header=header)
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
            path.poses.append(pose)
        # Humble 将 SpeedLimit=0 解释为解除限速。停跟通过空路径撤销。
        limit_pub.publish(SpeedLimit(header=header, percentage=False, speed_limit=cap))
    path_pub.publish(path)


class VisualReference:
    def __init__(self, node, settings, path_settings, stream, *, navigation_speed_m_s):
        self.controller = FollowIntentController(settings)
        self.path_settings = path_settings
        self.navigation_speed_m_s = navigation_speed_m_s
        self.buffer = Buffer(cache_time=Duration(seconds=1.))
        self.listener = TransformListener(self.buffer, node)
        self.intrinsics = {}
        self.poses = {}
        self.path_pub = node.create_publisher(Path, "/avoidance/reference_path", 1)
        self.limit_pub = node.create_publisher(SpeedLimit, "/avoidance/reference_speed_limit", 1)
        node.create_subscription(CameraInfo, "/gimbal_rgb/camera_info", self.receive_info, qos_profile_sensor_data)
        node.create_subscription(Odometry, "/odom", self.receive_odom, qos_profile_sensor_data)
        self.stream = stream
        self.log = csv.writer(stream)
        self.log.writerow(("sim_s", "state", "reason", "track_id", "box_height_fraction", "filtered_height_fraction",
                           "bearing_rad", "gimbal_yaw_rad", "gimbal_pitch_rad", "desired_speed_m_s",
                           "desired_yaw_rate_rad_s", "published_speed_limit_m_s", "path_points",
                           "area_scale", "filtered_area_scale", "control_height_fraction",
                           "base_bearing_rad", "target_status"))

    @staticmethod
    def remember(buffer, time, value, size):
        buffer[time] = value
        if len(buffer) > size:
            del buffer[min(buffer)]

    def reset(self):
        self.controller.reset()
        self.intrinsics.clear()
        self.poses.clear()
        self.buffer.clear()

    def receive_info(self, msg):
        intrinsics = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])
        if all(map(math.isfinite, intrinsics)) and min(intrinsics[:2]) > 0.:
            self.remember(self.intrinsics, Time.from_msg(msg.header.stamp).nanoseconds,
                          (msg.header.frame_id, msg.width, msg.height, intrinsics), 8)

    def receive_odom(self, msg):
        if msg.header.frame_id != "odom" or msg.child_frame_id != "base_footprint":
            return
        pos, q, velocity = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
        vx, vy, wz = velocity.linear.x, velocity.linear.y, velocity.angular.z
        if all(map(math.isfinite, (pos.x, pos.y, q.x, q.y, q.z, q.w, vx, vy, wz))):
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            still = math.hypot(vx, vy) <= .08 and abs(wz) <= .10
            self.remember(self.poses, Time.from_msg(msg.header.stamp).nanoseconds, ((pos.x, pos.y, yaw), still), 96)

    def frame_at(self, image):
        time = Time.from_msg(image.header.stamp)
        info = self.intrinsics.get(time.nanoseconds)
        estimate = self.poses.get(time.nanoseconds)
        if estimate is None or info is None or info[:3] != (image.header.frame_id, image.width, image.height):
            return None
        try:
            transform = self.buffer.lookup_transform("base_footprint", image.header.frame_id, time)
            q = transform.transform.rotation
            # 光学射线只取姿态变换。相机平移与尺度都不参与人物位置推算。
            base_from_optical = Rotation.from_quat((q.x, q.y, q.z, q.w)).as_matrix()
        except (TransformException, ValueError):
            return None
        pose, still = estimate
        return ReferenceFrame(pose, info[3], base_from_optical, still)

    def update(self, image, target, angles, frame, frame_fresh, *, bearing_rad=None, target_status=""):
        stamp = image.header.stamp
        time_s = stamp.sec+stamp.nanosec/1e9
        if frame_fresh and frame is not None:
            intent = self.controller.update(time_s, target.xyxy if target else None, (image.width, image.height),
                                            bearing_rad, gimbal_yaw_rad=angles[0])
            nav_intent = intent
            if intent.speed_m_s > self.navigation_speed_m_s:
                # 高于导航上限的视觉期望用于分析追速。按可执行速度规划，保留参考曲率。
                ratio = self.navigation_speed_m_s/intent.speed_m_s
                nav_intent = replace(intent, speed_m_s=self.navigation_speed_m_s,
                                     yaw_rate_rad_s=ratio*intent.yaw_rate_rad_s)
            path = build_reference_path(frame.pose, nav_intent, self.path_settings)
            # 向下量化到 cm/s，防止满速时微小视线变化反复让上一拍 DWB 指令越限。
            speed_cap = math.floor(nav_intent.speed_m_s*100.+1e-9)/100. if path else 0.
            # 原地对正没有线速度。导航凭静止路径限制采样，正限速保留偏航权限。
            if path and intent.mode == FollowMode.TURN_ONLY:
                speed_cap = self.navigation_speed_m_s
            if speed_cap == 0.:
                path = ()
            metrics = (intent.mode.value, intent.reason, target.track_id if target else "",
                       intent.height_fraction, intent.filtered_height_fraction, intent.bearing_rad, *angles,
                       intent.speed_m_s, intent.yaw_rate_rad_s)
            scales = (intent.area_scale, intent.filtered_area_scale, intent.control_height_fraction)
        else:
            self.controller.reset()
            path, speed_cap = (), 0.
            metrics = ("STOP", "SYNC_UNAVAILABLE" if frame_fresh else "IMAGE_STALE", "", "", "", "", *angles, 0., 0.)
            scales = (None, None, None)
        publish_reference(self.path_pub, self.limit_pub, stamp, path, speed_cap)
        self.log.writerow((time_s, *metrics, speed_cap, len(path), *scales, bearing_rad, target_status))
        self.stream.flush()
