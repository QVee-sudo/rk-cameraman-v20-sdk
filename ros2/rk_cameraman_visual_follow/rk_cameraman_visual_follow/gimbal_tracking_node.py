"""用云台 RGB 和同帧编码器驱动两轴视觉伺服。"""
import argparse
import csv
import math
from pathlib import Path
import signal
from time import monotonic

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .perception import PersonTracker
from .servo import GimbalServo


JOINTS = ("gimbal_yaw_joint", "gimbal_pitch_joint")
NANOSECONDS = 1_000_000_000
MAX_FRAME_AGE_S = .30
MAX_FRAME_AGE_NS = round(MAX_FRAME_AGE_S*NANOSECONDS)
LOG_FIELDS = ("sim_s", "state", "track_id", "confidence", "processing_ms", "u_error", "v_error",
              "yaw_rad", "pitch_rad", "yaw_target_rad", "pitch_target_rad", "limited",
              "box_x1", "box_y1", "box_x2", "box_y2", "image_width", "image_height")


def stamp_ns(stamp):
    return stamp.sec*NANOSECONDS+stamp.nanosec


def remember(samples, key, value):
    samples[key] = value
    if len(samples) > 6:
        del samples[min(samples)]


def rgb_array(image):
    if (image.encoding != "rgb8" or image.width <= 0 or image.height <= 0
            or image.step < 3*image.width or len(image.data) != image.step*image.height):
        return None
    rows = np.frombuffer(image.data, dtype=np.uint8).reshape(image.height, image.step)
    return rows[:, :3*image.width].reshape(image.height, image.width, 3)


class VisualGimbalTracker(Node):
    def __init__(self, detector, servo, stream, observe_only=False, annotated=False):
        super().__init__("visual_gimbal_tracker")
        self.detector = detector
        self.servo = servo
        self.observe_only = observe_only
        self.stream = stream
        self.log = csv.writer(stream)
        self.log.writerow(LOG_FIELDS)
        self.image_frames = {}
        self.joint_frames = {}
        self.clock_ns = 0
        self.last_frame_ns = 0
        self.period_ns = NANOSECONDS//detector.frame_hz
        self.command = self.create_publisher(JointTrajectory, "/gimbal/command", 1)
        self.annotation = (self.create_publisher(Image, "/visual_follow/annotated", qos_profile_sensor_data)
                           if annotated else None)
        self.create_subscription(Clock, "/clock", self.receive_clock, qos_profile_sensor_data)
        self.create_subscription(Image, "/gimbal_rgb/image", self.receive_image, qos_profile_sensor_data)
        self.create_subscription(JointState, "/gimbal/joint_states", self.receive_joints, qos_profile_sensor_data)
        self.create_timer(.02, self.tick)

    def receive_clock(self, message):
        now = stamp_ns(message.clock)
        if now < self.clock_ns:
            self.image_frames.clear()
            self.joint_frames.clear()
            self.last_frame_ns = 0
            self.detector.reset()
            self.servo.reset()
        self.clock_ns = now

    def receive_image(self, message):
        key = stamp_ns(message.header.stamp)
        if 0 < key <= self.clock_ns+MAX_FRAME_AGE_NS:
            remember(self.image_frames, key, (message, monotonic()))

    def receive_joints(self, message):
        key = stamp_ns(message.header.stamp)
        if not 0 < key <= self.clock_ns+MAX_FRAME_AGE_NS or len(message.name) != len(message.position):
            return
        if all(message.name.count(name) == 1 for name in JOINTS):
            angles = tuple(message.position[message.name.index(name)] for name in JOINTS)
            if all(map(math.isfinite, angles)):
                remember(self.joint_frames, key, angles)

    def tick(self):
        common = self.image_frames.keys() & self.joint_frames.keys()
        key = max((stamp for stamp in common if stamp <= self.clock_ns), default=0)
        if key < self.last_frame_ns+max(1, self.period_ns-1):
            return
        image, received = self.image_frames[key]
        now = monotonic()
        if now-received >= MAX_FRAME_AGE_S or self.clock_ns-key > MAX_FRAME_AGE_NS:
            return
        rgb = rgb_array(image)
        if rgb is None:
            self.last_frame_ns = key
            self.get_logger().warning("云台图像格式不匹配，预期为 rgb8。")
            return
        self.last_frame_ns = key
        angles = self.joint_frames[key]
        target = self.detector.update(rgb)
        finished = monotonic()
        result = None
        if finished-received < MAX_FRAME_AGE_S:
            center = target.center if target else None
            result = self.servo.update(key/NANOSECONDS, center, (image.width, image.height), angles)
            if not self.observe_only:
                msg = JointTrajectory(joint_names=list(JOINTS))
                msg.header.stamp = image.header.stamp
                msg.points = [JointTrajectoryPoint(positions=list(result.target_rad))]
                self.command.publish(msg)
        error = result.error if result and result.error is not None else ("", "")
        axis_targets = result.target_rad if result else ("", "")
        self.log.writerow((key/NANOSECONDS, result.state if result else "STALE",
                           target.track_id if target else "", target.confidence if target else "",
                           (finished-now)*1000, *error, *angles, *axis_targets,
                           int(result.limited) if result else "", *(target.xyxy if target else ("",)*4),
                           image.width, image.height))
        self.stream.flush()
        if self.annotation is not None:
            self.publish_image(image, rgb, target)

    def publish_image(self, image, rgb, target):
        marked = rgb.copy()
        cv2 = self.detector.cv2
        center = (image.width//2, image.height//2)
        cv2.drawMarker(marked, center, (255, 221, 93), cv2.MARKER_CROSS, 15, 1)
        if target:
            left, top, right, bottom = map(round, target.xyxy)
            cv2.rectangle(marked, (left, top), (right, bottom), (75, 222, 149), 2)
            cv2.putText(marked, f"ID {target.track_id}  {target.confidence:.2f}", (left, max(14, top-5)),
                        cv2.FONT_HERSHEY_SIMPLEX, .45, (75, 222, 149), 1, cv2.LINE_AA)
        self.annotation.publish(Image(header=image.header, height=image.height, width=image.width,
                                      encoding="rgb8", step=3*image.width, data=marked.tobytes()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, required=True, help="现有九输出 YOLOv6n ONNX")
    parser.add_argument("--tracker-root", type=Path, required=True, help="已准备的 SparseTrack 目录")
    parser.add_argument("--log", type=Path, required=True, help="新建逐帧 CSV 路径")
    parser.add_argument("--observe-only", action="store_true", help="记录视觉结果，暂停发送云台指令")
    parser.add_argument("--annotated", action="store_true", help="发布叠加检测框与构图中心的 RGB")
    args = parser.parse_args(remove_ros_args()[1:])
    detector = PersonTracker(args.model.expanduser(), args.tracker_root.expanduser())
    stopping = False

    def stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    with args.log.open("x", newline="", encoding="utf-8") as stream:
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        try:
            node = VisualGimbalTracker(detector, GimbalServo(), stream, args.observe_only, args.annotated)
            try:
                while rclpy.ok() and not stopping:
                    rclpy.spin_once(node, timeout_sec=.10)
            except (KeyboardInterrupt, ExternalShutdownException):
                pass
            finally:
                node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    main()
