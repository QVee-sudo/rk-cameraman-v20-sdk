"""用云台 RGB 和同帧编码器驱动两轴视觉伺服。"""
import argparse
from contextlib import ExitStack
import csv
import math
from pathlib import Path
import signal
from time import monotonic

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .follow_intent import MAX_VISUAL_SPEED_M_S, bearing_from_box
from .perception import PersonTracker
from .servo import GimbalServo


JOINTS = ("gimbal_yaw_joint", "gimbal_pitch_joint")
NANOSECONDS = 1_000_000_000
MAX_FRAME_AGE_S = .30
MAX_FRAME_AGE_NS = round(MAX_FRAME_AGE_S*NANOSECONDS)
LOG_FIELDS = ("sim_s", "state", "track_id", "confidence", "processing_ms", "u_error", "v_error",
              "yaw_rad", "pitch_rad", "yaw_target_rad", "pitch_target_rad", "limited",
              "box_x1", "box_y1", "box_x2", "box_y2", "image_width", "image_height",
              "target_status", "base_bearing_rad")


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
    def __init__(self, detector, servo, stream, observe_only=False, annotated=False, reference_factory=None):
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
        self.reference = reference_factory(self) if reference_factory else None
        self.status = self.create_publisher(DiagnosticArray, "/visual_follow/status", 1) if self.reference else None
        self.create_timer(.02, self.tick)

    def receive_clock(self, message):
        now = stamp_ns(message.clock)
        if now < self.clock_ns:
            self.image_frames.clear()
            self.joint_frames.clear()
            self.last_frame_ns = 0
            self.detector.reset()
            self.servo.reset()
            if self.reference is not None:
                self.reference.reset()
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
        frame = self.reference.frame_at(image) if self.reference is not None else None
        if self.reference is not None and frame is None and now-received < .08:
            return
        rgb = rgb_array(image)
        if rgb is None:
            self.last_frame_ns = key
            self.get_logger().warning("云台图像格式不匹配，预期为 rgb8。")
            return
        if self.reference is not None and key-self.last_frame_ns > MAX_FRAME_AGE_NS:
            self.detector.target.interrupt()
        self.last_frame_ns = key
        angles = self.joint_frames[key]
        confirmed_id = self.detector.target.track_id if self.reference is not None else None
        if frame is not None:
            target = self.detector.update(rgb, frame=frame)
        elif self.reference is None:
            target = self.detector.update(rgb)
        else:
            # 缺少同帧相机姿态时，避免让未补偿的框混入关联坐标系。
            self.detector.target.interrupt()
            target = None
        finished = monotonic()
        result = None
        bearing = None
        if finished-received < MAX_FRAME_AGE_S:
            center = target.center if target else None
            if self.reference is None:
                result = self.servo.update(key/NANOSECONDS, center, (image.width, image.height), angles)
            else:
                if target is not None and frame is not None:
                    bearing = bearing_from_box(target.xyxy, frame.intrinsics, frame.base_from_optical)
                result = self.servo.update(key/NANOSECONDS, center, (image.width, image.height), angles,
                                           target_bearing_rad=bearing, search_allowed=bool(frame and frame.base_is_still))
            if not self.observe_only:
                msg = JointTrajectory(joint_names=list(JOINTS))
                msg.header.stamp = image.header.stamp
                msg.points = [JointTrajectoryPoint(positions=list(result.target_rad))]
                self.command.publish(msg)
        else:
            if self.reference is not None:
                # 过期推理不能成为换人的依据，即便它恰好凑齐连续确认帧。
                self.detector.target.track_id = confirmed_id
                self.detector.target.interrupt()
            target = None
        target_status = self.detector.target.status if result else "STALE"
        error = result.error if result and result.error is not None else ("", "")
        axis_targets = result.target_rad if result else ("", "")
        self.log.writerow((key/NANOSECONDS, result.state if result else "STALE",
                           target.track_id if target else "", target.confidence if target else "",
                           (finished-now)*1000, *error, *angles, *axis_targets,
                           int(result.limited) if result else "", *(target.xyxy if target else ("",)*4),
                           image.width, image.height, target_status, bearing))
        self.stream.flush()
        if self.reference is not None:
            self.reference.update(image, target, angles, frame, result is not None,
                                  bearing_rad=bearing, target_status=target_status)
            self.status.publish(DiagnosticArray(header=image.header, status=[DiagnosticStatus(
                level=DiagnosticStatus.OK if target is not None else DiagnosticStatus.WARN,
                name="v20/visual_follow", message=target_status, hardware_id="gimbal_rgb",
                values=[KeyValue(key="gimbal_state", value=result.state if result else "STALE"),
                        KeyValue(key="track_id", value=str(target.track_id) if target else "")],
            )]))
        if self.annotation is not None:
            self.publish_image(image, rgb, target)

    def publish_image(self, image, rgb, target):
        marked = rgb.copy()
        cv2 = self.detector.cv2
        center = tuple(round(size*fraction) for size, fraction in zip((image.width, image.height), self.servo.center))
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
    parser.add_argument("--follow-log", type=Path, help="启用 F2 并在此处新建视觉参考 CSV")
    parser.add_argument("--follow-speed", type=float, default=.50, help="视觉期望速度上限，最大 3.5 m/s")
    parser.add_argument("--target-height-fraction", type=float, default=.46, help="期望的人物框高度占比")
    parser.add_argument("--scale-metric", choices=("area", "height"), default="area", help="视觉控制尺度")
    parser.add_argument("--scale-rate-gain", type=float, default=0., help="视觉尺度变化率到前进速度的反馈增益")
    parser.add_argument("--navigation-speed", type=float, default=1.30, help="导航配置的速度上限，m/s")
    parser.add_argument("--stop-corridor-clearance", action="store_true", help="为前向停车区预留绕行净空")
    parser.add_argument("--single-person-reacquire", action="store_true", help="允许单人仿真确认唯一新 ID 后重锁")
    parser.add_argument("--loss-strategy", choices=("hold", "search"), default="hold", help="云台失锁策略")
    args = parser.parse_args(remove_ros_args()[1:])
    if args.follow_log and (args.observe_only or not .2 <= args.navigation_speed <= 3.
                            or not 0. < args.follow_speed <= MAX_VISUAL_SPEED_M_S
                            or not 0. < args.target_height_fraction < 1.
                            or not 0. <= args.scale_rate_gain < math.inf):
        parser.error("F2 需要启用云台、有效的画高占比、0 < follow-speed <= 3.5 m/s，导航上限为 0.2–3 m/s")
    detector = PersonTracker(args.model.expanduser(), args.tracker_root.expanduser(),
                             single_person_reacquire=args.single_person_reacquire,
                             confirm_recovered=bool(args.follow_log))
    stopping = False

    def stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    with ExitStack() as stack:
        stream = stack.enter_context(args.log.open("x", newline="", encoding="utf-8"))
        reference_factory = None
        servo = GimbalServo(center=(.5, .42), loss_strategy=args.loss_strategy) if args.follow_log else GimbalServo()
        if args.follow_log:
            from rk_cameraman_nav2.velocity_safety import GUIDED_STOP_HALF_WIDTH_M

            from .follow_intent import FollowIntentSettings
            from .follow_ros import VisualReference
            from .reference_path import ReferencePathSettings

            follow_log = stack.enter_context(args.follow_log.open("x", newline="", encoding="utf-8"))
            settings = FollowIntentSettings(max_speed_m_s=args.follow_speed,
                                            target_height_fraction=args.target_height_fraction,
                                            scale_rate_gain_m=args.scale_rate_gain, scale_metric=args.scale_metric)
            path_settings = ReferencePathSettings(max_curvature_rad_m=.35/args.navigation_speed)
            clearance = GUIDED_STOP_HALF_WIDTH_M+.12 if args.stop_corridor_clearance else .34

            def reference_factory(node):
                return VisualReference(node, settings, path_settings, follow_log,
                                       navigation_speed_m_s=args.navigation_speed, guide_clearance=clearance)

        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        try:
            node = VisualGimbalTracker(detector, servo, stream, args.observe_only, args.annotated, reference_factory)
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
