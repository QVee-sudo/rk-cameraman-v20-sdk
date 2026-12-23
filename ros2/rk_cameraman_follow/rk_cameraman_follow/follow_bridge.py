"""按曝光时间组合视觉观测，将有效参考交给导航，并按估计里程计确认停稳。"""

import argparse
import csv
import json
import os
import signal
from pathlib import Path
from time import monotonic_ns

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path as RosPath
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from rk_cameraman_follow_interfaces.msg import (
    CaptureSample,
    ExecutionFeedback,
    MotionReference,
    StateSample,
)
from rosgraph_msgs.msg import Clock
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .configuration import config_id, load_profile
from .vision_flow import Flow
from .reference_policy import ReferenceAuthority, StopObserver, ns
from .wire import context_msg, nanos, path_msg, reference_dict


class FollowBridge(Node):
    def __init__(self, args, log):
        super().__init__("follow_bridge")
        self.cfg = load_profile(args.config)
        context = json.loads(args.context.read_text())
        if context["config"] != config_id(self.cfg):
            raise ValueError("参考协议参数与上下文不一致")
        self.run_context = context_msg(context)
        self.flow = Flow("BRIDGE", context["session"])
        self.cfg["visual_lockstep"] = self.flow.lockstep
        self.authority = ReferenceAuthority(context, self.cfg)
        self.stop_observer = StopObserver(self.cfg)
        self.clock = self.clock_wall = self.last_frame = self.sequence = 0
        self.latest_odom = None
        self.odom_valid = False
        self.recovery_phase = "drive"
        self.recovery_stamp = self.recovery_epoch = 0
        self.terminal = False
        self.forwarded = None
        self.samples = {key: {} for key in ("rgb", "info", "joints", "odom")}
        self.log = csv.writer(log)
        self.log.writerow(("sim_s", "event", "request_id", "source_s", "cap_m_s", "reason"))
        self.stream = log
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.capture = self.create_publisher(CaptureSample, "follow/capture", 2)
        self.state = self.create_publisher(StateSample, "follow/state", 32)
        self.feedback = self.create_publisher(ExecutionFeedback, "follow/execution_feedback", 16)
        self.path = self.create_publisher(RosPath, "navigation/reference_path", 1)
        self.limit = self.create_publisher(SpeedLimit, "navigation/reference_speed_limit", 1)
        self.gimbal = self.create_publisher(JointTrajectory, "gimbal/command", 1)
        self.create_subscription(MotionReference, "follow/reference", self.receive, 8)
        self.create_subscription(Clock, "/clock", self.on_clock, 10 if self.flow.lockstep else qos_profile_sensor_data)
        self.create_subscription(Bool, "navigation/odometry_valid", self.on_odom_valid, 1)
        self.create_subscription(DiagnosticArray, "simulation/recovery_state", self.on_recovery, 10)
        for kind, msg, topic in (
            ("rgb", Image, "gimbal/camera/image_raw"),
            ("info", CameraInfo, "gimbal/camera/camera_info"),
            ("joints", JointState, "gimbal/joint_states"),
            ("odom", Odometry, "odom"),
        ):
            self.create_subscription(
                msg, topic, lambda message, key=kind: self.cache(key, message),
                12 if self.flow.fixed else qos_profile_sensor_data
            )
        self.create_timer(0.01, self.tick)

    def on_odom_valid(self, msg):
        self.odom_valid = msg.data
        self.flow.write("valid", self.clock, self.clock, value=msg.data)

    def on_recovery(self, message):
        timestamp = nanos(message.header.stamp)
        if timestamp <= self.recovery_stamp:
            return
        phase = next((item.message for item in message.status if item.name == "recovery"), None)
        if phase not in ("drive", "balance", "settle", "rise", "capture", "neutral", "paused"):
            return
        was_driving = self.recovery_phase == "drive"
        self.recovery_stamp, self.recovery_phase = timestamp, phase
        if was_driving == (phase == "drive"):
            return
        self.recovery_epoch = timestamp
        for cache in self.samples.values():
            cache.clear()
        self.latest_odom = None
        if self.forwarded is not None:
            self.withdraw(self.forwarded, "FALL_RECOVERY")

    def on_clock(self, msg):
        value = nanos(msg.clock)
        if value < self.clock:
            self.terminal = True
        self.clock, self.clock_wall = value, monotonic_ns()
        self.flow.write("clock", value, value)

    def cache(self, key, msg):
        timestamp = nanos(msg.header.stamp)
        if self.recovery_phase != "drive" or timestamp <= self.recovery_epoch:
            self.flow.write("blocked", timestamp, self.clock, channel=key)
            return
        arrival = monotonic_ns()
        self.flow.write(key, timestamp, self.clock, arrival=arrival)
        if key == "odom":
            self.latest_odom = (msg, arrival)
        samples = self.samples[key]
        samples[timestamp] = msg, arrival
        while len(samples) > 12:
            del samples[min(samples)]

    def record(self, event, ref, reason):
        self.log.writerow(
            (self.clock / 1e9, event, ref["id"], ref["source_sim"] / 1e9, ref["speed_limit"], reason)
        )
        self.stream.flush()

    def receive(self, msg):
        try:
            ref = reference_dict(msg)
        except ValueError:
            return
        if (
            self.terminal
            or self.clock <= 0
            or self.recovery_phase != "drive"
            or ref["source_sim"] <= self.recovery_epoch
        ):
            return
        result = self.authority.receive(ref, self.clock, monotonic_ns())
        self.record(result, ref, ref["reason"])
        if result == "ACCEPTED":
            self.limit.publish(
                SpeedLimit(header=msg.header, percentage=False, speed_limit=ref["speed_limit"])
            )
            self.path.publish(msg.path)
            if ref["has_gimbal"]:
                target = JointTrajectory(
                    header=msg.header, joint_names=["gimbal_yaw_joint", "gimbal_pitch_joint"]
                )
                target.points = [JointTrajectoryPoint(positions=ref["gimbal"])]
                self.gimbal.publish(target)
            self.forwarded = ref
            self.stop_observer = StopObserver(self.cfg)
            self.record("PUBLISHED", ref, ref["reason"])
        elif result in ("STOP", "REVOKED"):
            self.terminal = result == "STOP"
            self.withdraw(ref, result)

    def withdraw(self, ref, reason):
        self.path.publish(path_msg([], self.clock))
        self.forwarded = None
        self.stop_observer = StopObserver(self.cfg)
        self.record("WITHDRAWN", ref, reason)

    def send_capture(self, wall):
        common = set.intersection(*(set(samples) for samples in self.samples.values()))
        tick = max((t for t in common if self.last_frame < t <= self.clock), default=0)
        if not tick:
            return
        if self.clock - tick > ns(self.cfg["observation_sim_ms"]) or not self.odom_valid:
            self.flow.write("sim_expired" if self.odom_valid else "odom_invalid", tick, self.clock)
            return
        rgb, arrival = self.samples["rgb"][tick]
        if not self.flow.lockstep and wall - arrival > ns(self.cfg["observation_wall_ms"]):
            self.flow.write("wall_expired", tick, self.clock, age_ns=wall-arrival)
            return
        info = self.samples["info"][tick][0]
        joints = self.samples["joints"][tick][0]
        odom = self.samples["odom"][tick][0]
        try:
            pose = self.buffer.lookup_transform(
                "odom", rgb.header.frame_id, Time.from_msg(rgb.header.stamp)
            )
        except TransformException as exc:
            self.flow.write("tf_error", tick, self.clock, error=str(exc)[:400])
            return
        self.last_frame = tick
        q, xyz = pose.transform.rotation, pose.transform.translation
        transform = np.eye(4)
        transform[:3, :3] = Rotation.from_quat((q.x, q.y, q.z, q.w)).as_matrix()
        transform[:3, 3] = (xyz.x, xyz.y, xyz.z)
        self.sequence += 1
        sample = StateSample(
            header=odom.header,
            context=self.run_context,
            sequence=self.sequence,
            steady_ns=wall,
            valid=True,
            odometry=odom,
            joints=joints,
            odom_from_optical=transform.reshape(-1).tolist(),
        )
        self.state.publish(sample)
        self.capture.publish(
            CaptureSample(
                header=rgb.header,
                context=self.run_context,
                capture_id=self.sequence,
                captured_steady_ns=arrival,
                rgb=rgb,
                camera_info=info,
                state=sample,
            )
        )
        self.flow.write("capture", tick, self.clock, capture_id=self.sequence, arrival=arrival)

    def publish_stop_feedback(self, wall):
        ref = self.authority.last
        if ref is None or self.latest_odom is None:
            return
        msg, received = self.latest_odom
        tick = nanos(msg.header.stamp)
        velocity = msg.twist.twist
        state = dict(
            seq=tick,
            sim=tick,
            wall=received,
            valid=self.odom_valid,
            v=velocity.linear.x,
            lateral=velocity.linear.y,
            yaw=velocity.angular.z,
        )
        if self.stop_observer.confirmed:
            return
        if self.stop_observer.update(state, self.clock, wall):
            self.record("STOPPED", ref, "ESTIMATED_ODOMETRY")
            self.feedback.publish(
                ExecutionFeedback(
                    header=msg.header,
                    context=self.run_context,
                    issuer="follow_bridge",
                    steady_ns=wall,
                    request_id=ref["id"],
                    request_sequence=ref["sequence"],
                    status="STOPPED",
                    reason="REFERENCE_WITHDRAWN",
                    state_valid=True,
                    forward_m_s=state["v"],
                    lateral_m_s=state["lateral"],
                    yaw_rate_rad_s=state["yaw"],
                    qualification="estimated-odometry-no-applied-command-feedback",
                )
            )

    def tick(self):
        wall = monotonic_ns()
        # Independent liveness guard, longer than the simulator's 8 s hard abort.
        clock_watchdog = 10_000_000_000 if self.flow.lockstep else ns(self.cfg["clock_timeout_ms"])
        clock_fresh = self.clock and wall - self.clock_wall <= clock_watchdog
        if self.forwarded is not None and (
            self.terminal or not clock_fresh or self.authority.current(self.clock, wall) is None
        ):
            self.withdraw(self.forwarded, "REFERENCE_EXPIRED_OR_CLOCK_FAULT")
        if self.forwarded is None:
            self.publish_stop_feedback(wall)
        if self.recovery_phase != "drive":
            return
        if clock_fresh and not self.terminal:
            self.send_capture(wall)
        elif self.clock:
            self.flow.write("terminal" if self.terminal else "clock_expired",
                            self.clock, self.clock, age_ns=wall-self.clock_wall)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--context", type=Path, required=True)
    parser.add_argument("--log", type=Path, required=True)
    parser.add_argument("--ready-file", type=Path, help="全部 ROS 接口初始化完成后通知启动方")
    args = parser.parse_args(remove_ros_args()[1:])
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stopping = False

    def stop(_sig, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    with args.log.open("x") as log:
        node = FollowBridge(args, log)
        try:
            if args.ready_file:
                args.ready_file.touch(exist_ok=False)
            if os.getenv("RK_CAMERAMAN_HIL") == "1":
                from hil_executor import spin_hil

                spin_hil(node, lambda: stopping)
            else:
                while rclpy.ok() and not stopping:
                    rclpy.spin_once(node, timeout_sec=0.02)
        finally:
            node.flow.close()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
