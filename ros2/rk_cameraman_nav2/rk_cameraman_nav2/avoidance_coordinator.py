"""ROS path adapter and independent final command supervisor."""

import argparse
from collections import deque
import csv
import math
import numpy as np
from pathlib import Path
import signal
from time import monotonic

from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from dwb_msgs.msg import LocalPlanEvaluation
from geometry_msgs.msg import PoseStamped, Quaternion, Twist
from nav2_msgs.action import FollowPath
from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from rclpy.time import Time
from rosgraph_msgs.msg import Clock as ClockMessage
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Header
from tf2_ros import Buffer, TransformListener

from .local_path_guide import Grid, local_guide
from .velocity_safety import (GUIDED_STOP_HALF_WIDTH_M, InputTimeouts, PACE_LIMITS, State, Timed,
                    command_limits, filter_velocity, supported_velocity)


def ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def velocity_pair(msg):
    return tuple(0. if abs(value) < 1e-8 else value for value in (msg.linear.x, msg.angular.z))


def path_geometry(path):
    if path.header.frame_id != "odom" or len(path.poses) < 2:
        return ()
    poses = []
    for item in path.poses:
        p, q = item.pose.position, item.pose.orientation
        values = p.x, p.y, p.z, q.x, q.y, q.z, q.w
        if (item.header.frame_id != "odom" or not all(map(math.isfinite, values))
                or abs(p.z) > .01 or abs(q.x) > .001 or abs(q.y) > .001
                or abs(q.z*q.z + q.w*q.w - 1.) > .001):
            return ()
        poses.append(values)
    return tuple(poses)


def changed_in_front(previous, new, current):
    before = np.asarray(previous)[:, :2]
    after = np.asarray(new)[:, :2]
    if np.linalg.norm(after[-1]-before[-1]) >= .32:
        return True
    near = after[np.linalg.norm(after-current, axis=1) <= 4.]
    if not len(near):
        return False
    distances = np.linalg.norm(near[:, None, :]-before[None, :, :], axis=2)
    return bool(np.max(np.min(distances, axis=1)) >= .28)


class AvoidanceCoordinator(Node):
    def __init__(self, args, log):
        super().__init__("avoidance_coordinator")
        self.timeout = InputTimeouts()
        self.velocity_limits = command_limits(args.pace, getattr(args, "nav_speed", None))
        self.guided = args.pace == "guided"
        # Interactive paths can change beside the box. Leave room for the full
        # forward stop corridor, not just the footprint used by DWB.
        self.guide_clearance = GUIDED_STOP_HALF_WIDTH_M + .12 if args.stop_corridor_clearance else .34
        self.fixed_segments = 134 if args.pace != "smoke" else 25
        self.clock = ClockMessage()
        self.clock_rewound = False
        self.wall_start = monotonic()
        self.log = csv.writer(log)
        self.log.writerow(("sim_s", "wall_s", "state", "reason", "v_raw", "w_raw",
                           "v_filtered", "w_filtered", "v_final", "w_final",
                           "depth_stamp_s", "reference_stamp_s", "candidates", "gate_ms", "guidance",
                           "depth_wall_age_s", "obstacle_wall_age_s", "obstacle_stamp_s"))
        self.log_file = log
        self.depth = Timed()
        self.obstacles = Timed()
        self.odom = Timed()
        self.odom_valid = Timed()
        self.reference = Timed()
        self.filtered = Timed()
        self.raw = Timed()
        self.depth_stamp = self.obstacles_stamp = self.odom_stamp = self.reference_stamp = 0
        self.raw_velocity = self.filtered_velocity = (0., 0.)
        self.depth_frame = self.obstacles_frame = ""
        self.depth_pairs = deque(maxlen=4)
        self.last_status = None
        self.path = None
        self.geometry = self.submitted_geometry = ()
        self.guide_path = self.map = self.pose_xy = None
        self.guide_status = "REFERENCE_CLEAR"
        self.guide_at = self.map_at = self.submitted_at = -math.inf
        self.guide_mode = None
        self.detour_side = 0.
        self.goal = self.pending = None
        self.goal_active = self.goal_reached = self.goal_aborted = False
        self.goal_serial = 0
        self.selected = None
        self.evaluation = None
        self.nav = ActionClient(self, FollowPath, "/follow_path")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, qos=8) if self.guided else (
            TransformListener(self.tf_buffer, self))
        self.velocity_pub = self.create_publisher(Twist, "/cmd_vel", 1)
        self.diagnostic_pub = self.create_publisher(DiagnosticArray, "/avoidance/status", 5)
        self.trajectory_pub = self.create_publisher(RosPath, "/avoidance/selected_trajectory", 5)
        self.create_subscription(ClockMessage, "/clock", self.receive_clock, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self.receive_odom, qos_profile_sensor_data)
        self.create_subscription(Bool, "/avoidance/odometry_valid", self.receive_odom_valid, 1)
        self.create_subscription(PointCloud2, "/avoidance/depth/returns", self.receive_depth, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, "/avoidance/depth/obstacles", self.receive_obstacles,
                                 qos_profile_sensor_data)
        self.create_subscription(RosPath, "/avoidance/reference_path", self.receive_path, 1)
        self.create_subscription(Twist, "/avoidance/cmd_vel_raw", self.receive_raw, 1)
        self.create_subscription(Twist, "/avoidance/cmd_vel_filtered", self.receive_filtered, 1)
        self.create_subscription(RosPath, "/local_plan", self.receive_selected, 1)
        self.create_subscription(LocalPlanEvaluation, "/evaluation", self.receive_evaluation, 2)
        if self.guided:
            self.guidance_pub = self.create_publisher(RosPath, "/avoidance/guided_path", 1)
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(OccupancyGrid, "/local_costmap/costmap", self.receive_map, qos)
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1/20, self.tick, clock=self.steady_clock)
        if args.reference == "fixed":
            self.reference_pub = self.create_publisher(RosPath, "/avoidance/reference_path", 1)
            self.create_timer(1/5, self.publish_fixed, clock=self.steady_clock)

    def receive_clock(self, message):
        self.clock_rewound |= ns(message.clock) < ns(self.clock.clock)
        self.clock = message

    def is_fresh_stamp(self, value, duration):
        age = (ns(self.clock.clock) - value) / 1e9
        return value > 0 and -.05 <= age <= duration

    def receive_odom(self, msg):
        tick = ns(msg.header.stamp)
        if tick > self.odom_stamp:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            self.odom = Timed(monotonic(), msg.header.frame_id == "odom"
                              and msg.child_frame_id == "base_footprint"
                              and all(map(math.isfinite, (p.x, p.y, q.z, q.w, msg.twist.twist.linear.x,
                                                         msg.twist.twist.angular.z))))
            self.odom_stamp = tick
            if self.odom.valid:
                self.pose_xy = (p.x, p.y)

    def receive_map(self, msg):
        if msg.header.frame_id == "odom" and msg.info.resolution > 0.:
            point = msg.info.origin.position
            cells = np.asarray(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
            self.map = Grid(cells, (point.x, point.y), msg.info.resolution)
            self.map_at = monotonic()

    def receive_odom_valid(self, msg):
        self.odom_valid = Timed(monotonic(), msg.data)

    def receive_depth(self, msg):
        tick = ns(msg.header.stamp)
        if tick > self.depth_stamp:
            self.depth = Timed(monotonic(), msg.width > 0 and bool(msg.header.frame_id))
            self.depth_stamp, self.depth_frame = tick, msg.header.frame_id
            self.record_depth_pair()

    def receive_obstacles(self, msg):
        tick = ns(msg.header.stamp)
        if tick > self.obstacles_stamp:
            self.obstacles = Timed(monotonic(), bool(msg.header.frame_id))
            self.obstacles_stamp, self.obstacles_frame = tick, msg.header.frame_id
            self.record_depth_pair()

    def record_depth_pair(self):
        if self.depth_stamp == self.obstacles_stamp and self.depth.valid and self.obstacles.valid:
            self.depth_pairs.append((self.depth_stamp, self.depth_frame, self.obstacles_frame,
                                     min(self.depth.received, self.obstacles.received)))

    def receive_selected(self, msg):
        self.selected = msg

    def receive_evaluation(self, msg):
        self.evaluation = msg

    def receive_raw(self, msg):
        self.raw_velocity = velocity_pair(msg)
        self.raw = Timed(monotonic(), supported_velocity(self.raw_velocity, self.velocity_limits))

    def receive_filtered(self, msg):
        self.filtered_velocity = velocity_pair(msg)
        self.filtered = Timed(monotonic(), supported_velocity(self.filtered_velocity, self.velocity_limits))

    def publish_fixed(self):
        if ns(self.clock.clock) <= 0:
            return
        header = Header(stamp=self.clock.clock, frame_id="odom")
        poses = []
        for index in range(self.fixed_segments + 1):
            pose = PoseStamped(header=header)
            pose.pose.position.x = .06 * index
            pose.pose.orientation = Quaternion(w=1.)
            poses.append(pose)
        self.reference_pub.publish(RosPath(header=header, poses=poses))

    def receive_path(self, path):
        geometry = path_geometry(path)
        value = ns(path.header.stamp)
        if not geometry:
            self.reference = Timed(monotonic(), False)
            self.path, self.geometry = None, ()
        elif value > self.reference_stamp and self.is_fresh_stamp(value, self.timeout.reference):
            self.reference = Timed(monotonic())
            self.reference_stamp = value
            self.path, self.geometry = path, geometry

    def reconcile_goal(self, fresh_path):
        path = self.guide_path if self.guided else self.path
        geometry = path_geometry(path) if self.guided and path is not None else self.geometry
        if self.guided:
            fresh_path = fresh_path and path is not None
        if not fresh_path:
            if self.goal is not None:
                self.goal.cancel_goal_async()
                self.goal = None
            self.submitted_geometry = ()
            self.goal_active = self.goal_reached = self.goal_aborted = False
        elif self.pending is None and geometry != self.submitted_geometry and self.nav.server_is_ready():
            now = monotonic()
            if self.guided and self.submitted_geometry and self.guide_mode == self.guide_status:
                if now-self.submitted_at < .40:
                    return
                if not self.goal_aborted and not changed_in_front(self.submitted_geometry, geometry, self.pose_xy):
                    return
            goal = FollowPath.Goal(path=path, controller_id="FollowPath", goal_checker_id="goal_checker")
            self.submitted_geometry = geometry
            self.submitted_at = now
            self.guide_mode = self.guide_status
            if not self.guided:
                self.goal_active = False
            self.goal_reached = self.goal_aborted = False
            self.goal_serial += 1
            self.pending = self.nav.send_goal_async(goal)
            serial = self.goal_serial
            self.pending.add_done_callback(lambda task: self.accept_goal(task, serial))

    def accept_goal(self, task, serial):
        handle = task.result()
        self.pending = None
        if not handle.accepted:
            self.submitted_geometry = ()
            return
        if (not self.reference.valid or monotonic()-self.reference.received > self.timeout.reference
                or self.clock_rewound or not self.submitted_geometry
                or (self.guided and self.guide_path is None)):
            handle.cancel_goal_async()
            return
        self.goal = handle
        self.goal_active = True
        self.get_logger().info("Controller Server accepted reference")
        handle.get_result_async().add_done_callback(lambda task: self.finish_goal(task, serial))

    def finish_goal(self, task, serial):
        if serial == self.goal_serial:
            self.goal_active = False
            status = task.result().status
            self.goal_reached = status == GoalStatus.STATUS_SUCCEEDED
            self.goal_aborted = status == GoalStatus.STATUS_ABORTED

    def update_guide(self, now):
        if self.path is None or self.pose_xy is None or self.map is None or now-self.map_at > .60:
            self.guide_path = None
            self.guide_status = "MAP_UNAVAILABLE"
            return
        if now-self.guide_at < .20:
            return
        self.guide_at = now
        points = np.asarray(self.geometry)[:, :2]
        status, detour = local_guide(self.map, points, self.pose_xy, self.detour_side,
                                     clearance=self.guide_clearance)
        self.guide_status = status
        if status == "REFERENCE_CLEAR":
            self.guide_path = self.path
            self.detour_side = 0.
        elif detour is None:
            self.guide_path = None
        else:
            if not self.detour_side:
                move, deviation = points[-1]-points[0], detour[len(detour)//3]-detour[0]
                self.detour_side = math.copysign(1., move[0]*deviation[1]-move[1]*deviation[0])
            header = Header(stamp=self.clock.clock, frame_id="odom")
            poses = []
            headings = np.arctan2(*np.diff(detour, axis=0)[:, ::-1].T)
            for (x, y), yaw in zip(detour, np.r_[headings, headings[-1]]):
                pose = PoseStamped(header=header)
                pose.pose.position.x, pose.pose.position.y = x, y
                pose.pose.orientation = Quaternion(z=math.sin(yaw*.5), w=math.cos(yaw*.5))
                poses.append(pose)
            self.guide_path = RosPath(header=header, poses=poses)
        self.guidance_pub.publish(self.guide_path or RosPath(header=Header(stamp=self.clock.clock, frame_id="odom")))

    def freshness(self, now):
        state = self.timeout.check(now, self.depth, self.odom, self.reference, self.filtered)
        if not self.is_fresh_stamp(self.depth_stamp, self.timeout.depth):
            return State.DEPTH_STALE
        if self.clock_rewound or not self.is_fresh_stamp(self.odom_stamp, self.timeout.odom):
            return State.ODOM_STALE
        if state != State.READY:
            return state
        if not self.odom_valid.valid or now - self.odom_valid.received > self.timeout.odom:
            return State.ODOM_INVALID
        if not self.is_fresh_stamp(self.obstacles_stamp, self.timeout.depth) or (
            now-self.obstacles.received > self.timeout.depth
        ):
            return State.DEPTH_STALE
        if not self.obstacles.valid:
            return State.DEPTH_INVALID
        if not self.is_fresh_stamp(self.reference_stamp, self.timeout.reference):
            return State.REFERENCE_STALE
        if now - self.raw.received > self.timeout.command:
            return State.COMMAND_STALE
        if not self.raw.valid:
            return State.COMMAND_INVALID
        # ROS may deliver the newest cloud before its TF. Accept a recent,
        # synchronized pair within the same depth deadline while that TF catches up.
        for stamp, depth_frame, obstacles_frame, received in reversed(self.depth_pairs):
            if now-received > self.timeout.depth or not self.is_fresh_stamp(stamp, self.timeout.depth):
                break
            time = Time(nanoseconds=stamp)
            if all(self.tf_buffer.can_transform("odom", frame, time) for frame in {depth_frame, obstacles_frame}):
                return State.READY
        return State.TF_UNAVAILABLE

    def tick(self):
        now = monotonic()
        fresh_path = self.reference.valid and self.is_fresh_stamp(self.reference_stamp, self.timeout.reference)
        if self.guided and fresh_path:
            self.update_guide(now)
        self.reconcile_goal(fresh_path and now-self.reference.received <= self.timeout.reference
                            and not self.clock_rewound)
        signal = self.freshness(now)
        final = (filter_velocity(signal, self.filtered_velocity, self.raw_velocity, self.velocity_limits)
                 if self.goal_active else (0., 0.))
        velocity = Twist()
        velocity.linear.x, velocity.angular.z = final
        self.velocity_pub.publish(velocity)

        reason = signal.value
        state = "STOPPED"
        if signal == State.READY:
            if self.goal_reached:
                reason = "GOAL_REACHED"
            elif self.goal_aborted:
                reason = "FOLLOW_PATH_ABORTED"
            elif not self.goal_active:
                reason = (self.guide_status if self.guided and self.guide_path is None else "NO_ACTIVE_PLAN")
            elif any(final):
                state, reason = "EXECUTING", "PLAN_ACCEPTED"
            elif any(self.filtered_velocity):
                reason = "COMMAND_MISMATCH"
            elif any(self.raw_velocity):
                reason = "COLLISION_MONITOR_STOP"
            else:
                reason = "PLANNER_ZERO"
        elif signal == State.COMMAND_STALE:
            if self.goal_reached:
                reason = "GOAL_REACHED"
            elif self.goal_aborted:
                reason = "FOLLOW_PATH_ABORTED"

        header = Header(stamp=self.clock.clock, frame_id="odom")
        valid = (state == "EXECUTING" and final == self.raw_velocity and self.selected is not None
                 and self.is_fresh_stamp(ns(self.selected.header.stamp), self.timeout.command))
        self.trajectory_pub.publish(self.selected if valid else RosPath(header=header))
        candidates = -1
        if self.evaluation and self.is_fresh_stamp(ns(self.evaluation.header.stamp), self.timeout.command):
            candidates = len(self.evaluation.twists)
        fields = dict(state=state, reason=reason, reference_stamp_ns=self.reference_stamp,
                      trajectory_valid=str(valid).lower(), candidates=candidates, guidance=self.guide_status)
        self.diagnostic_pub.publish(DiagnosticArray(header=header, status=[DiagnosticStatus(
            level=DiagnosticStatus.OK if state == "EXECUTING" else DiagnosticStatus.WARN,
            name="v20/avoidance", message=reason, hardware_id="mujoco",
            values=[KeyValue(key=k, value=str(v)) for k, v in fields.items()],
        )]))
        if reason != self.last_status:
            self.get_logger().info(f"{state}: {reason}")
            self.last_status = reason
        self.log.writerow((ns(self.clock.clock)/1e9, now-self.wall_start, state, reason,
                           *self.raw_velocity, *self.filtered_velocity, *final, self.depth_stamp/1e9,
                           self.reference_stamp/1e9, candidates, (monotonic()-now)*1e3, self.guide_status,
                           now-self.depth.received, now-self.obstacles.received, self.obstacles_stamp/1e9))
        self.log_file.flush()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--reference", choices=("fixed", "external"), default="fixed")
    parser.add_argument("--pace", choices=PACE_LIMITS, default="smoke")
    parser.add_argument("--nav-speed", type=float)
    parser.add_argument("--stop-corridor-clearance", action="store_true")
    parser.add_argument("--log", type=Path, required=True)
    args = parser.parse_args(remove_ros_args()[1:])
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stopping = False

    def stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    with args.log.open("w", newline="") as log:
        coordinator = AvoidanceCoordinator(args, log)
        try:
            while rclpy.ok() and not stopping:
                rclpy.spin_once(coordinator, timeout_sec=.05)
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass
        finally:
            coordinator.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
