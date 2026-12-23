"""接收 ROS 参考路径，并独立检查最终速度指令。"""

import argparse
import os
from .message_metadata import cloud_metadata, evaluation_metadata, path_stamp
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
from nav2_msgs.msg import SpeedLimit
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from rclpy.time import Time
from rosgraph_msgs.msg import Clock as ClockMessage
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Header
from builtin_interfaces.msg import Time as Stamp
from rk_cameraman_interfaces.msg import MotionCommand as MotionCommandMessage
from tf2_ros import Buffer, TransformListener

from .path_guidance import Grid, local_guide
from .recovery import ShortRetreat, REVERSE, simulated_box
from .motion_command import MOTION_COMMAND_TOPIC, navigation_command
from .velocity_safety import (CONTROLLER_SPEED_TOPIC, ROTATION_FILTER_TOPIC,
                             PASSAGE_FILTER_TOPIC, PASSAGE_SPEED_M_S, passage_monitor_allowed,
                             ClearanceStopRelease, InputTimeouts, PACE_LIMITS, State, Timed, input_age,
                             VisualReferenceLease, braking_clearance, command_limits,
                             corridor_guide_clearance_m, filter_velocity, obstacle_lookahead_m, planning_speed_cap,
                             rotation_is_blocked, supported_velocity, uses_rotation_zone, visual_velocity_limits)


# 与视觉侧请求大角度对正的门槛一致。只使用 Path 已有的相对航向，无需图像或目标位置。
VISUAL_ALIGN_PRIORITY_RAD = .60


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


def project_path(points, position):
    segments = np.diff(points, axis=0)
    lengths = np.linalg.norm(segments, axis=1)
    delta = position-points[:-1]
    along = np.clip(np.sum(delta*segments, axis=1)/np.maximum(lengths**2, 1e-12), 0., 1.)
    nearest = np.argmin(np.linalg.norm(delta-along[:, None]*segments, axis=1))
    progress = np.r_[0., np.cumsum(lengths)]
    return progress, progress[nearest]+along[nearest]*lengths[nearest]


def remaining_path_m(geometry, position):
    progress, distance = project_path(np.asarray(geometry)[:, :2], position)
    return progress[-1]-distance


def pose_yaw(pose):
    return 2*math.atan2(pose[5], pose[6])


def heading_change(start, goal):
    return math.remainder(goal-start, math.tau)


def heading_path(stamp, xy, yaw, target):
    header = Header(stamp=stamp, frame_id="odom")
    poses = []
    for angle in (yaw, target):
        pose = PoseStamped(header=header)
        pose.pose.position.x, pose.pose.position.y = xy
        pose.pose.orientation = Quaternion(z=math.sin(angle*.5), w=math.cos(angle*.5))
        poses.append(pose)
    return RosPath(header=header, poses=poses)


def reference_controller(alignment):
    return "Align" if alignment is not None else "FollowPath"


def guide_heading_error(points, position, yaw):
    """查看投影点之后的路径，避免朝刚刚经过的路径点对正。"""
    progress, along = project_path(points, position)
    if progress[-1]-along < .16:
        return None
    ahead = tuple(np.interp(along+.35, progress, axis) for axis in points.T)
    dx, dy = np.asarray(ahead)-position
    return heading_change(yaw, math.atan2(dy, dx)) if math.hypot(dx, dy) >= .10 else None


def alignment_yaw(geometry):
    """视觉的纯对正路径是同一点上的起始角和期望角。"""
    if len(geometry) == 2 and geometry[0][:2] == geometry[1][:2]:
        start, goal = map(pose_yaw, geometry)
        if .025 <= abs(heading_change(start, goal)) <= .70:
            return goal
    return None


class ProgressWatch:
    """用里程计平移量区分短时让速和实际受阻，仿真暂停不计时。"""
    def __init__(self):
        self.anchor = None
        self.since = 0.

    def stalled(self, now, xy):
        if (xy is None or self.anchor is None or now < self.since or
                math.dist(self.anchor, xy) >= .08):
            self.anchor = tuple(xy) if xy is not None else None
            self.since = now
            return False
        return now-self.since >= .80


# 板端异步回执在下一个定时周期前到达时，允许立即重新执行原安全检查。
BOARD_RUNTIME = os.environ.get("RK_CAMERAMAN_PLATFORM") == "rk3588"


def input_time(node, wall_now=None):
    """Return /clock in lockstep, else the receipt time or None for steady age checks."""
    if getattr(node, "visual_lockstep", False):
        return ns(node.clock.clock) / 1e9
    return wall_now


class LocalNavigation(Node):
    """接收同拍路径与限速，提交局部引导，按控制器反馈和感知状态裁决底盘指令。"""

    def __init__(self, args, log):
        super().__init__("local_navigation")
        self.visual_lockstep = getattr(args, "visual_lockstep", False)
        if self.visual_lockstep:
            self.get_logger().info("Visual lockstep: sensors, references and velocity commands use ROS time")
        self.timeout = InputTimeouts()
        self.progress = ProgressWatch()
        self.retreat = ShortRetreat() if simulated_box() and args.reference == "external_limited" else None
        if getattr(self, "retreat", None):
            self.turn_seen = 0
            self.create_subscription(Stamp, "follow/turn_seen", self.receive_turn_seen, 1)
        self.velocity_limits = command_limits(args.pace, getattr(args, "nav_speed", None),
                                              yaw_limit=getattr(args, "nav_yaw", None))
        self.dwb_horizon_s = args.dwb_horizon
        self.reference_preplanned = args.reference == "visual"
        self.submitted_controller = "FollowPath"
        self.planned_speed = 0.
        self.monitor_retry = None
        self.limit_retry = None
        self.resume_after = None
        self.resume_stamp = 0
        self.visual_reference = VisualReferenceLease() if args.reference in ("visual", "external_limited") else None
        self.guided = args.pace == "guided"
        self.guide_clearance = corridor_guide_clearance_m(self.velocity_limits[0])
        self.fixed_segments = 134 if args.pace != "smoke" else 25
        self.clock = ClockMessage()
        self.clock_rewound = False
        self.wall_start = monotonic()
        self.log = csv.writer(log)
        self.timing_columns = ("reference_valid", "reference_age_ros_s", "raw_age_ros_s",
                               "filtered_age_ros_s", "goal_active", "depth_age_ros_s",
                               "obstacle_age_ros_s", "odom_age_ros_s", "odom_valid_age_ros_s",
                               "clock_policy") if self.visual_lockstep else ()
        self.log.writerow(("sim_s", "wall_s", "state", "reason", "v_raw", "w_raw",
                           "v_filtered", "w_filtered", "v_final", "w_final",
                           "depth_stamp_s", "reference_stamp_s", "candidates", "gate_ms", "guidance",
                           "depth_wall_age_s", "obstacle_wall_age_s", "obstacle_stamp_s",
                           "visual_speed_limit_m_s", "odom_speed_m_s", "clearance_m", "dynamic_speed_limit_m_s",
                           "dynamic_stop_m", "dynamic_reason", "collision_zone", "alignment_error_rad",
                           "controller_id", "requested_controller_id", "planned_speed_limit_m_s", "retreat_guard", *self.timing_columns))
        self.log_file = log
        self.depth_wall_at = self.obstacles_wall_at = -math.inf
        self.depth = Timed()
        self.obstacles = Timed()
        self.odom = Timed()
        self.odom_valid = Timed()
        self.reference = Timed()
        self.filtered = Timed()
        self.passage_filtered = Timed(), (0., 0.)
        self.rotation_filtered = Timed(), (0., 0.)
        self.raw = Timed()
        self.depth_stamp = self.obstacles_stamp = self.odom_stamp = self.reference_stamp = 0
        self.raw_velocity = self.filtered_velocity = (0., 0.)
        self.depth_frame = self.obstacles_frame = ""
        self.depth_pairs = deque(maxlen=4)
        self.last_status = None
        self.path = None
        self.geometry = self.submitted_geometry = ()
        self.guide_path = self.map = self.pose_xy = None
        self.detour_guide = None
        self.alignment = None
        self.recovery_reference = ()
        self.pose_yaw = self.odom_speed = 0.
        self.odom_twist = (0., 0., 0.)
        self.guide_status = "REFERENCE_CLEAR"
        self.guide_at = self.map_at = self.submitted_at = -math.inf
        self.map_stamp = 0
        self.clearance_release = ClearanceStopRelease()
        self.guide_mode = None
        self.detour_side = 0.
        self.goal = self.pending = None
        self.canceling = set()
        self.goal_active = self.goal_reached = self.goal_aborted = False
        self.goal_serial = 0
        self.selected = None
        self.evaluation = None
        self.nav = ActionClient(self, FollowPath, "follow_path")
        self.fall_phase = "drive"
        self.fall_stamp = self.fall_epoch = self.rearm_after = self.map_cleared_at = 0
        self.clear_costmap_future = None
        self.clear_costmap = self.create_client(ClearEntireCostmap, "local_costmap/clear_entirely_local_costmap")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, qos=8) if self.guided else (
            TransformListener(self.tf_buffer, self))
        self.velocity_pub = self.create_publisher(Twist, "cmd_vel", 1)
        self.motion_pub = self.create_publisher(MotionCommandMessage, MOTION_COMMAND_TOPIC, 10)
        self.motion_sequence = 0
        self.diagnostic_pub = self.create_publisher(DiagnosticArray, "navigation/status", 5)
        self.trajectory_pub = self.create_publisher(RosPath, "navigation/selected_trajectory", 5)
        # 裁决只使用最新仿真时钟，避免节点忙时排队消费已经过时的时间。
        clock_qos = (QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE) if self.visual_lockstep
                     else QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(ClockMessage, "/clock", self.receive_clock, clock_qos)
        self.create_subscription(Odometry, "odom", self.receive_odom, qos_profile_sensor_data)
        self.create_subscription(Bool, "navigation/odometry_valid", self.receive_odom_valid, 1)
        self.create_subscription(DiagnosticArray, "simulation/recovery_state", self.receive_fall_state, 10)
        self.create_subscription(PointCloud2, "navigation/clearing_points", lambda data: self.receive_depth(cloud_metadata(data)),
                                 qos_profile_sensor_data, raw=True)
        self.create_subscription(PointCloud2, "navigation/obstacle_points", lambda data: self.receive_obstacles(cloud_metadata(data)),
                                 qos_profile_sensor_data, raw=True)
        self.create_subscription(RosPath, "navigation/reference_path", self.receive_path, 1)
        self.speed_limit_pub = self.create_publisher(SpeedLimit, CONTROLLER_SPEED_TOPIC, 1)
        if self.visual_reference is not None:
            self.create_subscription(SpeedLimit, "navigation/reference_speed_limit", self.receive_speed_limit, 1)
        self.create_subscription(Twist, "navigation/cmd_vel_raw", self.receive_raw, 1)
        self.create_subscription(Twist, "navigation/cmd_vel_filtered", self.receive_filtered, 1)
        self.create_subscription(Twist, PASSAGE_FILTER_TOPIC, lambda msg: self.receive_filtered(msg, passage=True), 1)
        self.create_subscription(Twist, ROTATION_FILTER_TOPIC, lambda msg: self.receive_filtered(msg, rotation=True), 1)
        self.create_subscription(RosPath, "local_plan", self.receive_selected, 1, raw=True)
        self.create_subscription(LocalPlanEvaluation, "evaluation", lambda data: self.receive_evaluation(evaluation_metadata(data)), 2, raw=True)
        if self.guided:
            self.guidance_pub = self.create_publisher(RosPath, "navigation/local_path", 1)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "local_costmap/costmap", self.receive_map, qos)
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        if self.visual_lockstep:
            self.next_control_ns = 50_000_000
        else:
            self.create_timer(1/20, self.tick, clock=self.steady_clock)
        if args.reference == "fixed":
            self.reference_pub = self.create_publisher(RosPath, "navigation/reference_path", 1)
            self.create_timer(1/5, self.publish_fixed, clock=self.steady_clock)

    def receive_turn_seen(self, stamp):
        self.turn_seen = ns(stamp)

    def receive_clock(self, message):
        if ns(message.clock) < ns(self.clock.clock):
            self.clock_rewound = True
            self.clearance_release = ClearanceStopRelease()
        self.clock = message
        if hasattr(self, "next_control_ns"):
            current = ns(message.clock)
            if self.clock_rewound:
                self.publish_motion((0., 0.), State.ODOM_STALE.value)
            elif current >= self.next_control_ns:
                self.next_control_ns = (current // 50_000_000 + 1) * 50_000_000
                self.tick()

    def is_fresh_stamp(self, value, duration):
        clock_ns = ns(self.clock.clock)
        if getattr(self, "visual_lockstep", False) and clock_ns <= 0:
            return False
        age = (clock_ns - value) / 1e9
        return value > 0 and -.05 <= age <= duration

    def receive_odom(self, msg):
        tick = ns(msg.header.stamp)
        if tick > self.odom_stamp:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            self.odom = Timed(input_time(self, monotonic()), msg.header.frame_id == "odom"
                              and msg.child_frame_id == "base_footprint"
                              and all(map(math.isfinite, (p.x, p.y, q.z, q.w, msg.twist.twist.linear.x,
                                                         msg.twist.twist.linear.y, msg.twist.twist.angular.z))))
            self.odom_stamp = tick
            if self.odom.valid:
                self.pose_xy = (p.x, p.y)
                self.pose_yaw = 2*math.atan2(q.z, q.w)
                twist = msg.twist.twist
                self.odom_twist = (twist.linear.x, twist.linear.y, twist.angular.z)
                self.odom_speed = math.hypot(*self.odom_twist[:2])
                if getattr(self, "retreat", None):
                    self.retreat.observe(tick/1e9, self.pose_xy, self.pose_yaw)

    def receive_map(self, msg):
        if msg.header.frame_id == "odom" and msg.info.resolution > 0.:
            point = msg.info.origin.position
            cells = np.asarray(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
            self.map = Grid(cells, (point.x, point.y), msg.info.resolution)
            self.map_at = input_time(self, monotonic())
            self.map_stamp = ns(msg.header.stamp)

    def receive_odom_valid(self, msg):
        self.odom_valid = Timed(input_time(self, monotonic()), msg.data)

    def receive_fall_state(self, message):
        stamp = ns(message.header.stamp)
        if stamp <= self.fall_stamp:
            return
        phase = next((item.message for item in message.status if item.name == "recovery"), None)
        if phase not in ("drive", "balance", "settle", "rise", "capture", "neutral", "paused"):
            return
        was_driving = self.fall_phase == "drive"
        self.fall_stamp, self.fall_phase = stamp, phase
        if was_driving == (phase == "drive"):
            return
        if getattr(self, "retreat", None):
            self.retreat = ShortRetreat()
        self.fall_epoch = stamp
        self.rearm_after = stamp if phase == "drive" else 0
        self.clear_costmap_future, self.map_cleared_at = None, 0
        self.map = self.pose_xy = None
        self.map_stamp = 0
        self.clearance_release = ClearanceStopRelease()
        self.depth_pairs.clear()
        self.reference = Timed(valid=False)
        self.path = self.guide_path = self.alignment = None
        self.detour_guide = None
        self.geometry = self.recovery_reference = ()
        self.guide_at = -math.inf
        self.detour_side = 0.
        if self.visual_reference is not None:
            self.visual_reference = VisualReferenceLease()
        self.goal_serial += 1
        self.reconcile_goal(False)
        self.clear_commands()
        if self.guided:
            self.publish_guide()

    def ready_after_fall(self, now):
        if self.fall_phase != "drive":
            return False
        if not self.rearm_after:
            return True
        if not self.map_cleared_at:
            future = self.clear_costmap_future
            if future is None and self.clear_costmap.service_is_ready():
                self.clear_costmap_future = self.clear_costmap.call_async(ClearEntireCostmap.Request())
            elif future is not None and future.done():
                if future.exception() is None:
                    self.map_cleared_at = max(self.rearm_after, ns(self.clock.clock))
                self.clear_costmap_future = None
            return False
        ros_now = input_time(self)
        if (self.map is None or self.map_stamp <= self.map_cleared_at or self.odom_stamp <= self.rearm_after
                or not self.is_fresh_stamp(self.map_stamp, .60) or not self.odom_valid.valid
                or input_age(now, self.odom_valid.received, ros_now) > self.timeout.odom):
            return False
        fresh_depth = 0
        for stamp, depth_frame, obstacles_frame, received in reversed(self.depth_pairs):
            if (stamp <= self.map_cleared_at or input_age(now, received, ros_now) > self.timeout.depth
                    or not self.is_fresh_stamp(stamp, self.timeout.depth)):
                break
            time = Time(nanoseconds=stamp)
            if all(self.tf_buffer.can_transform("odom", frame, time) for frame in {depth_frame, obstacles_frame}):
                fresh_depth += 1
        if fresh_depth < 2:
            return False
        self.rearm_after = 0
        return True

    def receive_depth(self, msg):
        tick = ns(msg.header.stamp)
        if tick > self.depth_stamp:
            self.depth_wall_at = monotonic()
            self.depth = Timed(input_time(self, self.depth_wall_at),
                               msg.width > 0 and bool(msg.header.frame_id))
            self.depth_stamp, self.depth_frame = tick, msg.header.frame_id
            self.record_depth_pair()

    def receive_obstacles(self, msg):
        tick = ns(msg.header.stamp)
        if tick > self.obstacles_stamp:
            self.obstacles_wall_at = monotonic()
            self.obstacles = Timed(input_time(self, self.obstacles_wall_at), bool(msg.header.frame_id))
            self.obstacles_stamp, self.obstacles_frame = tick, msg.header.frame_id
            self.record_depth_pair()

    def record_depth_pair(self):
        if self.depth_stamp == self.obstacles_stamp and self.depth.valid and self.obstacles.valid:
            self.depth_pairs.append((self.depth_stamp, self.depth_frame, self.obstacles_frame,
                                     min(self.depth.received, self.obstacles.received)))

    def receive_selected(self, msg):
        # 只使用时间戳判定轨迹时效。回传同一序列化路径，保留原始坐标和姿态。
        self.selected_stamp = path_stamp(msg)
        self.selected = msg
        if BOARD_RUNTIME:
            self.retry_after_resume()

    def receive_evaluation(self, msg):
        self.evaluation = msg

    def receive_raw(self, msg):
        self.monitor_retry = None
        self.raw_velocity = velocity_pair(msg)
        self.raw = Timed(input_time(self, monotonic()), supported_velocity(self.raw_velocity, self.velocity_limits))
        self.retry_after_limit()
        if BOARD_RUNTIME:
            self.retry_after_resume()

    def receive_filtered(self, msg, *, rotation=False, passage=False):
        velocity = velocity_pair(msg)
        sample = Timed(input_time(self, monotonic()), supported_velocity(velocity, self.velocity_limits))
        if passage:
            self.passage_filtered = sample, velocity
        elif rotation:
            self.rotation_filtered = sample, velocity
        else:
            self.filtered, self.filtered_velocity = sample, velocity
        pending = self.monitor_retry if BOARD_RUNTIME else None
        if pending and pending[3:] == (rotation, passage):
            # 只处理本区下一份回执。零速、过期、撤销及换目标均不得借补判放行。
            self.monitor_retry = None
            raw, serial, stamp = pending[:3]
            if (raw is self.raw and self.goal_serial == serial and stamp == self.reference_stamp
                    and self.goal_active and not self.canceling and self.alignment is None
                    and self.submitted_controller == "FollowPath" and sample.valid and raw.valid
                    and velocity == self.raw_velocity and velocity[0] > 0.
                    and 0. <= sample.received - raw.received <= self.timeout.command):
                self.tick(recheck=sample)
                return
        if not rotation:
            self.retry_after_limit()
        if BOARD_RUNTIME:
            self.retry_after_resume()

    def retry_after_resume(self):
        """新的 action 已接受后，仅用该 action 启动后的匹配候选立即完整裁决。"""
        since = self.resume_after
        if (since is None or not self.goal_active or self.canceling
                or not self.reference.valid or not self.visual_reference.matched
                or self.selected is None or self.selected_stamp <= self.resume_stamp
                or not self.is_fresh_stamp(self.selected_stamp, self.timeout.command)):
            return
        if uses_rotation_zone(self.raw_velocity, self.odom_speed):
            sample, velocity = self.rotation_filtered
        elif passage_monitor_allowed(self.guide_status, self.odom_speed, self.raw_velocity[0]):
            sample, velocity = self.passage_filtered
        else:
            sample, velocity = self.filtered, self.filtered_velocity
        now = monotonic()
        if (min(self.raw.received, sample.received) <= since
                or now-min(self.raw.received, sample.received) > self.timeout.command
                or not (self.raw.valid and sample.valid and any(velocity))
                or self.raw_velocity != velocity):
            return
        self.resume_after = None
        self.tick(recheck=sample)

    def retry_after_limit(self):
        """只在降限停车后，用新到的候选和监控回执补做一次完整裁决，保持原周期不变。"""
        if self.limit_retry is None:
            return
        stamp, since, limit = self.limit_retry
        if (self.reference_stamp != stamp or self.visual_reference.stamp != stamp
                or not self.visual_reference.matched or not self.goal_active or self.canceling
                or self.alignment is not None or self.submitted_controller != "FollowPath"):
            self.limit_retry = None
            return
        v = self.raw_velocity[0]
        if passage_monitor_allowed(self.guide_status, self.odom_speed, v):
            sample, velocity = self.passage_filtered
        else:
            sample, velocity = self.filtered, self.filtered_velocity
        # 两个无时间戳的 Twist 到达顺序不固定。拒绝沿用旧回执，零速和不一致均不放行。
        if (min(self.raw.received, sample.received) <= since or not self.raw.valid or not sample.valid
                or velocity != self.raw_velocity or v <= 0.
                or not supported_velocity(velocity, (limit, self.velocity_limits[1]), measured_speed=self.odom_speed)):
            return
        self.limit_retry = None
        self.tick(retry_since=since)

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
        value = ns(path.header.stamp)
        if self.fall_phase != "drive" or value <= self.fall_epoch:
            return
        geometry = path_geometry(path)
        if self.visual_reference is not None:
            moving = geometry and any(item[:2] != geometry[0][:2] for item in geometry[1:])
            self.receive_visual_reference(value, path=(path, geometry)
                                          if moving or alignment_yaw(geometry) is not None else None)
            return
        if not geometry:
            self.reference = Timed(input_time(self, monotonic()), False)
            self.path, self.geometry = None, ()
        elif value > self.reference_stamp and self.is_fresh_stamp(value, self.timeout.reference):
            self.reference = Timed(input_time(self, monotonic()))
            self.reference_stamp = value
            self.path, self.geometry = path, geometry

    def receive_speed_limit(self, msg):
        stamp = ns(msg.header.stamp)
        if self.fall_phase != "drive" or stamp <= self.fall_epoch:
            return
        limits = (visual_velocity_limits(msg.speed_limit, self.velocity_limits)
                  if msg.header.frame_id == "odom" and not msg.percentage else None)
        self.receive_visual_reference(stamp, speed_m_s=limits[0] if limits else None)

    def receive_visual_reference(self, stamp, *, path=None, speed_m_s=None):
        if not self.is_fresh_stamp(stamp, self.timeout.reference):
            return
        lease = self.visual_reference
        now = monotonic()
        received = input_time(self, now)
        lease.receive(stamp, received, path=path, speed_m_s=speed_m_s)
        revocation = path is None and speed_m_s is None
        if revocation and (stamp > self.reference_stamp or (stamp == self.reference_stamp and self.reference.valid)):
            # 下一帧限速可能先于本帧空路径到达。撤销仍立即终止上一条已提交的路径。
            self.reference_stamp = stamp
            self.reference = Timed(received, False)
            self.path, self.geometry, self.guide_path = None, (), None
            self.alignment = None
            self.detour_guide = None
            self.recovery_reference = ()
            self.guide_at = -math.inf
            self.detour_side = 0.
            self.goal_serial += 1
            self.reconcile_goal(False)
            self.clear_commands()
            self.publish_motion((0., 0.), State.REFERENCE_INVALID.value)
        elif lease.matched and lease.stamp > self.reference_stamp:
            path, geometry = lease.path
            alignment = alignment_yaw(geometry)
            if alignment is not None:
                # 大偏角时不能朝画面反侧转动。保留对正目标，余速扫掠受阻时由原检查停稳后再转。
                requested = abs(heading_change(pose_yaw(geometry[0]), alignment))
                if (requested < VISUAL_ALIGN_PRIORITY_RAD and self.detour_guide is not None
                        and self.pose_xy is not None and self.map is not None
                        and input_age(now, self.map_at, input_time(self)) <= .60 and self.is_fresh_stamp(self.map_stamp, .60)):
                    points = np.asarray(path_geometry(self.detour_guide))[:, :2]
                    error = guide_heading_error(points, self.pose_xy, self.pose_yaw)
                    target_error = heading_change(self.pose_yaw, alignment)
                    if (error is not None and abs(error) > .025
                            and abs(heading_change(self.pose_yaw+error, alignment)) >= .25):
                        def turn_blocked(delta):
                            yaw_rate = math.copysign(self.velocity_limits[1], delta)
                            return braking_clearance(
                                self.map, self.pose_xy, self.pose_yaw, self.odom_twist, (0., yaw_rate),
                                self.velocity_limits[0], alignment=True)[-1]

                        if turn_blocked(target_error) and not turn_blocked(error):
                            alignment = self.pose_yaw+math.copysign(min(abs(error), .70), error)
                self.recovery_reference = ()
            elif self.recovery_reference:
                # 跟随常态更新路径。恢复角由恢复状态持有，直到新路径改变车前方向或转完。
                alignment = self.alignment
            if (alignment is None) != (self.alignment is None):
                # 控制器类型切换时不沿用旧轨迹及其未处理的回调。
                self.goal_serial += 1
                self.reconcile_goal(False)
                self.clear_commands()
                self.guide_path = None
                self.guide_at = -math.inf
                if self.detour_guide is None:
                    self.detour_side = 0.
                self.publish_motion((0., 0.), "ALIGNMENT_SWITCH")
            self.reference_stamp = lease.stamp
            self.reference = Timed(lease.received)
            self.path, self.geometry, self.alignment = path, geometry, alignment
            # 路径和限速配齐即通知 DWB 收速。提速和控制器切换仍由正常周期处理。
            if (alignment is None and 0. < lease.speed_m_s < self.planned_speed
                    and self.goal_active and not self.canceling and self.submitted_controller == "FollowPath"):
                self.publish_limit(lease.speed_m_s)
            if BOARD_RUNTIME:
                self.start_fresh_reference()

    def start_fresh_reference(self):
        """旧 action 已结束且新参考完整时，立即走正常规划周期。"""
        if (self.goal_active or self.pending is not None or self.canceling
                or self.visual_reference is None or not self.visual_reference.matched
                or not self.reference.valid or self.fall_phase != "drive"
                or self.rearm_after or self.freshness(monotonic(), check_commands=False) != State.READY):
            return
        self.tick()

    def publish_limit(self, speed):
        percent = 100.*(speed/self.velocity_limits[0])
        self.speed_limit_pub.publish(SpeedLimit(header=self.path.header, percentage=True, speed_limit=percent))
        self.planned_speed = speed

    def clear_commands(self):
        self.resume_after = None
        self.monitor_retry = None
        self.limit_retry = None
        self.planned_speed = 0.
        self.raw = Timed()
        self.filtered = Timed()
        self.passage_filtered = Timed(), (0., 0.)
        self.rotation_filtered = Timed(), (0., 0.)
        self.raw_velocity = self.filtered_velocity = (0., 0.)
        self.selected = None

    def cancel_goal(self, handle):
        self.canceling.add(id(handle))
        handle.cancel_goal_async()

    def ready_for_controller(self, desired):
        if self.canceling:
            return False
        if self.submitted_controller == desired or (self.goal is None and self.pending is None):
            return True
        if self.submitted_geometry:
            # 速度百分比同时作用于所有 DWB 插件。等旧 action 结束再发布新比例。
            if self.goal is None:
                self.goal_serial += 1
            self.reconcile_goal(False)
            self.clear_commands()
        return False

    def reconcile_goal(self, fresh_path, *, speed_limit_m_s=0.):
        path = self.guide_path if self.guided else self.path
        geometry = path_geometry(path) if self.guided and path is not None else self.geometry
        if self.guided:
            fresh_path = fresh_path and path is not None
        if not fresh_path:
            if self.goal is not None:
                self.goal_serial += 1
                self.cancel_goal(self.goal)
                self.goal = None
            self.submitted_geometry = ()
            self.goal_active = self.goal_reached = self.goal_aborted = False
        elif self.pending is None and not self.canceling and self.nav.server_is_ready():
            controller = reference_controller(self.alignment)
            checker = "alignment_checker" if controller == "Align" else "goal_checker"
            same_controller = controller == getattr(self, "submitted_controller", controller)
            if geometry == self.submitted_geometry and same_controller:
                return
            now = input_time(self, monotonic())
            if self.guided and same_controller and self.submitted_geometry and self.guide_mode == self.guide_status:
                elapsed = input_age(now, self.submitted_at, input_time(self))
                if self.alignment is not None:
                    if elapsed < .08:
                        return
                    previous_yaw = pose_yaw(self.submitted_geometry[-1])
                    changed = (math.dist(self.submitted_geometry[0][:2], geometry[0][:2]) >= .06
                               or abs(heading_change(previous_yaw, self.alignment)) >= .09)
                else:
                    if elapsed < .40:
                        if (elapsed < .20 or speed_limit_m_s <= 1.45 or self.visual_reference is None
                                or self.guide_status != "REFERENCE_CLEAR" or self.pose_xy is None):
                            return
                        # 前视不足时，允许提早更新已通过检查的路径。
                        remaining = remaining_path_m(self.submitted_geometry, self.pose_xy)
                        if (remaining >= speed_limit_m_s*(self.dwb_horizon_s+.15)
                                or remaining_path_m(geometry, self.pose_xy)-remaining < .32):
                            return
                    changed = changed_in_front(self.submitted_geometry, geometry, self.pose_xy)
                if not self.goal_aborted and not changed:
                    return
            if self.alignment is None and self.guided and self.visual_reference is None:
                # DWB 只在已提交路径的开头查找可跟踪点，切回长路径时留少量车后参考。
                progress, along = project_path(np.asarray(geometry)[:, :2], self.pose_xy)
                start = max(0, min(len(geometry)-2, np.searchsorted(progress, along-.25, side="right")-1))
                if start:
                    path = RosPath(header=path.header, poses=path.poses[start:])
            goal = FollowPath.Goal(path=path, controller_id=controller, goal_checker_id=checker)
            self.submitted_geometry = geometry
            self.submitted_controller = controller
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
        if handle.accepted:
            handle.get_result_async().add_done_callback(lambda task: self.finish_goal(task, serial, handle))
        if serial != self.goal_serial:
            if handle.accepted:
                self.cancel_goal(handle)
            return
        if not handle.accepted:
            self.submitted_geometry = ()
            return
        if (not self.reference.valid
                or input_age(monotonic(), self.reference.received, input_time(self)) > self.timeout.reference
                or (getattr(self, "visual_lockstep", False)
                    and not self.is_fresh_stamp(self.reference_stamp, self.timeout.reference))
                or self.clock_rewound or not self.submitted_geometry
                or (self.guided and self.guide_path is None)):
            self.cancel_goal(handle)
            return
        if not self.goal_active:
            self.clear_commands()
            if BOARD_RUNTIME and self.visual_reference is not None:
                self.resume_after = monotonic()
                self.resume_stamp = ns(self.clock.clock)
        self.goal = handle
        self.goal_active = True
        self.get_logger().info("Controller Server accepted reference")

    def finish_goal(self, task, serial, handle):
        was_canceling = id(handle) in self.canceling
        self.canceling.discard(id(handle))
        if self.goal is handle:
            self.goal = None
        if serial == self.goal_serial:
            self.goal_active = False
            status = task.result().status
            self.goal_reached = status == GoalStatus.STATUS_SUCCEEDED
            self.goal_aborted = status == GoalStatus.STATUS_ABORTED
        if BOARD_RUNTIME and was_canceling:
            self.start_fresh_reference()

    def update_guide(self, now, *, visual_speed=0.):
        if (self.path is None or self.pose_xy is None or self.map is None
                or input_age(now, self.map_at, input_time(self)) > .60):
            self.guide_path = None
            self.detour_guide = None
            self.guide_status = "MAP_UNAVAILABLE"
            return
        if self.alignment is not None:
            if self.recovery_reference:
                return
            # 视觉给出目标航向，底盘降低线速度的同时即可转向。锚点随轮轴位置更新。
            self.guide_path = heading_path(self.clock.clock, self.pose_xy, self.pose_yaw, self.alignment)
            self.guide_status = "VISUAL_ALIGNMENT"
            self.publish_guide()
            return
        if self.reference_preplanned:
            # 视觉规划器已完成局部路径选择。协调器保留地图门控和最终速度裁决。
            self.guide_path = self.path
            self.guide_status = "REFERENCE_CLEAR"
            self.publish_guide()
            return
        if input_age(now, self.guide_at, input_time(self)) < .20:
            return
        self.guide_at = input_time(self, now)
        points = np.asarray(self.geometry)[:, :2]
        lookahead = max(5., obstacle_lookahead_m(self.velocity_limits[0])+self.guide_clearance)
        # 固定路径的终点不可外推。视觉路径更新和速度限制必须已在本周期配对。
        prior = None
        yaw = None
        if visual_speed > 0.:
            yaw = self.pose_yaw
            if self.detour_guide is not None and self.guide_status in ("DETOUR_VISIBLE", "DETOUR"):
                prior = np.asarray(path_geometry(self.detour_guide))[:, :2]
        status, detour = local_guide(self.map, points, self.pose_xy, self.detour_side,
                                     lookahead=lookahead, clearance=self.guide_clearance,
                                     visual_speed=visual_speed, yaw=yaw, previous=prior,
                                     yaw_limit=self.velocity_limits[1], measured_speed=self.odom_twist[0],
                                     after_retreat=bool(getattr(self, "retreat", None)
                                                        and self.retreat.used_at is not None))
        self.guide_status = status
        if status == "REFERENCE_CLEAR":
            self.guide_path = self.path
            self.detour_guide = None
            self.detour_side = 0.
        elif detour is None:
            self.guide_path = None
            self.detour_guide = None
        else:
            # 窄道中的轻微横移用于居中，不给下一个障碍预设绕行方向。
            if not self.detour_side and status not in ("CLEARANCE_EXIT", "REFERENCE_TRIMMED", "PASSAGE"):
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
            self.detour_guide = None if status == "REFERENCE_TRIMMED" else self.guide_path
        self.publish_guide()

    def exit_turn_needed(self, now):
        """短退后，若前进已被监督器明确拦停，就不再等 0.8 秒位移超时。"""
        return (self.retreat is not None and self.retreat.used_at is not None
                and self.guide_status == "CLEARANCE_EXIT" and self.alignment is None
                and self.goal_active and self.submitted_controller == "FollowPath"
                and abs(self.odom_twist[2]) <= .10
                and self.raw_velocity[0] > .0 and not any(self.filtered_velocity)
                and self.freshness(now) == State.READY)

    def update_recovery(self, now, cap):
        if self.recovery_reference:
            if self.alignment is None:
                self.recovery_reference = ()
                self.switch_alignment(None)
                return True
            reference_changed = not self.geometry or (self.geometry != self.recovery_reference
                                  and changed_in_front(self.recovery_reference, self.geometry, self.pose_xy))
            if reference_changed and self.geometry and self.visual_reference is not None:
                # 视觉每秒重发五次。远端随拍摄角改变时，只用近端方向决定是否撤销短对正。
                # 明确改向仍然让出控制。失效、失锁和停车由接收端立即撤销，不走此分支。
                error = guide_heading_error(np.asarray(self.geometry)[:, :2], self.pose_xy, self.pose_yaw)
                previous = self.alignment
                if getattr(self, "retreat", None) and self.retreat.used_at is not None:
                    # 退出方向本来就可能偏离上游路径。只比较两次上游近端切向，
                    # 避免把规划器自己选的绕行角误认成上游突然改向。
                    old = guide_heading_error(np.asarray(self.recovery_reference)[:, :2], self.pose_xy, self.pose_yaw)
                    if old is not None:
                        previous = self.pose_yaw+old
                reference_changed = error is None or abs(heading_change(previous, self.pose_yaw+error)) > .70
            # 恢复只要求当前航向对准。旋转时的轮轴漂移可能让临时目标的 XY 判定一直失败。
            aligned = (abs(heading_change(self.pose_yaw, self.alignment)) <= .06
                       and abs(self.odom_twist[2]) <= .10 and self.odom_speed <= .06
                       and self.freshness(now, check_commands=False) == State.READY)
            if self.goal_reached or reference_changed or aligned:
                self.recovery_reference = ()
                self.switch_alignment(None)
                return True
        # 平移受限且接近停稳时，只有明显的路径方向偏差才请求原地对正。
        if (self.alignment is not None or self.guide_path is None or self.odom_speed > .06
                or self.freshness(now, check_commands=False) != State.READY):
            return False
        detour = self.guide_status in ("DETOUR", "DETOUR_VISIBLE", "PASSAGE")
        if cap > .20 and self.guide_status != "CLEARANCE_EXIT":
            # 确认拦停的是当前平移指令所用的监控区。短对正只提交转向目标，
            # 实际出力仍需新一轮 DWB 规划、扫掠检查和相应监控回执。
            v = self.raw_velocity[0]
            # 停滞已由里程计判定，窄道内的最小正向采样也表示前进请求。
            if not detour or abs(self.odom_twist[2]) > .10 or v <= 0.:
                return False
            if passage_monitor_allowed(self.guide_status, self.odom_speed, v):
                sample, velocity = self.passage_filtered
            else:
                sample, velocity = self.filtered, self.filtered_velocity
            if any(velocity) or self.freshness(now, filtered=sample) != State.READY:
                return False
        points = np.asarray(path_geometry(self.guide_path))[:, :2]
        error = guide_heading_error(points, self.pose_xy, self.pose_yaw)
        threshold = .18 if detour or self.guide_status == "CLEARANCE_EXIT" else .45
        if error is None or abs(error) < threshold:
            return False
        turn_rate = math.copysign(self.velocity_limits[1], error)
        if rotation_is_blocked(self.map, self.pose_xy, self.pose_yaw, self.odom_twist[2], turn_rate):
            return False
        self.recovery_reference = self.geometry
        self.switch_alignment(self.pose_yaw+error)
        return True

    def switch_alignment(self, yaw):
        # 等待旧 action 终态后再发送新目标，让 Controller Server 重置进展计时。
        self.alignment = yaw
        self.goal_serial += 1
        self.reconcile_goal(False)
        self.clear_commands()
        self.guide_at = -math.inf
        self.guide_path = None
        if yaw is not None:
            self.guide_path = heading_path(self.clock.clock, self.pose_xy, self.pose_yaw, yaw)
            self.guide_status = "RECOVERY_ALIGNMENT"
        self.publish_guide()

    def publish_guide(self):
        self.guidance_pub.publish(self.guide_path or RosPath(header=Header(stamp=self.clock.clock, frame_id="odom")))

    def freshness(self, now, *, check_commands=True, filtered=None):
        filtered = (filtered if filtered is not None else self.filtered) if check_commands else Timed(input_time(self, now))
        ros_now = input_time(self)
        state = self.timeout.check(now, self.depth, self.odom, self.reference, filtered, ros_now=ros_now)
        if not self.is_fresh_stamp(self.depth_stamp, self.timeout.depth):
            return State.DEPTH_STALE
        if self.clock_rewound or not self.is_fresh_stamp(self.odom_stamp, self.timeout.odom):
            return State.ODOM_STALE
        if state != State.READY:
            return state
        if not self.odom_valid.valid or input_age(now, self.odom_valid.received, ros_now) > self.timeout.odom:
            return State.ODOM_INVALID
        if not self.is_fresh_stamp(self.obstacles_stamp, self.timeout.depth) or (
            input_age(now, self.obstacles.received, ros_now) > self.timeout.depth
        ):
            return State.DEPTH_STALE
        if not self.obstacles.valid:
            return State.DEPTH_INVALID
        if not self.is_fresh_stamp(self.reference_stamp, self.timeout.reference):
            return State.REFERENCE_STALE
        if check_commands and input_age(now, self.raw.received, ros_now) > self.timeout.command:
            return State.COMMAND_STALE
        if check_commands and not self.raw.valid:
            return State.COMMAND_INVALID
        # 最新点云可能先于对应的 TF 到达。等待配套 TF 时，可使用
        # 仍在深度时效内的上一组同步数据。
        for stamp, depth_frame, obstacles_frame, received in reversed(self.depth_pairs):
            if input_age(now, received, ros_now) > self.timeout.depth or not self.is_fresh_stamp(stamp, self.timeout.depth):
                break
            time = Time(nanoseconds=stamp)
            if all(self.tf_buffer.can_transform("odom", frame, time) for frame in {depth_frame, obstacles_frame}):
                return State.READY
        return State.TF_UNAVAILABLE

    def dynamic_clearance(self, now):
        if (self.map is None or self.pose_xy is None or not self.odom.valid
                or input_age(now, self.map_at, input_time(self)) > .60 or not self.is_fresh_stamp(self.map_stamp, .60)):
            return None, 0., None, State.DYNAMIC_MAP_UNAVAILABLE
        command = (self.raw_velocity if self.raw.valid
                   and input_age(now, self.raw.received, input_time(self)) <= self.timeout.command else (0., 0.))
        clearance, cap, reach, stop = braking_clearance(
            self.map, self.pose_xy, self.pose_yaw, self.odom_twist, command, self.velocity_limits[0],
            alignment=self.alignment is not None)
        return clearance, cap, reach, State.DYNAMIC_CLEARANCE_STOP if stop else State.READY

    def tick(self, *, retry_since=None, recheck=None):
        now = monotonic()
        ros_now = input_time(self)
        drive_ready = self.ready_after_fall(now)
        fresh_path = (drive_ready and self.reference.valid
                      and self.is_fresh_stamp(self.reference_stamp, self.timeout.reference))
        fresh_path = (fresh_path and input_age(now, self.reference.received, ros_now) <= self.timeout.reference
                      and not self.clock_rewound)
        lease = self.visual_reference
        paired = lease is None or lease.matched
        limits = self.velocity_limits
        if paired and lease is not None and fresh_path:
            limits = visual_velocity_limits(lease.speed_m_s, limits)
        speed_limit = limits[0] if lease is not None and paired and fresh_path else ""
        clearance = cap = stop_distance = ""
        dynamic_reason = State.READY
        track_motion = (fresh_path and paired and self.alignment is None and drive_ready)
        stalled = self.progress.stalled(ns(self.clock.clock)*1e-9, self.pose_xy if track_motion else None)
        if fresh_path:
            clearance, cap, stop_distance, dynamic_reason = self.dynamic_clearance(now)
            if self.guided and paired:
                if not self.recovery_reference:
                    self.update_guide(now, visual_speed=lease.speed_m_s if lease is not None else 0.)
                if (not self.reference_preplanned
                        and (lease is None or stalled or self.recovery_reference
                             or (dynamic_reason == State.READY and self.exit_turn_needed(now)))
                        and self.update_recovery(now, cap)):
                    clearance, cap, stop_distance, dynamic_reason = self.dynamic_clearance(now)
            guide_cap = .30 if self.guide_status == "CLEARANCE_EXIT" else limits[0]
            if self.guide_status == "PASSAGE":
                guide_cap = PASSAGE_SPEED_M_S
            limits = visual_velocity_limits(min(guide_cap, cap, limits[0]), self.velocity_limits) or (0., 0.)
        else:
            self.detour_guide = None
            if self.recovery_reference:
                self.recovery_reference = ()
                self.switch_alignment(None)
        requested_controller = reference_controller(self.alignment)
        ready = not (paired and fresh_path) or self.ready_for_controller(requested_controller)
        planned_speed = ""
        if ready and paired and fresh_path and limits[0] > 0.:
            planned_speed = limits[0]
            if self.alignment is None:
                commanded_speed = (self.raw_velocity[0] if self.raw.valid
                                   and input_age(now, self.raw.received, ros_now) <= self.timeout.command else 0.)
                planned_speed = min(planned_speed, planning_speed_cap(
                    clearance, cap, self.odom_speed, commanded_speed=commanded_speed))
            # 所有移动控制器共用百分比限速通道。新候选生成器只收紧线速度。
            self.publish_limit(planned_speed)
        if self.alignment is not None:
            limits = (0., limits[1])
        if ready and (paired or not fresh_path):
            refresh_speed = 0.
            if (dynamic_reason == State.READY and self.odom.valid and self.odom_valid.valid
                    and input_age(now, self.odom_valid.received, ros_now) <= self.timeout.odom
                    and self.is_fresh_stamp(self.odom_stamp, self.timeout.odom)):
                refresh_speed = limits[0]
            self.reconcile_goal(fresh_path, speed_limit_m_s=refresh_speed)
        rotating = uses_rotation_zone(self.raw_velocity, self.odom_speed)
        passage = passage_monitor_allowed(self.guide_status, self.odom_speed, self.raw_velocity[0])
        if rotating:
            filtered, filtered_velocity = self.rotation_filtered
        elif passage:
            filtered, filtered_velocity = self.passage_filtered
        else:
            filtered, filtered_velocity = self.filtered, self.filtered_velocity
        signal = self.freshness(now, filtered=filtered) if drive_ready else State.FALL_RECOVERY
        # 原始净空仍用于规划，放行确认只影响最终速度裁决。
        hold_stop = self.clearance_release.hold(
            self.map_stamp, min(self.depth_stamp, self.obstacles_stamp),
            trigger=(dynamic_reason == State.DYNAMIC_CLEARANCE_STOP and clearance is not None
                     and self.odom_speed >= 2.50),
            clear=fresh_path and paired and signal == State.READY and dynamic_reason == State.READY,
        )
        if signal == State.READY:
            if dynamic_reason != State.READY:
                signal = dynamic_reason
            elif hold_stop:
                signal = State.DYNAMIC_CLEARANCE_STOP
            elif recheck is not None and filtered is not recheck:
                signal = State.COMMAND_STALE
            elif not paired:
                signal = State.REFERENCE_LIMIT_PENDING
            elif (retry_since is not None and filtered_velocity == self.raw_velocity
                  and min(self.raw.received, filtered.received) <= retry_since):
                # 引导重算可能切换窄道和常规监控区。新选中的回执也必须晚于本次降限停车。
                signal = State.REFERENCE_LIMIT_PENDING
            elif not supported_velocity(self.raw_velocity, limits, measured_speed=self.odom_speed):
                signal = State.REFERENCE_LIMIT_EXCEEDED
        self.limit_retry = None
        if (signal == State.REFERENCE_LIMIT_EXCEEDED and lease is not None and self.goal_active
                and self.alignment is None and self.submitted_controller == "FollowPath"
                and 0. < limits[0] < self.raw_velocity[0] - 1e-6):
            self.limit_retry = (self.reference_stamp, input_time(self, now), limits[0])
        final = self.safe_velocity(signal, limits, filtered_velocity)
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
            elif any(filtered_velocity):
                reason = "COMMAND_MISMATCH"
            elif any(self.raw_velocity):
                reason = "COLLISION_MONITOR_STOP"
            elif self.alignment is not None and abs(heading_change(self.pose_yaw, self.alignment)) > .06:
                reason = "ALIGNMENT_BLOCKED"
            else:
                reason = "PLANNER_ZERO"
        elif signal == State.COMMAND_STALE:
            if self.goal_reached:
                reason = "GOAL_REACHED"
            elif self.goal_aborted:
                reason = "FOLLOW_PATH_ABORTED"

        if getattr(self, "retreat", None):
            # 仅重获目标后的连续对正请求可启动，原转向/前进指令仍由原监督链裁决。
            turn = self.raw_velocity[1]
            eligible = (fresh_path and paired and ready and not hold_stop and speed_limit != ""
                        and self.is_fresh_stamp(self.turn_seen, .25)
                        and speed_limit > 0. and self.goal_active and self.alignment is not None
                        and self.raw_velocity[0] == 0.
                        and abs(heading_change(self.pose_yaw, self.alignment)) > .1
                        and self.guide_status == "VISUAL_ALIGNMENT"
                        and self.map is not None and input_age(now, self.map_at, ros_now) <= .35
                        and self.is_fresh_stamp(self.map_stamp, .35)
                        and self.freshness(now, filtered=self.rotation_filtered[0]) == State.READY
                        and self.freshness(now, filtered=self.filtered) == State.READY)
            # 倒退期间 DWB 会按余速减小角速度。只在起步时要求强转向，
            # 之后用持续有效的原地对正目标判定需求，仍逐拍核验输入和监控回执。
            blocked = (abs(turn) > .1 and not any(final) and dynamic_reason == State.DYNAMIC_CLEARANCE_STOP
                       and not any(self.rotation_filtered[1]))
            if self.retreat.active and not eligible:
                self.get_logger().info(f"撤销短退 路径/配对/控制器/保持/目标/角速度 "
                    f"{fresh_path} {paired} {ready} {hold_stop} {self.goal_active} {turn:.2f} "
                    f"观测/地图年龄 {ns(self.clock.clock)/1e9-self.turn_seen/1e9:.3f} {input_age(now, self.map_at, ros_now):.3f} "
                    f"回执 {self.freshness(now, filtered=self.rotation_filtered[0])} {self.freshness(now, filtered=self.filtered)}")
            action = self.retreat.step(ns(self.clock.clock)/1e9, self.map, self.pose_xy, self.pose_yaw,
                                       self.odom_speed, self.odom_twist[2], turn, eligible, blocked, self.depth_stamp/1e9)
            if action:
                state, reason = "RECOVERING", action
                final = REVERSE if action == "SHORT_RETREAT" else (0., 0.)
                if action == "RETREAT_STOP":
                    self.guide_at = -math.inf
                    self.clear_commands()
        final = self.publish_motion(final, reason)
        if (BOARD_RUNTIME and reason == "COMMAND_MISMATCH" and recheck is None and not any(final)
                and self.raw_velocity[0] > 0. and self.raw.received > filtered.received
                and not rotating and not self.canceling and self.alignment is None
                and self.submitted_controller == "FollowPath"):
            self.monitor_retry = (self.raw, self.goal_serial, self.reference_stamp, False, passage)
        header = Header(stamp=self.clock.clock, frame_id="odom")
        valid = (state == "EXECUTING" and final == self.raw_velocity and self.selected is not None
                 and self.is_fresh_stamp(self.selected_stamp, self.timeout.command))
        self.trajectory_pub.publish(self.selected if valid else RosPath(header=header))
        candidates = -1
        if self.evaluation and self.is_fresh_stamp(ns(self.evaluation.header.stamp), self.timeout.command):
            candidates = len(self.evaluation.twists)
        fields = dict(state=state, reason=reason, reference_stamp_ns=self.reference_stamp,
                      trajectory_valid=str(valid).lower(), candidates=candidates, guidance=self.guide_status)
        if lease is not None:
            fields["visual_speed_limit_m_s"] = speed_limit
        collision_zone = "rotation" if rotating else ("passage" if passage else "forward")
        alignment_error = (heading_change(self.pose_yaw, self.alignment) if self.alignment is not None else "")
        fields.update(clearance_m=clearance, dynamic_speed_limit_m_s=cap, dynamic_stop_m=stop_distance,
                      collision_zone=collision_zone, alignment_error_rad=alignment_error,
                      planned_speed_limit_m_s=planned_speed)
        self.diagnostic_pub.publish(DiagnosticArray(header=header, status=[DiagnosticStatus(
            level=DiagnosticStatus.OK if state == "EXECUTING" else DiagnosticStatus.WARN,
            name="navigation", message=reason, hardware_id="mujoco",
            values=[KeyValue(key=k, value=str(v)) for k, v in fields.items()],
        )]))
        if reason != self.last_status:
            self.get_logger().info(f"{state}: {reason}")
            self.last_status = reason
        # Missing receipts are blank, distinct from an actual timeout. Preserve the
        # original command reason and safety-stop classification on the wire.
        timing = ()
        if self.visual_lockstep:
            ages = [input_age(now, sample.received, ros_now) if math.isfinite(sample.received) else ""
                    for sample in (self.reference, self.raw, filtered)]
            ages_aux = [input_age(now, sample.received, ros_now) if math.isfinite(sample.received) else ""
                        for sample in (self.depth, self.obstacles, self.odom, self.odom_valid)]
            timing = (self.reference.valid, *ages, self.goal_active, *ages_aux, "ros")
        self.log.writerow((ns(self.clock.clock)/1e9, now-self.wall_start, state, reason,
                           *self.raw_velocity, *filtered_velocity, *final, self.depth_stamp/1e9,
                           self.reference_stamp/1e9, candidates, (monotonic()-now)*1e3, self.guide_status,
                           now-self.depth_wall_at, now-self.obstacles_wall_at, self.obstacles_stamp/1e9,
                           speed_limit, self.odom_speed, clearance, cap, stop_distance, dynamic_reason.value,
                           collision_zone, alignment_error, self.submitted_controller if self.goal_active else "",
                           requested_controller, planned_speed, self.retreat.guard if self.retreat else "OFF", *timing))
        self.log_file.flush()

    def publish_motion(self, velocity, reason):
        if any(velocity):
            self.resume_after = None
        self.monitor_retry = None
        self.motion_sequence += 1
        command = navigation_command(self.clock.clock, self.motion_sequence, velocity, reason)
        self.motion_pub.publish(command)
        twist = Twist()
        twist.linear.x, twist.angular.z = command.speed_m_s, command.yaw_rate_rad_s
        self.velocity_pub.publish(twist)
        return command.speed_m_s, command.yaw_rate_rad_s

    def safe_velocity(self, signal, limits, filtered_velocity=None):
        if not self.goal_active:
            return 0., 0.
        filtered = self.filtered_velocity if filtered_velocity is None else filtered_velocity
        velocity = filter_velocity(signal, filtered, self.raw_velocity, limits, measured_speed=self.odom_speed)
        if self.alignment is None:
            return velocity
        error = heading_change(self.pose_yaw, self.alignment)
        if velocity[1]*error > 0. and abs(error) > .025:
            return 0., velocity[1]
        return 0., 0.


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--reference", choices=("fixed", "external", "visual", "external_limited"), default="fixed")
    parser.add_argument("--pace", choices=PACE_LIMITS, default="smoke")
    parser.add_argument("--nav-speed", type=float)
    parser.add_argument("--nav-yaw", type=float)
    parser.add_argument("--dwb-horizon", type=float, default=1.7)
    parser.add_argument("--visual-lockstep", action="store_true", help="Use ROS time for simulated inputs and commands")
    parser.add_argument("--log", type=Path, required=True)
    args = parser.parse_args(remove_ros_args()[1:])
    if args.visual_lockstep:
        if BOARD_RUNTIME:
            parser.error("板端实时导航禁止使用仿真锁步")
        session = os.environ.get("RK_FOLLOW_LOCKSTEP_SESSION", "")
        if (args.reference != "external_limited" or args.pace != "guided"
                or session != args.log.resolve().parent.parent.name
                or len(session) != 32 or any(c not in "0123456789abcdef" for c in session)
                or os.environ.get("RK_FOLLOW_FLOW_MODE") != "fix"
                or os.environ.get("RK_FOLLOW_LOCKSTEP") != "1"):
            parser.error("Visual lockstep requires the simulated follow session")
    if not math.isfinite(args.dwb_horizon) or args.dwb_horizon <= 0.:
        parser.error("DWB 预测时域必须为正数")
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stopping = False

    def stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    with args.log.open("w", newline="") as log:
        coordinator = LocalNavigation(args, log)
        try:
            if os.getenv("RK_CAMERAMAN_HIL") == "1":
                from hil_executor import spin_hil

                spin_hil(coordinator, lambda: stopping)
            else:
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
