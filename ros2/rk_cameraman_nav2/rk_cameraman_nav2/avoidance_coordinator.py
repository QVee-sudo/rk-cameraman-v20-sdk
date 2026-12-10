"""接收 ROS 参考路径，并独立检查最终速度指令。"""

import argparse
from collections import deque
import csv
import json
from .navigation_qos import pointcloud_qos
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
from .velocity_safety import (CONTROLLER_SPEED_TOPIC, GUIDED_STOP_HALF_WIDTH_M, InputTimeouts, PACE_LIMITS, State, Timed,
                             VisualReferenceLease, command_limits, dynamic_front_stop_m, filter_velocity,
                             observed_forward_clearance, speed_for_clearance, supported_velocity,
                             visual_velocity_limits)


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


def remaining_path_m(geometry, position):
    points = np.asarray(geometry)[:, :2]
    segments = np.diff(points, axis=0)
    lengths = np.linalg.norm(segments, axis=1)
    delta = position-points[:-1]
    along = np.clip(np.sum(delta*segments, axis=1)/np.maximum(lengths**2, 1e-12), 0., 1.)
    nearest = np.argmin(np.linalg.norm(delta-along[:, None]*segments, axis=1))
    return (1.-along[nearest])*lengths[nearest] + lengths[nearest+1:].sum()


def pose_yaw(pose):
    return 2*math.atan2(pose[5], pose[6])


def heading_change(start, goal):
    return math.remainder(goal-start, math.tau)


def alignment_yaw(geometry):
    """视觉的纯对正路径是同一点上的起始角和期望角。"""
    if len(geometry) == 2 and geometry[0][:2] == geometry[1][:2]:
        start, goal = map(pose_yaw, geometry)
        if .025 <= abs(heading_change(start, goal)) <= .70:
            return goal
    return None


class AvoidanceCoordinator(Node):
    def __init__(self, args, log):
        super().__init__("avoidance_coordinator")
        self.use_ros_time=getattr(args,'timing_mode','dual_clock')=='ros_time'
        if self.use_ros_time:
            from rclpy.parameter import Parameter
            self.set_parameters([Parameter('use_sim_time',value=True)])
        self.lockstep_navigation=getattr(args,'lockstep_execution',False)
        points_qos=pointcloud_qos(getattr(args,'navigation_reliable',False))
        self.reference_handoff = getattr(args, 'reference_handoff', False)
        self.timeout = InputTimeouts()
        self.velocity_limits = command_limits(args.pace, getattr(args, "nav_speed", None))
        self.dwb_horizon_s = args.dwb_horizon
        self.visual_reference = VisualReferenceLease() if args.reference == "visual" else None
        self.guided = args.pace == "guided"
        self.dynamic_stop = args.dynamic_stop
        # 交互路径可能在箱体侧面更新，绕行时要为完整的前向停车走廊
        # 留出空间，覆盖 DWB 车体轮廓以外的制动区域。
        self.guide_clearance = GUIDED_STOP_HALF_WIDTH_M + .12 if args.stop_corridor_clearance else .34
        self.fixed_segments = 134 if args.pace != "smoke" else 25
        self.clock = ClockMessage()
        self.clock_rewound = False
        self.wall_start = monotonic()
        self.log = csv.writer(log)
        self.log.writerow(("sim_s", "wall_s", "state", "reason", "v_raw", "w_raw",
                           "v_filtered", "w_filtered", "v_final", "w_final",
                           "depth_stamp_s", "reference_stamp_s", "candidates", "gate_ms", "guidance",
                           "depth_policy_age_s", "obstacle_policy_age_s", "obstacle_stamp_s",
                           "visual_speed_limit_m_s", "odom_speed_m_s", "clearance_m", "dynamic_speed_limit_m_s",
                           "dynamic_stop_m", "dynamic_reason"))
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
        self.alignment = None
        self.pose_yaw = self.odom_speed = 0.
        self.guide_status = "REFERENCE_CLEAR"
        self.guide_at = self.map_at = self.submitted_at = -math.inf
        self.map_stamp = 0
        self.guide_mode = None
        self.detour_side = 0.
        self.goal = self.pending = None
        self.goal_active = self.goal_reached = self.goal_aborted = False
        self.goal_serial = 0
        self.selected = None
        self.evaluation = None
        self.nav = ActionClient(self, FollowPath, "/follow_path")
        self.tf_buffer = Buffer(node=self) if self.use_ros_time else Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, qos=8) if self.guided else (
            TransformListener(self.tf_buffer, self))
        self.velocity_pub = self.create_publisher(Twist, "/cmd_vel", 1)
        self.diagnostic_pub = self.create_publisher(DiagnosticArray, "/avoidance/status", 5)
        self.trajectory_pub = self.create_publisher(RosPath, "/avoidance/selected_trajectory", 5)
        self.create_subscription(ClockMessage, "/clock", self.receive_clock, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self.receive_odom, qos_profile_sensor_data)
        self.create_subscription(Bool, "/avoidance/odometry_valid", self.receive_odom_valid, 1)
        self.create_subscription(PointCloud2, "/avoidance/depth/returns", self.receive_depth, points_qos)
        self.create_subscription(PointCloud2, "/avoidance/depth/obstacles", self.receive_obstacles,
                                 points_qos)
        self.create_subscription(RosPath, "/avoidance/reference_path", self.receive_path, 1)
        if self.visual_reference is not None or self.dynamic_stop:
            self.speed_limit_pub = self.create_publisher(SpeedLimit, CONTROLLER_SPEED_TOPIC, 1)
        if self.visual_reference is not None:
            self.create_subscription(SpeedLimit, "/avoidance/reference_speed_limit", self.receive_speed_limit, 1)
        self.create_subscription(Twist, "/avoidance/cmd_vel_raw", self.receive_raw, 1)
        self.create_subscription(Twist, "/avoidance/cmd_vel_filtered", self.receive_filtered, 1)
        self.create_subscription(RosPath, "/local_plan", self.receive_selected, 1)
        self.create_subscription(LocalPlanEvaluation, "/evaluation", self.receive_evaluation, 2)
        if self.guided:
            self.guidance_pub = self.create_publisher(RosPath, "/avoidance/guided_path", 1)
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(OccupancyGrid, "/local_costmap/costmap", self.receive_map, qos)
        self.control_clock = self.get_clock() if self.use_ros_time else Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1/20, self.tick, clock=self.control_clock)
        if args.reference == "fixed":
            self.reference_pub = self.create_publisher(RosPath, "/avoidance/reference_path", 1)
            self.create_timer(1/5, self.publish_fixed, clock=self.control_clock)

    def policy_now(self):
        return ns(self.clock.clock)/1e9 if self.use_ros_time else monotonic()

    def receive_clock(self, message):
        self.clock_rewound |= ns(message.clock) < ns(self.clock.clock)
        self.clock = message
        if self.lockstep_navigation:self.tick()

    def is_fresh_stamp(self, value, duration):
        age = (ns(self.clock.clock) - value) / 1e9
        return value > 0 and -.05 <= age <= duration

    def receive_odom(self, msg):
        tick = ns(msg.header.stamp)
        if tick > self.odom_stamp:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            self.odom = Timed(self.policy_now(), msg.header.frame_id == "odom"
                              and msg.child_frame_id == "base_footprint"
                              and all(map(math.isfinite, (p.x, p.y, q.z, q.w, msg.twist.twist.linear.x,
                                                         msg.twist.twist.linear.y, msg.twist.twist.angular.z))))
            self.odom_stamp = tick
            if self.odom.valid:
                self.pose_xy = (p.x, p.y)
                self.pose_yaw = 2*math.atan2(q.z, q.w)
                self.odom_speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)

    def receive_map(self, msg):
        if msg.header.frame_id == "odom" and msg.info.resolution > 0.:
            point = msg.info.origin.position
            cells = np.asarray(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
            self.map = Grid(cells, (point.x, point.y), msg.info.resolution)
            self.map_at = self.policy_now()
            self.map_stamp = ns(msg.header.stamp)

    def receive_odom_valid(self, msg):
        self.odom_valid = Timed(self.policy_now(), msg.data)

    def receive_depth(self, msg):
        tick = ns(msg.header.stamp)
        if tick > self.depth_stamp:
            self.depth = Timed(self.policy_now(), msg.width > 0 and bool(msg.header.frame_id))
            self.depth_stamp, self.depth_frame = tick, msg.header.frame_id
            self.record_depth_pair()

    def receive_obstacles(self, msg):
        tick = ns(msg.header.stamp)
        if tick > self.obstacles_stamp:
            self.obstacles = Timed(self.policy_now(), bool(msg.header.frame_id))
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
        self.raw = Timed(self.policy_now(), supported_velocity(self.raw_velocity, self.velocity_limits))
        self.raw_received_runtime_ns=__import__("time").monotonic_ns();self.raw_received_ros_ns=ns(self.clock.clock)
        if self.lockstep_navigation:self.tick()

    def receive_filtered(self, msg):
        self.filtered_velocity = velocity_pair(msg)
        self.filtered = Timed(self.policy_now(), supported_velocity(self.filtered_velocity, self.velocity_limits))
        self.filtered_received_runtime_ns=__import__("time").monotonic_ns();self.filtered_received_ros_ns=ns(self.clock.clock)
        if self.lockstep_navigation:self.tick()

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
        if self.visual_reference is not None:
            moving = geometry and any(item[:2] != geometry[0][:2] for item in geometry[1:])
            self.receive_visual_reference(value, path=(path, geometry)
                                          if moving or alignment_yaw(geometry) is not None else None)
            return
        if not geometry:
            self.reference = Timed(self.policy_now(), False)
            self.path, self.geometry = None, ()
        elif value > self.reference_stamp and self.is_fresh_stamp(value, self.timeout.reference):
            self.reference = Timed(self.policy_now())
            self.reference_stamp = value
            self.path, self.geometry = path, geometry

    def receive_speed_limit(self, msg):
        limits = (visual_velocity_limits(msg.speed_limit, self.velocity_limits)
                  if msg.header.frame_id == "odom" and not msg.percentage else None)
        self.receive_visual_reference(ns(msg.header.stamp), speed_m_s=limits[0] if limits else None)

    def receive_visual_reference(self, stamp, *, path=None, speed_m_s=None):
        if not self.is_fresh_stamp(stamp, self.timeout.reference):
            return
        lease = self.visual_reference
        now = self.policy_now()
        lease.receive(stamp, now, path=path, speed_m_s=speed_m_s)
        revocation = path is None and speed_m_s is None
        if revocation and (stamp > self.reference_stamp or (stamp == self.reference_stamp and self.reference.valid)):
            # 下一帧限速可能先于本帧空路径到达。撤销仍立即终止上一条已提交的路径。
            self.reference_stamp = stamp
            self.reference = Timed(now, False)
            self.path, self.geometry, self.guide_path = None, (), None
            self.alignment = None
            self.guide_at = -math.inf
            self.detour_side = 0.
            self.goal_serial += 1
            self.reconcile_goal(False)
            self.clear_commands()
            self.velocity_pub.publish(Twist())
        elif lease.matched and lease.stamp > self.reference_stamp:
            path, geometry = lease.path
            alignment = alignment_yaw(geometry)
            if (alignment is None) != (self.alignment is None):
                # 控制器类型切换时不沿用旧轨迹及其未处理的回调。
                self.goal_serial += 1
                self.reconcile_goal(False)
                self.clear_commands()
                self.guide_path = None
                self.guide_at = -math.inf
                self.detour_side = 0.
                self.velocity_pub.publish(Twist())
            self.reference_stamp = lease.stamp
            self.reference = Timed(lease.received)
            self.path, self.geometry, self.alignment = path, geometry, alignment
            if self.lockstep_navigation:self.guide_at=-math.inf

    def clear_commands(self):
        self.raw = Timed()
        self.filtered = Timed()
        self.raw_velocity = self.filtered_velocity = (0., 0.)
        self.selected = None

    def reconcile_goal(self, fresh_path, *, speed_limit_m_s=0.):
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
        elif self.pending is None and (geometry != self.submitted_geometry or (self.reference_handoff and getattr(self,'submitted_source_stamp',-1)!=self.reference_stamp)) and self.nav.server_is_ready():
            now = self.policy_now()
            if self.guided and self.submitted_geometry and self.guide_mode == self.guide_status and not self.reference_handoff:
                elapsed = now-self.submitted_at
                if elapsed < .40:
                    if (elapsed < .20 or speed_limit_m_s <= 1.45 or self.visual_reference is None
                            or self.alignment is not None or self.guide_status != "REFERENCE_CLEAR"
                            or self.pose_xy is None):
                        return
                    # 只提前提交已通过引导且能补足前视的路径，保留原路径形状和障碍检查。
                    # 额外预留 0.15 s 路程，以覆盖动作切换与下一次引导之间的行驶。
                    remaining = remaining_path_m(self.submitted_geometry, self.pose_xy)
                    if (remaining >= speed_limit_m_s*(self.dwb_horizon_s+.15)
                            or remaining_path_m(geometry, self.pose_xy)-remaining < .32):
                        return
                if self.alignment is not None:
                    previous_yaw = pose_yaw(self.submitted_geometry[-1])
                    changed = abs(heading_change(previous_yaw, self.alignment)) >= .09
                else:
                    changed = changed_in_front(self.submitted_geometry, geometry, self.pose_xy)
                if not self.goal_aborted and not changed:
                    return
            controller, checker = (("FollowPath", "goal_checker") if self.alignment is None
                                   else ("Align", "alignment_checker"))
            goal = FollowPath.Goal(path=path, controller_id=controller, goal_checker_id=checker)
            self.submitted_geometry = geometry
            self.submitted_at = now
            self.guide_mode = self.guide_status
            if not self.guided:
                self.goal_active = False
            self.goal_reached = self.goal_aborted = False
            self.goal_serial += 1
            serial = self.goal_serial
            if self.reference_handoff:
                source_stamp=self.reference_stamp;self.submitted_source_stamp=source_stamp
                self.pending=self.nav.send_goal_async(goal,feedback_callback=lambda msg,serial=serial,source_stamp=source_stamp:self.navigation_feedback(msg,serial,source_stamp))
                self.pending.add_done_callback(lambda task,serial=serial,source_stamp=source_stamp:self.accept_goal(task,serial,source_stamp))
            else:
                self.pending=self.nav.send_goal_async(goal)
                self.pending.add_done_callback(lambda task,serial=serial:self.accept_goal(task,serial))

    def navigation_feedback(self,msg,serial,source_stamp):
        if serial<getattr(self,'feedback_goal_serial',-1) or serial>self.goal_serial or serial in getattr(self,'finished_goal_serials',set()):return
        self.controller_feedback_active=True
        if getattr(self,'feedback_goal_serial',None)!=serial:
            self.feedback_goal_serial=serial;self.feedback_goal_source_stamp=source_stamp
            self.feedback_first_runtime_ns=__import__('time').monotonic_ns()
        if self.lockstep_navigation:self.tick()

    def accept_goal(self, task, serial, source_stamp=None):
        handle = task.result()
        self.pending = None
        if serial != self.goal_serial:
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self.submitted_geometry = ()
            return
        if (not self.reference.valid or self.policy_now()-self.reference.received > self.timeout.reference
                or self.clock_rewound or not self.submitted_geometry
                or (self.guided and self.guide_path is None)):
            handle.cancel_goal_async()
            return
        if self.visual_reference is not None and not self.goal_active:
            self.clear_commands()
        self.goal = handle
        self.goal_active = True
        if source_stamp is not None:self.active_goal_serial=serial;self.active_goal_source_stamp=source_stamp
        if self.lockstep_navigation:self.tick()
        self.get_logger().info("Controller Server accepted reference")
        handle.get_result_async().add_done_callback(lambda task: self.finish_goal(task, serial))

    def finish_goal(self, task, serial):
        if self.reference_handoff:
            self.finished_goal_serials=getattr(self,'finished_goal_serials',set());self.finished_goal_serials.add(serial)
            self.finished_goal_serials={s for s in self.finished_goal_serials if s>=self.goal_serial-64}
            if serial==getattr(self,'feedback_goal_serial',-1):self.controller_feedback_active=False
        if serial == self.goal_serial:
            self.goal_active = False
            status = task.result().status
            self.goal_reached = status == GoalStatus.STATUS_SUCCEEDED
            self.goal_aborted = status == GoalStatus.STATUS_ABORTED
        if self.lockstep_navigation:self.tick()

    def update_guide(self, now):
        if self.path is None or self.pose_xy is None or self.map is None or now-self.map_at > .60:
            self.guide_path = None
            self.guide_status = "MAP_UNAVAILABLE"
            return
        if self.alignment is not None:
            centered = math.dist(self.pose_xy, self.geometry[0][:2]) <= .09
            ready = centered and self.odom_speed <= .08
            self.guide_path = self.path if ready else None
            self.guide_status = "VISUAL_ALIGNMENT" if ready else "ALIGNMENT_WAIT_STOP"
            self.publish_guide()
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
        self.publish_guide()

    def publish_guide(self):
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
        # 最新点云可能先于对应的 TF 到达。等待配套 TF 时，可使用
        # 仍在深度时效内的上一组同步数据。
        for stamp, depth_frame, obstacles_frame, received in reversed(self.depth_pairs):
            if now-received > self.timeout.depth or not self.is_fresh_stamp(stamp, self.timeout.depth):
                break
            time = Time(nanoseconds=stamp)
            if all(self.tf_buffer.can_transform("odom", frame, time) for frame in {depth_frame, obstacles_frame}):
                return State.READY
        return State.TF_UNAVAILABLE

    def dynamic_clearance(self, now):
        if (self.map is None or self.pose_xy is None or not self.odom.valid
                or now-self.map_at > .60 or not self.is_fresh_stamp(self.map_stamp, .60)):
            return None, 0., State.DYNAMIC_MAP_UNAVAILABLE
        horizon = dynamic_front_stop_m(self.velocity_limits[0])+2*self.map.resolution
        clearance = observed_forward_clearance(self.map, self.pose_xy, self.pose_yaw, horizon)
        cap = math.floor(speed_for_clearance(clearance)*20+1e-6)/20
        stop = cap == 0. or clearance <= dynamic_front_stop_m(self.odom_speed)
        return clearance, cap, State.DYNAMIC_CLEARANCE_STOP if stop else State.READY

    def tick(self):
        performance_started=monotonic()
        now = self.policy_now()
        fresh_path = self.reference.valid and self.is_fresh_stamp(self.reference_stamp, self.timeout.reference)
        fresh_path = (fresh_path and now-self.reference.received <= self.timeout.reference
                      and not self.clock_rewound)
        lease = self.visual_reference
        paired = lease is None or lease.matched
        limits = self.velocity_limits
        if paired and lease is not None and fresh_path:
            limits = visual_velocity_limits(lease.speed_m_s, limits)
        speed_limit = limits[0] if lease is not None and paired and fresh_path else ""
        clearance = cap = stop_distance = ""
        dynamic_reason = State.READY
        if self.dynamic_stop and fresh_path and paired and self.alignment is None:
            clearance, cap, dynamic_reason = self.dynamic_clearance(now)
            stop_distance = dynamic_front_stop_m(max(self.odom_speed, self.raw_velocity[0]))
            limits = visual_velocity_limits(min(limits[0], cap), self.velocity_limits) or (0., 0.)
        if paired and fresh_path and (lease is not None or self.dynamic_stop) and limits[0] > 0.:
            # Humble 的绝对限速达到底层上限时不会重置先前的较低值，百分比模式可明确写回 100%。
            percent = 100.*(limits[0]/self.velocity_limits[0])
            self.speed_limit_pub.publish(SpeedLimit(header=self.path.header, percentage=True, speed_limit=percent))
        if self.alignment is not None:
            limits = (0., limits[1])
        if paired or not fresh_path:
            if self.guided and fresh_path:
                self.update_guide(now)
            refresh_speed = 0.
            if (dynamic_reason == State.READY and self.odom.valid and self.odom_valid.valid
                    and now-self.odom_valid.received <= self.timeout.odom
                    and self.is_fresh_stamp(self.odom_stamp, self.timeout.odom)):
                refresh_speed = limits[0]
            self.reconcile_goal(fresh_path, speed_limit_m_s=refresh_speed)
        signal = self.freshness(now)
        if signal == State.READY:
            if dynamic_reason != State.READY:
                signal = dynamic_reason
            elif not paired:
                signal = State.REFERENCE_LIMIT_PENDING
            elif (lease is not None or self.dynamic_stop) and not supported_velocity(self.raw_velocity, limits):
                signal = State.REFERENCE_LIMIT_EXCEEDED
        final = self.safe_velocity(signal, limits)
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
            elif self.alignment is not None and abs(heading_change(self.pose_yaw, self.alignment)) > .06:
                reason = "ALIGNMENT_BLOCKED"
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
        sensor_tf=False;tf_debug=[]
        if self.lockstep_navigation and self.depth_stamp==self.obstacles_stamp and self.depth.valid and self.obstacles.valid:
            for frame in {self.depth_frame,self.obstacles_frame}:
                tf_debug.append(self.tf_buffer.can_transform('odom',frame,Time(nanoseconds=self.depth_stamp),return_debug_tuple=True))
            sensor_tf=all(x[0] for x in tf_debug)
        fields = dict(depth_stamp_ns=self.depth_stamp,obstacles_stamp_ns=self.obstacles_stamp,sensor_tf_ready=sensor_tf,tf_debug=json.dumps(tf_debug),state=state, reason=reason, reference_stamp_ns=self.reference_stamp,
                      trajectory_valid=str(valid).lower(), candidates=candidates, guidance=self.guide_status)
        if lease is not None:
            fields["visual_speed_limit_m_s"] = speed_limit
        if self.dynamic_stop:
            fields.update(clearance_m=clearance, dynamic_speed_limit_m_s=cap, dynamic_stop_m=stop_distance)
        self.diagnostic_pub.publish(DiagnosticArray(header=header, status=[DiagnosticStatus(
            level=DiagnosticStatus.OK if state == "EXECUTING" else DiagnosticStatus.WARN,
            name="v20/avoidance", message=reason, hardware_id="mujoco",
            values=[KeyValue(key=k, value=str(v)) for k, v in fields.items()],
        )]))
        if reason != self.last_status:
            self.get_logger().info(f"{state}: {reason}")
            self.last_status = reason
        self.log.writerow((ns(self.clock.clock)/1e9, monotonic()-self.wall_start, state, reason,
                           *self.raw_velocity, *self.filtered_velocity, *final, self.depth_stamp/1e9,
                           self.reference_stamp/1e9, candidates, (monotonic()-performance_started)*1e3, self.guide_status,
                           now-self.depth.received, now-self.obstacles.received, self.obstacles_stamp/1e9,
                           speed_limit, self.odom_speed, clearance, cap, stop_distance,
                           dynamic_reason.value if self.dynamic_stop else ""))
        self.log_file.flush()

    def safe_velocity(self, signal, limits):
        if not self.goal_active:
            return 0., 0.
        velocity = filter_velocity(signal, self.filtered_velocity, self.raw_velocity, limits)
        if self.alignment is None:
            return velocity
        error = heading_change(self.pose_yaw, self.alignment)
        if velocity[1]*error > 0. and abs(error) > .025:
            return 0., velocity[1]
        return 0., 0.


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--reference", choices=("fixed", "external", "visual"), default="fixed")
    parser.add_argument("--pace", choices=PACE_LIMITS, default="smoke")
    parser.add_argument("--nav-speed", type=float)
    parser.add_argument("--dwb-horizon", type=float, default=1.7)
    parser.add_argument("--dynamic-stop", action="store_true")
    parser.add_argument("--stop-corridor-clearance", action="store_true")
    parser.add_argument("--log", type=Path, required=True)
    args = parser.parse_args(remove_ros_args()[1:])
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
