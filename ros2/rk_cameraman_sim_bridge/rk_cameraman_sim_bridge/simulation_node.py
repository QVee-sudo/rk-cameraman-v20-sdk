"""发布机身固定导航深度和估计里程计的 MuJoCo 适配节点。"""

import argparse
import csv
from dataclasses import replace
import json
import math
import os
from pathlib import Path
import signal
from tempfile import TemporaryDirectory
from time import monotonic, sleep
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped, Twist
from rk_cameraman_interfaces.msg import MotionCommand as MotionCommandMessage
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from rosgraph_msgs.msg import Clock
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, JointState, PointCloud2
from std_msgs.msg import Bool, Header, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from trajectory_msgs.msg import JointTrajectory

from rk_cameraman_sim import MotionCommand, Simulation
from rk_cameraman_sim.camera import CAMERA_HZ as VISUAL_HZ
from rk_cameraman_sim.control.recovery import UPRIGHT_Z, up_z
from rk_cameraman_sim.worlds import ASSETS, geom_options, world_path
from .depth_projection import (BASE_FROM_OPTICAL, CAMERA_POSITION, DEPTH_FRAME, DEPTH_HZ, HEIGHT,
                               WIDTH, DepthProjection, depth_intrinsics, point_cloud, stamp, transform)
from .person_controller import ManualPerson
from rk_cameraman_nav2.motion_command import MOTION_COMMAND_TOPIC
from .motion_command import NavigationCommandInput
from rk_cameraman_nav2.velocity_safety import InputTimeouts, PACE_LIMITS, command_limits, supported_velocity

GIMBAL_FRAME = "gimbal_rgb_optical"
GIMBAL_JOINTS = ("gimbal_yaw_joint", "gimbal_pitch_joint")
GIMBAL_COMMAND_MAX_AGE_NS = 350_000_000
RECOVERY_TOPIC = "simulation/recovery_state"
MANUAL_SCENES = ("follow-open", "follow-sight", "follow-box")
FOLLOW_SCENES = ("follow-room", *MANUAL_SCENES)


def read_person_route(path):
    route = json.loads(path.read_text(encoding="utf-8"))
    if (not isinstance(route, list) or len(route) < 2
            or any(not isinstance(point, list) or len(point) != 3
                   or any(type(value) not in (int, float) or not math.isfinite(value) for value in point)
                   for point in route)
            or route[0][0] != 0. or any(end[0] <= start[0] for start, end in zip(route, route[1:]))):
        raise ValueError("人物路线需要至少两个 [时间秒, x米, y米] 路点，时间从零开始并严格递增")
    return tuple(tuple(point) for point in route)


def _read_world_xml(path):
    root = ET.parse(path).getroot()
    # 展开相对引用时保留各 MJCF 文件的路径基准和原始数值精度。
    for element in root.iter():
        if "file" in element.attrib and element.tag != "include":
            element.set("file", str((path.parent / element.get("file")).resolve()))
    for parent in list(root.iter()):
        for include in parent.findall("include"):
            index = list(parent).index(include)
            contents = _read_world_xml((path.parent / include.attrib["file"]).resolve())
            parent.remove(include)
            for offset, child in enumerate(contents):
                parent.insert(index + offset, child)
    return root


def resolve_world(name, output):
    # setup.sh 使用可编辑安装，地图与 SDK 共用同一份网格，无需将网格再复制一遍。
    maps = ASSETS.parents[2] / "maps/mujoco"
    if name in ("big_spring_park", "big_spring_park_dense"):
        path = maps / "big_spring_park" / ("park.xml" if name == "big_spring_park" else "park_dense.xml")
    elif name == "courtyard":
        from runpy import run_path

        path = Path(output) / "courtyard.xml"
        run_path(str(maps / "courtyard/build.py"))["build"](path)
    else:
        return name
    if not path.is_file():
        raise FileNotFoundError(f"找不到仿真场景 {path}")
    return str(path)


def make_world(world, scene, directory, *, depth_size=(WIDTH, HEIGHT)):
    world = resolve_world(world, directory)
    path, _ = world_path(world)
    root = _read_world_xml(path)
    worldbody = root.find("worldbody")
    base = root.find(".//body[@name='base_link']")
    # 深度渲染仅隐藏机器人视觉网格，保留场景物体和带动画的人物。
    for geom in base.iter("geom"):
        if geom.get("group") == "2":
            geom.set("group", "4")
    optical = BASE_FROM_OPTICAL.as_matrix()
    xyaxes = np.r_[optical[:, 0], -optical[:, 1]]
    width, height = depth_size
    fx, _, cx, _, fy, cy, *_ = depth_intrinsics(width, height).ravel()
    # 单位传感器平面与像素内参等价，MuJoCo 主点使用相对于成像中心的偏移。
    principal_x = ((width-1)/2-cx)/width
    principal_y = (cy-(height-1)/2)/height
    ET.SubElement(base, "camera", name="navigation_depth",
                  pos=" ".join(map(str, CAMERA_POSITION)), xyaxes=" ".join(map(str, xyaxes)),
                  resolution=f"{width} {height}", sensorsize="1 1",
                  focal=f"{fx/width} {fy/height}", principal=f"{principal_x} {principal_y}")
    if scene in ("box", "follow-box"):
        ET.SubElement(worldbody, "geom", name="navigation_box", type="box", group="5",
                      pos="5.5 0 .30", size=".25 .30 .30", rgba=".75 .42 .20 1")
    elif scene == "wall":
        ET.SubElement(worldbody, "geom", name="navigation_wall", type="box", group="5",
                      pos="6 0 .35", size=".05 1 .35", rgba=".75 .42 .20 1")
    if scene in MANUAL_SCENES:
        for geom in worldbody.findall("geom"):
            if geom.get("name", "").startswith("room_"):
                worldbody.remove(geom)
        ground = worldbody.find("geom[@name='ground']")
        if ground is None or ground.get("type") != "box":
            raise ValueError(f"{scene} 需要 worldbody 中名为 ground 的长方体地面")
        ground.attrib.update(size="50 20 .05", pos="19 0 -.05")
        floor = root.find("./asset/material[@name='floor']")
        if floor is not None:
            floor.set("texrepeat", "80 32")
        if scene == "follow-sight":
            # 将整组 L2 几何绕 Z 轴旋转 90° 并平移，给起步中心线留出空间。
            frame = ET.SubElement(worldbody, "frame", pos="2.85 .75 0", quat="1 0 0 1")
            frame.extend(_read_world_xml(ASSETS/"worlds"/"l2_sight_geoms.xml"))
    generated = Path(directory) / "navigation.xml"
    ET.ElementTree(root).write(generated, encoding="utf-8")
    return generated


class NavigationDepth(DepthProjection):
    def __init__(self, sim, width=WIDTH, height=HEIGHT):
        super().__init__(getattr(sim, "depth_range", 2.50), getattr(sim, "pace", "smoke"),
                         getattr(sim, "nav_speed", None) or 0., width, height)
        backend = sim._backend
        self.data = backend.data
        gl = backend.model.vis.global_
        gl.offwidth = max(gl.offwidth, width)
        gl.offheight = max(gl.offheight, height)
        self.renderer = mujoco.Renderer(backend.model, height=height, width=width)
        self.renderer.enable_depth_rendering()
        self.options = geom_options()

    def render(self):
        self.renderer.update_scene(self.data, camera="navigation_depth", scene_option=self.options)
        return self.renderer.render()


class NavigationSimulation(Simulation):
    def __init__(self, world, pace, hil=None, *, recovery="off"):
        self.pace = pace
        recovery = recovery if hil is None else "off"
        self.recovery_enabled = recovery == "experimental"
        super().__init__(world=world, hil=hil, recovery=recovery)
        if self.pace != "smoke":
            self._configure_rated_track()
            self.reset()

    def _configure_control(self, profile_name, feedback, timeout_s, recovery):
        if self.pace != "smoke":
            profile_name = "track"
        super()._configure_control(profile_name, feedback, timeout_s, recovery)

    def reset(self):
        self._recovery_anchor = None
        return super().reset()

    def step(self, command=None):
        if not self.recovery_enabled:
            return super().step(command)
        before = self.observation
        axle_position = self._estimator.axle_position.copy()
        observation = super().step(command)
        if self.recovery_phase == "drive":
            self._recovery_anchor = None
            return observation
        if self._recovery_anchor is None:
            self._recovery_anchor = before.odometry, axle_position
            self._rolling_recovery = True
        anchor, start_axle = self._recovery_anchor
        # 对外始终暂停导航。内部仅在平面估计有效的轻微失衡期间保留轮速积分。
        # 一旦升级为倒地或起身，整段撤回到接管前，防止轮胎空转带入导航坐标。
        upright = up_z(observation) >= UPRIGHT_Z
        if self.recovery_phase not in ("balance", "neutral") or not observation.odometry_valid or not upright:
            self._rolling_recovery = False
        if not self._rolling_recovery:
            self._estimator.axle_position[:] = start_axle
        odometry = replace(anchor, time_s=observation.time_s, forward_speed_m_s=0.,
                           left_speed_m_s=0., yaw_rate_rad_s=0.)
        pose = replace(observation.base_in_odom,
                       position_m=(anchor.x_m, anchor.y_m, observation.base_in_odom.position_m[2]))
        self._observation = replace(observation, odometry=odometry, base_in_odom=pose, odometry_valid=False)
        return self._observation


class SimulationNode(Node):
    def __init__(self, sim, gimbal_rgb=False, navigation_commands=False, *, depth_size=(WIDTH, HEIGHT), visual_lockstep=False):
        super().__init__("simulation")
        self.sim = sim
        self.velocity_limits = command_limits(sim.pace, getattr(sim, "nav_speed", None),
                                              yaw_limit=getattr(sim, "nav_yaw", None))
        self.odom_stride = 2 if sim.pace == "guided" and self.velocity_limits[0] > 1.45 else 1
        self.depth = NavigationDepth(sim, *depth_size)
        self.clock_pub = self.create_publisher(Clock, "/clock", 10)
        self.odom_pub = self.create_publisher(Odometry, "odom", 5)
        self.valid_pub = self.create_publisher(Bool, "navigation/odometry_valid", 1)
        self.last_recovery_phase = None
        self._event_path = None
        self.recovery_pub = self.create_publisher(DiagnosticArray, RECOVERY_TOPIC, 10)
        self.return_pub = self.create_publisher(PointCloud2, "navigation/clearing_points", qos_profile_sensor_data)
        self.obstacle_pub = self.create_publisher(PointCloud2, "navigation/obstacle_points", qos_profile_sensor_data)
        self.image_pub = self.create_publisher(Image, "camera/depth/image_raw", qos_profile_sensor_data)
        self.camera_info = self.create_publisher(CameraInfo, "camera/depth/camera_info", qos_profile_sensor_data)
        if gimbal_rgb:
            gimbal_qos = 5 if visual_lockstep else qos_profile_sensor_data
            self.gimbal_image = self.create_publisher(Image, "gimbal/camera/image_raw", gimbal_qos)
            self.gimbal_info = self.create_publisher(CameraInfo, "gimbal/camera/camera_info", gimbal_qos)
            self.gimbal_joints = self.create_publisher(JointState, "gimbal/joint_states", gimbal_qos)
            self.create_subscription(JointTrajectory, "gimbal/command", self.receive_gimbal, 1)
        self.person_pub = None
        if isinstance(sim._person, ManualPerson):
            self.create_subscription(Twist, "simulation/person/cmd_vel", sim._person.receive, 1)
            self.person_pub = self.create_publisher(PoseStamped, "simulation/person/pose", qos_profile_sensor_data)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.static_tf.sendTransform(transform(Header(frame_id="base_link"), DEPTH_FRAME,
                                               CAMERA_POSITION, BASE_FROM_OPTICAL))
        self.command = MotionCommand()
        self.gimbal_target = None
        self.last_gimbal_stamp_ns = 0
        self.last_command = -math.inf
        self.received_at_s = 0.
        self.command_source = "timeout"
        self.command_timeout = InputTimeouts().command
        self.navigation = None
        if navigation_commands:
            self.navigation = NavigationCommandInput(self.velocity_limits, self.command_timeout,
                                                     visual_lockstep=visual_lockstep)
            self.create_subscription(MotionCommandMessage, MOTION_COMMAND_TOPIC, self.receive_motion, 10)
        else:
            self.create_subscription(Twist, "cmd_vel", self.receive_velocity, 1)

    def record_events(self, path):
        """人工验收时单独留存标记和接管时刻，不依赖 rosbag。"""
        self._event_path = path
        with path.open("w", newline="") as stream:
            csv.writer(stream).writerow(("sim_s", "marker", "phase", "odometry_valid", "tilt_deg", "reason"))
        self.create_subscription(String, "simulation/marker", self.record_marker, 10)

    def record_marker(self, msg):
        self._record_event(self.sim.observation, msg.data)

    def _record_event(self, observation, marker=""):
        if self._event_path is None:
            return
        tilt = math.degrees(math.acos(max(-1., min(1., up_z(observation)))))
        with self._event_path.open("a", newline="") as stream:
            csv.writer(stream).writerow((observation.time_s, marker, self.sim.recovery_phase,
                                        int(observation.odometry_valid), tilt, self.sim.recovery_reason or ""))

    def receive_velocity(self, msg):
        velocity = msg.linear.x, msg.angular.z
        valid = supported_velocity(velocity, self.velocity_limits)
        self.command = MotionCommand(*velocity) if valid else MotionCommand()
        self.command_source = "cmd_vel" if valid else "invalid"
        self.last_command = monotonic()
        self.received_at_s = self.sim.time_s

    def receive_motion(self, message):
        if self.sim.recovery_enabled and self.sim.recovery_phase != "drive":
            return
        if self.navigation.receive(message, self.sim.time_s, monotonic()):
            self.command_source = message.reason
            self.received_at_s = self.sim.time_s

    def receive_gimbal(self, msg):
        if self.sim.recovery_enabled and self.sim.recovery_phase != "drive":
            return
        time = msg.header.stamp
        timestamp = time.sec*10**9 + time.nanosec
        now = round(self.sim.time_s*1e9)
        if (timestamp <= self.last_gimbal_stamp_ns
                or not 0 <= now-timestamp <= GIMBAL_COMMAND_MAX_AGE_NS
                or len(msg.joint_names) != len(GIMBAL_JOINTS) or set(msg.joint_names) != set(GIMBAL_JOINTS)
                or len(msg.points) != 1):
            return
        point = msg.points[0]
        if (len(point.positions) != len(GIMBAL_JOINTS) or not all(map(math.isfinite, point.positions))
                or point.velocities or point.accelerations or point.effort
                or point.time_from_start.sec or point.time_from_start.nanosec):
            return
        positions = dict(zip(msg.joint_names, point.positions))
        self.gimbal_target = tuple(positions[name] for name in GIMBAL_JOINTS)
        self.last_gimbal_stamp_ns = timestamp

    def motion_command(self):
        if self.navigation is not None:
            self.command = self.navigation.current(self.sim.time_s, monotonic())
            if self.command is self.navigation.invalid:
                self.command_source = "timeout"
        elif monotonic() - self.last_command > self.command_timeout:
            self.command = MotionCommand()
            self.command_source = "timeout"
        if self.last_gimbal_stamp_ns > round(self.sim.time_s*1e9):
            self.gimbal_target = None
            self.last_gimbal_stamp_ns = 0
        command = self.command
        if self.gimbal_target is not None:
            yaw, pitch = self.gimbal_target
            command = replace(command, gimbal_yaw_rad=yaw, gimbal_pitch_rad=pitch)
        return command

    def publish_recovery_state(self, phase_before, observation):
        phase = self.sim.recovery_phase
        if phase == self.last_recovery_phase:
            return False
        self.last_recovery_phase = phase
        self._record_event(observation)
        if phase != "drive" or phase_before != "drive":
            if self.navigation is not None:
                self.navigation.invalidate_through(observation.time_s)
            self.command = MotionCommand(valid=False)
            self.last_command = -math.inf
            # neutral 保存了轻微失衡时的实测角。交还控制权后，等新时间戳的云台指令接续。
            if phase != "drive" or phase_before != "neutral":
                self.gimbal_target = self.sim._recovery.gimbal_hold
            self.last_gimbal_stamp_ns = round(observation.time_s*1e9)
        reason = self.sim.recovery_reason or ""
        level = {"drive": DiagnosticStatus.OK, "paused": DiagnosticStatus.ERROR}.get(phase, DiagnosticStatus.WARN)
        status = DiagnosticStatus(
            level=level, name="recovery", message=phase,
            values=[KeyValue(key="reason", value=reason),
                    KeyValue(key="attempts", value=str(self.sim._recovery.attempts))],
        )
        self.recovery_pub.publish(DiagnosticArray(header=Header(stamp=stamp(observation.time_s)), status=[status]))
        if phase != "drive":
            self.valid_pub.publish(Bool(data=False))
        if phase == "paused":
            self.get_logger().warning(f"起身中止：{reason}。关闭窗口或按 Ctrl+C 保存录包后重开本轮。")
        return True

    def step(self):
        before_s = self.sim.time_s
        phase = self.sim.recovery_phase
        if self.sim.recovery_enabled and phase != "drive":
            # 站稳后由桥发出带本拍时间戳的零速交接，导航按新的感知和参考重新放行。
            command = MotionCommand(stamp_s=before_s, source="recovery") if phase == "neutral" else None
        else:
            command = self.motion_command()
        observation = self.sim.step(command)
        phase_changed = False
        if self.sim.recovery_enabled:
            phase_changed = self.publish_recovery_state(phase, observation)
            if observation.time_s <= before_s:
                # 保持壁钟回调和窗口，暂停后停止重复发布同一时刻的仿真数据。
                return observation
        elif self.sim.recovery_phase == "paused":
            raise RuntimeError(f"硬件在环已暂停：{self.sim.recovery_reason}")
        # 60 Hz 的 TF 和里程计覆盖 10 Hz 深度与 15 Hz 云台图像的所有时间戳，
        # 并减少大范围仿真配置下的订阅端积压。
        if round(observation.time_s*self.sim.control_hz) % self.odom_stride:
            return observation
        header = Header(stamp=stamp(observation.time_s), frame_id="odom")
        self.clock_pub.publish(Clock(clock=header.stamp))
        if self.sim.recovery_enabled and not observation.odometry_valid:
            if not phase_changed:
                self.valid_pub.publish(Bool(data=False))
            return observation
        odometry = observation.odometry
        yaw = Rotation.from_euler("z", odometry.yaw_rad)
        orientation = Rotation.from_quat(np.roll(observation.base_in_odom.quaternion_wxyz, -1))
        footprint = transform(header, "base_footprint", (odometry.x_m, odometry.y_m, 0.), yaw)
        base = transform(Header(stamp=header.stamp, frame_id="base_footprint"), "base_link",
                         (0., 0., observation.base_in_odom.position_m[2]), yaw.inv() * orientation)
        self.tf.sendTransform([footprint, base])
        msg = Odometry(header=header, child_frame_id="base_footprint")
        msg.pose.pose.position.x, msg.pose.pose.position.y = odometry.x_m, odometry.y_m
        msg.pose.pose.orientation = footprint.transform.rotation
        msg.twist.twist.linear.x = odometry.forward_speed_m_s
        msg.twist.twist.linear.y = odometry.left_speed_m_s
        msg.twist.twist.angular.z = odometry.yaw_rate_rad_s
        self.odom_pub.publish(msg)
        self.valid_pub.publish(Bool(data=observation.odometry_valid))
        return observation

    def publish_depth(self, observation, frame=None):
        if self.sim.recovery_enabled and not observation.odometry_valid:
            return 0, 0
        depth = self.depth.render() if frame is None else frame
        image, returns, obstacles = self.depth.project(depth, observation)
        header = Header(stamp=stamp(observation.time_s), frame_id=DEPTH_FRAME)
        self.obstacle_pub.publish(point_cloud(header, obstacles))
        self.return_pub.publish(point_cloud(header, returns))
        height, width = image.shape
        if self.image_pub.get_subscription_count():
            self.image_pub.publish(Image(header=header, height=height, width=width, encoding="32FC1",
                                         is_bigendian=0, step=4*width, data=image.astype("<f4").tobytes()))
        if self.camera_info.get_subscription_count():
            intrinsics = self.depth.intrinsics
            self.camera_info.publish(CameraInfo(
                header=header, width=width, height=height, distortion_model="plumb_bob",
                d=[0.]*5, k=intrinsics.ravel(), r=np.eye(3).ravel(),
                p=np.column_stack((intrinsics, np.zeros(3))).ravel(),
            ))
        return len(returns), len(obstacles)

    def gimbal_stream_enabled(self, observation):
        # 相机与编码器可独立采样。导航仍需要有效里程计和恢复后的新点云。
        return (not self.sim.recovery_enabled or observation.odometry_valid
                or self.sim._recovery.gimbal_hold is not None)

    def publish_gimbal(self, frame=None):
        if frame is None:
            frame = self.sim.read_rgbd()
        if frame is None:
            raise RuntimeError("Choose a world containing the SDK gimbal camera")
        header = Header(stamp=stamp(frame.time_s), frame_id=GIMBAL_FRAME)
        mount = frame.base_from_optical
        self.tf.sendTransform(transform(Header(stamp=header.stamp, frame_id="base_link"), GIMBAL_FRAME,
                                       mount[:3, 3], Rotation.from_matrix(mount[:3, :3])))
        rgb = frame.rgb
        height, width = rgb.shape[:2]
        self.gimbal_info.publish(CameraInfo(header=header, width=width, height=height,
                                           k=frame.intrinsics.reshape(-1)))
        observation = self.sim.observation
        # HIL 步进返回渲染时刻的编码器读数。缓存图像和观测不一致时不补发反馈。
        if observation.time_s == frame.time_s:
            joints = {joint.name: joint for joint in observation.joints}
            self.gimbal_joints.publish(JointState(
                header=Header(stamp=header.stamp), name=list(GIMBAL_JOINTS),
                position=[joints[name].position_rad for name in GIMBAL_JOINTS],
                velocity=[joints[name].velocity_rad_s for name in GIMBAL_JOINTS],
            ))
        self.gimbal_image.publish(Image(header=header, height=height, width=width,
                                        encoding="rgb8", step=3*width, data=rgb.tobytes()))
        return frame

    def publish_person_pose(self, time_s, person):
        if self.person_pub is not None:
            msg = PoseStamped(header=Header(stamp=stamp(time_s), frame_id="world"))
            msg.pose.position.x, msg.pose.position.y = person.x_m, person.y_m
            msg.pose.orientation.z = math.sin(person.yaw_rad/2)
            msg.pose.orientation.w = math.cos(person.yaw_rad/2)
            self.person_pub.publish(msg)


def poll_inputs(bridge):
    """限制每拍回调次数，避免绘制轨迹时导航消息在接收队列里过期。"""
    nav = bridge.navigation
    if nav is None:
        rclpy.spin_once(bridge, timeout_sec=0.)
        return
    before = nav.order
    for _ in range(4):
        rclpy.spin_once(bridge, timeout_sec=0.)
        # 每拍只接受一条新指令，停车必须先实际生效，不能被队中下一条前进指令覆盖。
        if nav.order != before:
            break


def main(argv=None, *, node_type=SimulationNode, viewer_type=None, depth_size=(WIDTH, HEIGHT)):
    parser = argparse.ArgumentParser()
    parser.add_argument("--world", default="flat")
    parser.add_argument("--pace", choices=PACE_LIMITS, default="smoke")
    parser.add_argument("--nav-speed", type=float)
    parser.add_argument("--nav-yaw", type=float)
    parser.add_argument("--depth-range", type=float, default=2.50)
    parser.add_argument("--scene", choices=("flat", "wall", "box", *FOLLOW_SCENES), default="box")
    person_mode = parser.add_mutually_exclusive_group()
    person_mode.add_argument("--person-route", type=Path)
    person_mode.add_argument("--manual-person", action="store_true")
    parser.add_argument("--hil", help="硬件在环配置文件或 loopback")
    parser.add_argument("--command-source", choices=("twist", "navigation"), default="twist",
                        help="独立使用 Twist，或接收导航最终裁决")
    parser.add_argument("--gimbal-rgb", action="store_true")
    parser.add_argument("--visual-lockstep", action="store_true")
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument("--log", type=Path, required=True)
    args = parser.parse_args(remove_ros_args(args=argv)[1:])
    if args.visual_lockstep:
        if (args.hil or args.command_source != "navigation" or args.manual_person
                or not args.gimbal_rgb or not args.person_route or args.scene != "follow-room"
                or args.pace != "guided"):
            parser.error("Lockstep requires a scripted follow-room simulation, no HIL")
        # Only explicit lockstep requires the follow package.
        from .visual_lockstep import ExposureBarrier, horizon_ns
        session = args.log.resolve().parent.parent.name
        try:
            horizon = horizon_ns(session, os.environ.get("RK_FOLLOW_LOCKSTEP_SECONDS", "26"))
        except ValueError as exc:
            parser.error(str(exc))
    if args.manual_person and args.scene not in FOLLOW_SCENES:
        parser.error("--manual-person 需要跟拍场景")
    rclpy.init(args=argv, signal_handler_options=SignalHandlerOptions.NO)
    stopping = False

    def stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    with (TemporaryDirectory(prefix="v20-nav-") as directory, args.log.open("w", newline="") as log,
          args.log.with_name("stop-edges.csv").open("w", newline="") as stop_log):
        world = make_world(args.world, args.scene, directory, depth_size=depth_size)
        recovery = "experimental" if args.manual_person and args.command_source == "navigation" else "off"
        with NavigationSimulation(world, args.pace, hil=args.hil, recovery=recovery) as sim:
            if args.manual_person:
                if sim._person is None:
                    raise ValueError("人物遥控需要场景包含 SDK 人物")
                model, data = sim._person.model, sim._person.data
                start = model.body("follow_person").pos[:2] if args.scene == "follow-room" else (2.85, 0.)
                sim._person = ManualPerson(model, data, start_xy=start)
                sim.reset()
            elif args.person_route:
                if sim._person is None:
                    raise ValueError("人物路线需要场景包含 SDK 人物")
                sim._person.route = read_person_route(args.person_route)
                sim.reset()
            sim.nav_speed, sim.nav_yaw, sim.depth_range = args.nav_speed, args.nav_yaw, args.depth_range
            bridge = node_type(sim, args.gimbal_rgb, navigation_commands=args.command_source == "navigation",
                               depth_size=depth_size, visual_lockstep=args.visual_lockstep)
            if args.manual_person:
                bridge.record_events(args.log.with_name("events.csv"))
            barrier = None
            completed_horizon = False
            log_rows = csv.writer(log)
            stops = csv.writer(stop_log)
            stops.writerow(("received_s", "applied_s", "source", "planned_brake",
                            "prev_v_cmd", "prev_w_cmd", "v_truth_at_first_step", "x_truth_m", "y_truth_m",
                            "command_stamp_age_s", "command_receipt_age_s"))
            log_rows.writerow(("sim_s", "wall_s", "v_cmd", "w_cmd", "v_odom", "w_odom",
                               "x_odom", "y_odom", "x_truth", "y_truth", "v_truth",
                               "room_contacts", "returns", "obstacles", "depth_ms",
                               "person_x_truth", "person_y_truth", "person_contacts", "person_clearance_m",
                               "person_odom_x_truth", "person_odom_y_truth", "odometry_valid",
                               "base_odom_x_truth", "base_odom_y_truth"))
            period = 1 / sim.control_hz
            next_depth = 1 / DEPTH_HZ
            previous = MotionCommand()
            viewer = None
            try:
                if args.visual_lockstep:
                    barrier = ExposureBarrier(bridge, session, lambda: stopping)
                started = deadline = monotonic()
                if args.viewer:
                    from .viewer.simulation_viewer import SimulationViewer
                    viewer = (viewer_type or SimulationViewer)(bridge, args.manual_person)
                show_pose = bridge.person_pub is not None
                next_visual = 1 / VISUAL_HZ if args.gimbal_rgb or show_pose or viewer is not None else math.inf
                while rclpy.ok() and not stopping and (viewer is None or viewer.is_running()):
                    poll_inputs(bridge)
                    depth_frame = gimbal_frame = truth_at_capture = None
                    capture_ms = 0.
                    if args.hil:
                        # 板端回包对应物理推进前的 IMU 与编码器时刻，同拍采集图像。
                        capture_time = sim.time_s + 1e-7
                        if capture_time >= next_depth:
                            capture_started = monotonic()
                            depth_frame = bridge.depth.render()
                            capture_ms = (monotonic()-capture_started)*1e3
                        if capture_time >= next_visual and args.gimbal_rgb:
                            gimbal_frame = sim.read_rgbd()
                        if capture_time >= next_depth or (show_pose and capture_time >= next_visual):
                            truth_at_capture = sim.truth()
                    before_s = sim.time_s
                    if barrier is not None and barrier.gate.pending:
                        raise RuntimeError("cannot advance physics without receipt")
                    observation = bridge.step()
                    if sim.recovery_enabled and sim.recovery_phase == "paused" and observation.time_s <= before_s:
                        if viewer is not None:
                            viewer.present(observation, None)
                        sleep(period)
                        deadline = monotonic()
                        continue
                    command = observation.command
                    if ((previous.speed_m_s or previous.yaw_rate_rad_s)
                            and not (command.speed_m_s or command.yaw_rate_rad_s)):
                        truth = sim.truth()
                        ages = bridge.navigation.command_ages_s if bridge.navigation is not None else ("", "")
                        stops.writerow((bridge.received_at_s, observation.time_s, bridge.command_source,
                                        "" if args.hil else int(sim._controller.brake._plan is not None),
                                        previous.speed_m_s, previous.yaw_rate_rad_s,
                                        truth.axle_forward_speed_m_s, *truth.axle_world_m[:2], *ages))
                        stop_log.flush()
                    previous = command
                    depth_due = observation.time_s + 1e-7 >= next_depth
                    visual_due = observation.time_s + 1e-7 >= next_visual
                    if depth_due:
                        next_depth += 1 / DEPTH_HZ
                        capture_started = monotonic()
                        count = bridge.publish_depth(observation, depth_frame)
                        capture_ms += (monotonic()-capture_started)*1e3
                    if visual_due:
                        next_visual += 1 / VISUAL_HZ
                        if not bridge.gimbal_stream_enabled(observation):
                            gimbal_frame = None
                        elif args.gimbal_rgb:
                            gimbal_frame = bridge.publish_gimbal(gimbal_frame)
                            if barrier is not None:
                                barrier.wait(round(gimbal_frame.time_s * 1e9))
                        elif viewer is not None:
                            gimbal_frame = sim.read_rgbd()
                    if depth_due or (visual_due and show_pose):
                        # 机器人真值状态和接触数据只用于显示和评测。
                        truth = sim.truth() if truth_at_capture is None else truth_at_capture
                    if visual_due and show_pose:
                        bridge.publish_person_pose(observation.time_s, truth.person)
                    if visual_due and viewer is not None:
                        viewer.present(observation, gimbal_frame)
                    if depth_due:
                        odom = observation.odometry
                        person_xy = (truth.person.x_m, truth.person.y_m) if truth.person else ("", "")
                        person_odom = ("", "")
                        if truth.person:
                            dx, dy = np.asarray(person_xy)-sim._origin_xy
                            person_odom = sim._odom_from_initial.apply((dx, dy, 0.))[:2]
                        # /odom 的参考点是基座。与轮轴真值分列，避免将倾斜造成的偏移算成漂移。
                        base_xy = np.asarray(truth.state.base.world_position_m[:2])-sim._origin_xy
                        base_odom = sim._odom_from_initial.apply((*base_xy, 0.))[:2]
                        log_rows.writerow((observation.time_s, monotonic()-started, bridge.command.speed_m_s,
                                           bridge.command.yaw_rate_rad_s, odom.forward_speed_m_s,
                                           odom.yaw_rate_rad_s, odom.x_m, odom.y_m,
                                           *truth.axle_world_m[:2], truth.axle_forward_speed_m_s,
                                           truth.room_contacts, *count, capture_ms, *person_xy,
                                           truth.person_contacts, truth.person_clearance_m, *person_odom,
                                           int(observation.odometry_valid), *base_odom))
                        log.flush()
                    if barrier is not None and round(observation.time_s * 1e9) >= horizon:
                        barrier.finish(horizon)
                        completed_horizon = True
                        break
                    deadline += period
                    delay = deadline-monotonic()
                    if delay > 0.:
                        sleep(delay)
                    elif delay < -2*period:
                        deadline = monotonic()
            except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
                pass
            finally:
                if barrier is not None:
                    barrier.close()
                if viewer is not None:
                    viewer.close()
                bridge.depth.renderer.close()
                bridge.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    if args.visual_lockstep and not completed_horizon:
        raise RuntimeError("functional simulation stopped before its ROS horizon")


if __name__ == "__main__":
    main()
