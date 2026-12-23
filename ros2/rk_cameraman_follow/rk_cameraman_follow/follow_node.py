"""湖滨二维图像伺服。跟随器只发布参考和云台目标，底盘速度由局部导航决定。"""

import argparse
import json
import math
import os
import signal
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import rclpy
from builtin_interfaces.msg import Time as Stamp
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from rk_cameraman_follow_interfaces.msg import (
    CaptureSample,
    MotionReference,
    StateSample,
)
from rk_cameraman_interfaces.msg import VisualBearing
from rk_cameraman_interfaces.srv import FollowDistance
from rosgraph_msgs.msg import Clock as RosClock
from sensor_msgs.msg import Image
from std_msgs.msg import Header, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .configuration import config_id, load_profile
from .gimbal.bearing_recovery import BearingRecovery, BearingServo
from .gimbal.visual_servo import GimbalServo
from .perception.client import process_capture
from .perception.recovery_policy import configured_mode
from .planning import follow_distance
from .planning.follow_intent import (
    FollowIntentController,
    FollowIntentSettings,
    FollowMode,
    bearing_from_box,
)
from .planning.reference_path import ReferencePathSettings, build_reference_path
from .reference_policy import digest, ns, observation_fresh
from .vision_flow import Flow, TOPIC, OUTCOMES, receipt
from .wire import context_dict, nanos, reference_dict, reference_msg, stamp


def next_frame_due(sample, deadline, period):
    if deadline is None:
        return sample + period
    if sample < deadline - 1:
        return None
    # 保持绝对时基，从 15Hz 相机选取最接近 10Hz 处理节拍的后继帧。
    return deadline + ((sample + 1 - deadline) // period + 1) * period


def session_recovery(args, cfg, session):
    # Only warm_launch writes an enabled mode into the session's hashed profile.
    # The cold executables have no planner argument or model capability handshake.
    mode = configured_mode()
    if mode != cfg.get("recovery", "off"):
        raise ValueError("Follow recovery environment and session profile disagree")
    if mode != "off" and getattr(args, "planner", None) != "subject":
        raise ValueError("Recovery requires warm_launch planner:=subject")
    if mode == "magnetic" and os.getenv("RK_FOLLOW_SIM_MAGNETIC") != "1":
        raise ValueError("Magnetic recovery requires the simulation launch context")
    return BearingRecovery.from_env(session)


class FollowPlanner(Node):
    def __init__(self, args):
        super().__init__("follow_planner")
        self.cfg = load_profile(args.config)
        self.ctx = json.loads(args.context.read_text())
        if config_id(self.cfg) != self.ctx["config"]:
            raise ValueError("跟拍参数与会话摘要不一致")
        self.reacquisition = session_recovery(args, self.cfg, self.ctx["session"])
        self.previous_model_accepted = False
        self.flow = Flow("UPPER", self.ctx["session"])
        if self.flow.lockstep and not hasattr(args, "planner"):
            raise ValueError("Visual lockstep requires the warm simulation launcher")
        self.cfg["visual_lockstep"] = self.flow.lockstep
        self._await_clock = None
        self.flow_ack = self.create_publisher(String, TOPIC, 8) if self.flow.fixed else None
        self.sim = self.seq = self.model_index = self.dropped = 0
        self.last = self.state = self.future = self.pending = None
        self.last_capture_sim = -1
        self.stopped = False
        self.out = args.out
        (self.out / "public/rgb").mkdir(parents=True, exist_ok=True)
        self.log = (self.out / "REFERENCES.jsonl").open("x")
        self.vision_log = (self.out / "VISION.jsonl").open("x")
        self.aim_log = (self.out / "AIM.jsonl").open("x")
        self.pool = ThreadPoolExecutor(max_workers=1)
        angles = tuple(self.cfg["gimbal_limits_rad"])
        self.period_ns = round(1e9 / self.cfg["reference_hz"])
        self.controller = FollowIntentController(
            FollowIntentSettings(
                max_speed_m_s=self.cfg["max_speed_m_s"],
                max_yaw_rate_rad_s=self.cfg["max_yaw_rad_s"],
                target_height_fraction=self.cfg["target_height_fraction"],
                scale_metric=self.cfg["scale_metric"],
                loss_grace_s=0.20,
                confirmation_frames=3,
                early_alignment=True,
                pan_margin_rad=angles[0] - 0.02,
            )
        )
        # 一米每秒时仍能表达完整偏航需求，远距离预览沿用上轮的面积尺度标定。
        self.path_settings = ReferencePathSettings(
            max_curvature_rad_m=self.cfg["max_yaw_rad_s"] / 1.0,
            prediction_horizon_s=self.cfg["prediction_horizon_s"],
            fast_preview_start=0.28,
            fast_preview_span=0.08,
        )
        self.turn_seen = (
            self.create_publisher(Stamp, "follow/turn_seen", 1)
            if self.cfg["publish_turn_visibility"]
            else None
        )
        self.sight_pub = self.create_publisher(VisualBearing, "follow/bearing", 1)
        servo_type = BearingServo if self.reacquisition else GimbalServo
        self.servo = servo_type.tracking(
            center=(0.5, 0.42),
            loss_strategy=self.cfg["loss_strategy"],
            angle_limits_rad=angles,
            rate_limits_rad_s=tuple(self.cfg["gimbal_rates_rad_s"]),
        )

        self.declare_parameter(
            "minimum_follow_distance_m",
            follow_distance.SIM_SCALE_DISTANCE_M,
            ParameterDescriptor(read_only=True),
        )
        self.declare_parameter(
            follow_distance.FOLLOW_DISTANCE_PARAMETER,
            follow_distance.SIM_SCALE_DISTANCE_M / self.cfg["target_height_fraction"],
        )
        self.add_on_set_parameters_callback(self.validate_follow_distance)
        self.create_service(FollowDistance, "follow/distance", self.handle_distance)
        self.annotated = self.create_publisher(Image, "follow/tracking_image", qos_profile_sensor_data)
        self.tracking_status = self.create_publisher(DiagnosticArray, "follow/tracking_status", 1)
        self.refs = self.create_publisher(MotionReference, "follow/reference", 8)
        self.status = self.create_publisher(DiagnosticArray, "follow/status", 8)
        self.gimbal = self.create_publisher(JointTrajectory, "gimbal/command", 1)
        self.recovery_phase, self.capture_barrier = "drive", -1
        self.next_capture_sim = None
        self.last_track, self.last_route_mode, self.route_due = None, None, 0
        self.create_subscription(DiagnosticArray, "simulation/recovery_state", self.recovery_state, 8)
        self.create_subscription(RosClock, "/clock", self.clock_message, 10)
        self.create_subscription(StateSample, "follow/state", self.state_message, 32)
        if self.reacquisition and self.reacquisition.topic:
            self.create_subscription(String, self.reacquisition.topic, self.bearing_hint,
                                     qos_profile_sensor_data)
        self.create_subscription(CaptureSample, "follow/capture", self.receive_capture, 2)
        self.create_timer(1 / 60, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        (self.out / "planner.ready").touch()

    def clock_message(self, msg):
        value = nanos(msg.clock)
        if value < self.sim:
            self.stop("CLOCK_REWIND_NEW_CONTEXT_REQUIRED")
        self.sim = value
        if self._await_clock is not None and nanos(self._await_clock.header.stamp) <= value:
            pending, self._await_clock = self._await_clock, None
            self.capture(pending)

    def receive_capture(self, message):
        # DDS does not order publications from different topics. One exposure in flight.
        if self.flow.lockstep and nanos(message.header.stamp) > self.sim:
            if self._await_clock is not None:
                raise RuntimeError("overlapping lockstep exposures")
            self._await_clock = message
        else:
            self.capture(message)

    def bearing_hint(self, message):
        self.reacquisition.receive(message.data, self.sim, self.capture_barrier)

    def state_message(self, m):
        if context_dict(m.context) != self.ctx:
            return
        if self.state and m.sequence <= self.state.sequence:
            return
        self.state = m

    def recovery_state(self, message):
        state = next((state for state in message.status if state.name == "recovery"), None)
        if state is None or state.message == self.recovery_phase:
            return
        self.recovery_phase = state.message
        self.capture_barrier = max(self.sim, nanos(message.header.stamp))
        self.previous_model_accepted = False
        if self.reacquisition:
            self.reacquisition.clear(self.capture_barrier)
        self.pending = self.frame = self.last_track = self.last_route_mode = None
        self.controller.reset()
        self.servo.reset()
        if self.last and self.last["action"] == 0:
            self.stop("BASE_RECOVERY", terminal=False)

    def flow_event(self, event, m, **extra):
        stamp_ns = nanos(m.header.stamp)
        self.flow.write(event, stamp_ns, self.sim, capture_id=m.capture_id, **extra)
        if (self.flow_ack is not None and event in OUTCOMES and stamp_ns > 0
                and context_dict(m.context) == self.ctx):
            # Only the exposure is accounted for. No assertion about tracking or authority.
            self.flow_ack.publish(String(data=receipt(self.flow.session, stamp_ns, event)))

    def capture(self, m):
        self.flow_event("receive", m)
        if (
            context_dict(m.context) != self.ctx
            or self.stopped
            or self.recovery_phase != "drive"
            or not m.state.valid
        ):
            self.flow_event("reject", m, reason="context_or_state")
            return

        sample = nanos(m.header.stamp)
        if any(nanos(x.header.stamp) != sample for x in (m.rgb, m.camera_info, m.state)):
            self.flow_event("reject", m, reason="unaligned")
            return
        if sample <= max(self.capture_barrier, self.last_capture_sim):
            self.flow_event("reject", m, reason="old")
            return
        self.last_capture_sim = sample
        if self.future is None:
            self.start(m)
        else:
            # 推理忙时接收每张已同步的相机帧，只保留最新一张。
            # 控制实际启动频率，不在推理开始之前对候选帧进行两次抽样。
            if self.pending is not None:
                self.dropped += 1
                self.flow_event("replaced", self.pending)
            self.pending = m
            self.flow_event("queued", m)

    def start(self, m):
        sample = nanos(m.header.stamp)
        due = next_frame_due(sample, self.next_capture_sim, round(1e9 / self.cfg["rgb_2d_hz"]))
        if due is None:
            # 只在启动推理时限频，跳过的曝光也必须结束锁步等待。
            self.flow_event("rate", m)
            return
        self.next_capture_sim = due
        index = self.model_index
        self.flow_event("start", m, index=index)
        self.model_index += 1
        opts = {}
        if self.reacquisition:
            opts["recovery"] = self.reacquisition.request(
                m, index, nanos(m.header.stamp), self.sim, self.capture_barrier
            )
            opts["previous_accepted"] = self.previous_model_accepted
        self.future = self.pool.submit(
            process_capture, m, index, self.out, self.ctx["session"],
            self.cfg.get("keep_frames", False), **opts
        )
        self.previous_model_accepted = False

    def new_reference(self, points, source_sim, source_wall, gimbal, reason, speed=None, action=0):
        self.seq += 1
        now = time.monotonic_ns()
        issued = self.sim
        # 观测有效期由 tick 和接收端校验；已生成的路径拥有独立且有限的执行期限。
        # 不重新利用过期观测生成路径，执行侧持续进行深度、地图和碰撞检查。
        expires_sim = issued + ns(self.cfg["reference_sim_ms"])
        expires_wall = now + ns(self.cfg["reference_wall_ms"])
        if self.cfg.get("reference_lease_policy") != "execution_v1":
            expires_sim = min(expires_sim, source_sim + ns(self.cfg["observation_sim_ms"]))
            expires_wall = min(expires_wall, source_wall + ns(self.cfg["observation_wall_ms"]))
        r = dict(
            context=self.ctx,
            id=f"{self.ctx['boot']}/{self.seq}",
            sequence=self.seq,
            action=action,
            issued_sim=issued,
            source_sim=source_sim,
            expires_sim=expires_sim,
            issued_wall=now,
            source_wall=source_wall,
            expires_wall=expires_wall,
            core=[self.ctx["session"], self.seq, float(issued / 1e9)],
            path=[[float(v) for v in p] for p in points],
            speed_limit=float(self.cfg["max_speed_m_s"] if speed is None else speed),
            has_gimbal=gimbal is not None,
            gimbal=[float(v) for v in gimbal] if gimbal else [0.0, 0.0],
            reason=reason,
        )
        return r

    def publish(self, r):
        # 用实际传输的数据计算摘要，保留与执行回执相同的请求标识。
        r = reference_dict(reference_msg(r))
        self.refs.publish(reference_msg(r))
        self.log.write(
            json.dumps(dict(sim=self.sim, wall=time.monotonic_ns(), reference=r, hash=digest(r))) + "\n"
        )
        self.log.flush()
        self.last = r

    def stop(self, reason, terminal=True):
        if terminal and self.stopped:
            return
        r = self.new_reference(
            [], self.sim, time.monotonic_ns(), None, reason, action=2 if terminal else 1
        )
        self.publish(r)
        if terminal:
            self.stopped = True
            self.previous_model_accepted = False

    def associate(self, row, time_s, yaw, bearing):
        result = row["result"]
        score = result.get("rawScore")
        if (
            bearing is None
            or result.get("selectionId") != self.ctx["session"] + "/person"
            or result.get("state") != "tracked"
            or type(score) not in (int, float)
            or not math.isfinite(score)
            or score < self.cfg["min_track_score"]
        ):
            return False
        previous = self.last_track
        direction = math.remainder(yaw + bearing, math.tau)
        self.last_track = time_s, direction
        if previous:
            age = time_s - previous[0]
            if age > 0.20 + 1e-9:
                self.controller.reset()
            elif (
                abs(math.remainder(direction - previous[1], math.tau))
                > self.cfg["max_association_change_rad"]
            ):
                self.controller.reset()
                return False
        if self.reacquisition:
            self.reacquisition.remember(row["source_sim"], direction)
        return True

    def review_recovery(self, row, eligible):
        meta = self.reacquisition.review(row, eligible, self.sim)
        row["recovery"] = meta
        if not eligible or meta["reject"] == "OLD_ATTEMPT":
            return False
        if meta["reject"] is not None:
            row["bbox"] = None
        if meta["reset"]:
            # 只清上层状态。短间隔原始方位突跳门仍由 associate 执行。
            self.controller.reset()
            self.last_route_mode = None
            if self.last_track and row["source_sim"] / 1e9 - self.last_track[0] > .20 + 1e-9:
                self.last_track = None
        self.servo.timed_out = meta["servoTimeout"]
        self.servo.bearing_right = (
            meta["request"]["bearingRad"] if meta["hintLive"]
            and meta["phase"] in ("search", "pending")
            else None
        )
        return True

    def handle_distance(self, request, response):
        # 调距和 ROS 参数共用同一份设定及校验，GUI 无需知道跟拍节点名或标定公式。
        name = follow_distance.FOLLOW_DISTANCE_PARAMETER
        response.success = True
        if request.set_distance:
            result = self.set_parameters_atomically([Parameter(name, value=request.distance_m)])
            response.success = result.successful
            response.reason = result.reason
        response.distance_m = self.get_parameter(name).value
        response.minimum_distance_m = self.get_parameter("minimum_follow_distance_m").value
        return response

    def validate_follow_distance(self, parameters):
        for parameter in parameters:
            if parameter.name == follow_distance.FOLLOW_DISTANCE_PARAMETER:
                try:
                    if parameter.type_ != Parameter.Type.DOUBLE:
                        raise ValueError("期望跟随距离须为小数")
                    follow_distance.simulation_target_scale(parameter.value)
                except ValueError as error:
                    return SetParametersResult(successful=False, reason=str(error))
        return SetParametersResult(successful=True)

    def publish_rgb_gimbal(self, capture, angles):
        # 同一帧的时戳和限幅仍由仿真桥校验，底盘参考的撤销不改变云台发布。
        target = JointTrajectory(
            header=capture.header, joint_names=["gimbal_yaw_joint", "gimbal_pitch_joint"]
        )
        target.points = [JointTrajectoryPoint(positions=list(angles))]
        self.gimbal.publish(target)

    def publish_drive(self, pose, intent, row, forward_speed_m_s):
        if intent.reason == "TARGET_GAP":
            return
        reachable_speed = (
            max(0.0, forward_speed_m_s) + self.cfg["acceleration_m_s2"] * self.cfg["prediction_horizon_s"]
        )
        points = build_reference_path(
            pose, intent, self.path_settings, reachable_speed_m_s=reachable_speed
        )
        if not points:
            self.last_route_mode = None
            if self.last and self.last["action"] == 0:
                self.stop(intent.reason, terminal=False)
            return
        speed = (
            self.cfg["max_speed_m_s"]
            if intent.mode == FollowMode.TURN_ONLY
            else math.floor(intent.speed_m_s * 100 + 1e-9) / 100
        )
        if speed <= 0.0:
            if self.last and self.last["action"] == 0:
                self.stop(intent.reason, terminal=False)
            return
        due = next_frame_due(row["source_sim"], self.route_due, self.period_ns)
        if due is None and self.last_route_mode == intent.mode:
            return
        self.last_route_mode = intent.mode
        self.route_due = due or row["source_sim"] + self.period_ns
        self.publish(
            self.new_reference(
                points, row["source_sim"], row["source_wall"], None, intent.reason, speed=speed
            )
        )

    def rgb_update(self, row):
        m = row["capture"]
        if (
            self.recovery_phase != "drive"
            or row["source_sim"] <= self.capture_barrier
            or not m.state.valid
        ):
            return
        pose_msg = m.state.odometry.pose.pose
        q = pose_msg.orientation
        yaw = math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)
        pose = (pose_msg.position.x, pose_msg.position.y, yaw)
        image_size = (m.rgb.width, m.rgb.height)
        time_s = row["source_sim"] / 1e9
        bbox = row["bbox"]
        bearing = xyxy = center = None
        if bbox:
            x, y, width, height = bbox
            image_w, image_h = image_size
            clipped = (max(x, 0.0), max(y, 0.0), min(x + width, image_w), min(y + height, image_h))
            if clipped[0] < clipped[2] and clipped[1] < clipped[3]:
                world_from_optical = np.asarray(m.state.odom_from_optical).reshape(4, 4)
                cy, sy = math.cos(yaw), math.sin(yaw)
                base_from_optical = (
                    np.array([[cy, sy, 0], [-sy, cy, 0], [0, 0, 1]]) @ world_from_optical[:3, :3]
                )
                k = m.camera_info.k
                bearing = bearing_from_box(
                    clipped, (k[0], k[4], k[2], k[5]), base_from_optical, allow_side=True
                )
                if self.associate(row, time_s, yaw, bearing):
                    xyxy = clipped
                    center = ((clipped[0] + clipped[2]) * 0.5, (clipped[1] + clipped[3]) * 0.5)
        if center is None:
            bearing = bbox = None
        joints = dict(zip(m.state.joints.name, m.state.joints.position))
        angles = (joints["gimbal_yaw_joint"], joints["gimbal_pitch_joint"])
        twist = m.state.odometry.twist.twist
        stopped = math.hypot(twist.linear.x, twist.linear.y) <= 0.08 and abs(twist.angular.z) <= 0.10
        servo = self.servo.update(
            time_s, center, image_size, angles, target_bearing_rad=bearing, search_allowed=stopped
        )
        distance = self.get_parameter(follow_distance.FOLLOW_DISTANCE_PARAMETER).value
        self.controller.set_target_height_fraction(follow_distance.simulation_target_scale(distance))
        intent = self.controller.update_for_planner(
            time_s,
            xyxy,
            image_size,
            bearing,
            gimbal_yaw_rad=angles[0],
            measured_forward_speed_m_s=twist.linear.x,
            base_yaw_rad=yaw,
        )
        # 软评分与参考共用观测时刻。没有有效观测时不延长上次视线的有效期。
        obs = VisualBearing()
        obs.header.stamp = m.header.stamp
        obs.header.frame_id = "odom"
        if xyxy is not None and intent.mode == FollowMode.FOLLOW and intent.reason != "TARGET_GAP":
            # 由横向内参和框的实际角宽估算画面可用余量。使用较窄侧，避免偏心镜头高估视野。
            half_fov = math.atan2(min(k[2], image_w - k[2]), k[0])
            half_box = 0.5 * (math.atan2(xyxy[2] - k[2], k[0]) - math.atan2(xyxy[0] - k[2], k[0]))
            obs.valid = True
            obs.sight_yaw_rad = math.remainder(yaw + bearing, math.tau)
            obs.sight_rate_rad_s = self.controller.sight_rate_rad_s
            obs.gimbal_yaw_rad = float(angles[0])
            obs.gimbal_limit_rad = self.servo.angle_limits_rad[0]
            obs.gimbal_slew_rad_s = self.servo.rate_limits_rad_s[0]
            obs.frame_margin_rad = max(0.01, half_fov - half_box)
        if self.turn_seen:
            # 短退要求本帧确实见到了已确认的目标。丢失时立即撤销，不能沿用路径租约。
            visible = (
                xyxy is not None and intent.mode == FollowMode.TURN_ONLY and intent.reason != "TARGET_GAP"
            )
            self.turn_seen.publish(m.header.stamp if visible else Stamp())
        self.sight_pub.publish(obs)
        self.publish_rgb_gimbal(m, servo.target_rad)
        self.publish_drive(pose, intent, row, twist.linear.x)
        aim = dict(
            source_sim=row["source_sim"],
            received_sim=self.sim,
            measured_gimbal_rad=angles,
            target_gimbal_rad=servo.target_rad,
            base_bearing_rad=bearing,
            odom_yaw_rad=yaw,
            image_size=image_size,
            bbox_center_px=center,
            mode=intent.mode.value,
            reason=intent.reason,
            intent_speed_m_s=intent.speed_m_s,
            intent_yaw_rad_s=intent.yaw_rate_rad_s,
            limited=servo.limited,
            servo_state=servo.state,
            track_score=row["result"].get("rawScore"),
        )
        aim.update(
            relative_rate_rad_s=self.servo._relative_rate,
            sight_valid=obs.valid,
            sight_rate_rad_s=obs.sight_rate_rad_s,
            frame_margin_rad=obs.frame_margin_rad,
        )
        aim["follow_distance_m"] = distance
        aim["target_box_scale"] = self.controller.settings.target_height_fraction
        self.aim_log.write(json.dumps(aim) + "\n")
        self.aim_log.flush()
        self.publish_view(m.rgb, bbox)
        self.view = dict(state=intent.mode.value, reason=intent.reason, scheme="rgb_2d")

    def publish_view(self, image, bbox):
        import cv2

        if self.annotated.get_subscription_count():
            pixels = np.frombuffer(bytes(image.data), dtype=np.uint8).reshape(image.height, image.step)
            rgb = pixels[:, : 3 * image.width].reshape(image.height, image.width, 3).copy()
            center = (round(image.width * 0.50), round(image.height * 0.42))
            cv2.drawMarker(rgb, center, (255, 221, 93), cv2.MARKER_CROSS, 15, 1)
            if bbox:
                x, y, w, h = bbox
                cv2.rectangle(rgb, (round(x), round(y)), (round(x + w), round(y + h)), (75, 222, 149), 2)
            self.annotated.publish(
                Image(
                    header=image.header,
                    height=image.height,
                    width=image.width,
                    encoding="rgb8",
                    step=3 * image.width,
                    data=rgb.tobytes(),
                )
            )
        status = "TRACKING" if bbox else "LOST"
        self.tracking_status.publish(
            DiagnosticArray(
                header=image.header, status=[DiagnosticStatus(name="follow/tracking", message=status)]
            )
        )

    def tick(self):
        if self.future is not None and self.future.done():
            try:
                row = self.future.result()
                now = time.monotonic_ns()
                fresh = observation_fresh(
                    self.cfg, self.sim - row["source_sim"], now - row["source_wall"]
                )
                eligible = (
                    fresh
                    and not self.stopped
                    and self.recovery_phase == "drive"
                    and row["source_sim"] > self.capture_barrier
                )
                if self.reacquisition:
                    eligible = self.review_recovery(row, eligible)
                    meta = row["recovery"]
                    # A valid pending observation can support the next probe. It cannot
                    # authorize motion. Subject association can still veto this receipt.
                    self.previous_model_accepted = (
                        eligible and meta["reject"] in (None, "NO_CONFIRMED_BOX")
                        and (not meta["hintUsed"] or meta["hintLive"])
                    )
                self.vision_log.write(
                    json.dumps(
                        dict(
                            index=row["index"],
                            capture_id=row["capture"].capture_id,
                            source_sim=row["source_sim"],
                            source_wall=row["source_wall"],
                            received_wall=now,
                            fresh=fresh,
                            bbox=row["bbox"],
                            image=row["image"],
                            imageSHA=row["imageSHA"],
                            **({"recovery": row["recovery"]} if self.reacquisition else {}),
                        )
                    )
                    + "\n"
                )
                self.vision_log.flush()
                if eligible:
                    self.rgb_update(row)
                self.flow_event("done", row["capture"], fresh=fresh, eligible=eligible)
            except Exception as exc:
                reason = "MODEL_OR_ADAPTER_ERROR:" + str(exc)
                self.get_logger().error(reason)
                self.view = dict(state="STOPPED", reason=reason, scheme="rgb_2d")
                self.stop(reason)
                self.tracking_status.publish(
                    DiagnosticArray(
                        status=[DiagnosticStatus(name="follow/tracking", message="MODEL_ERROR")]
                    )
                )
            self.future = None
            if self.pending is not None and not self.stopped:
                m = self.pending
                self.pending = None
                self.start(m)

        view = getattr(self, "view", dict(state="WAIT_INPUT", reason="awaiting-source", scheme="rgb_2d"))
        self.status.publish(
            DiagnosticArray(
                header=Header(stamp=stamp(self.sim)),
                status=[
                    DiagnosticStatus(
                        name="follow/planning",
                        message=view["state"],
                        values=[KeyValue(key=k, value=str(v)) for k, v in view.items()],
                    )
                ],
            )
        )

    def close(self):
        if rclpy.ok():
            self.stop("APPLICATION_CLOSE")
        self.pool.shutdown(wait=True, cancel_futures=True)
        self.log.close()
        self.vision_log.close()
        self.aim_log.close()
        self.flow.close()
        self.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("config", "context", "out"):
        parser.add_argument("--" + key, type=Path, required=True)
    args = parser.parse_args(remove_ros_args()[1:])
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = FollowPlanner(args)
    done = False

    def stop(*_):
        nonlocal done
        done = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        if os.getenv("RK_CAMERAMAN_HIL") == "1":
            from hil_executor import spin_hil

            spin_hil(node, lambda: done)
        else:
            while rclpy.ok() and not done:
                rclpy.spin_once(node, timeout_sec=0.01)
    finally:
        node.close()
        rclpy.shutdown()
