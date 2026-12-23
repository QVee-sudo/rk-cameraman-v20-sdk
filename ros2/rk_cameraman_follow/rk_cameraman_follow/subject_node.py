"""主体运动跟拍。用原 follow_bridge 交接参考，保留 follow_planner 的启动参数。"""

import argparse
import json
import math
from pathlib import Path
import signal

import numpy as np
import rclpy
from builtin_interfaces.msg import Time as Stamp
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from rk_cameraman_interfaces.msg import VisualBearing

from .follow_node import FollowPlanner
from .perception.body_depth import BodyDepthInput
from .planning import follow_distance
from .planning.follow_intent import FollowMode, bearing_from_box
from .planning.subject_planner import SubjectPlanner
from .wire import nanos


class SubjectFollowPlanner(FollowPlanner):
    """复用原取帧节拍、模型请求、时效检查、关联、调距、发布和撤销。"""

    def __init__(self, args):
        super().__init__(args)
        # 基类的失联和恢复处理会调用同一个 controller.reset()。
        self.controller = SubjectPlanner(
            max_speed_m_s=self.cfg["max_speed_m_s"],
            max_yaw_rad_s=self.cfg["max_yaw_rad_s"],
            gimbal_limits_rad=tuple(self.cfg["gimbal_limits_rad"]),
            gimbal_rates_rad_s=tuple(self.cfg["gimbal_rates_rad_s"]),
        )
        self.depth_input = BodyDepthInput(self)
        self._pending_pair = self._active_pair = None
        self.view = dict(state="WAIT_INPUT", reason="awaiting-source", scheme="subject_motion")

    def recovery_state(self, message):
        previous = self.recovery_phase
        super().recovery_state(message)
        if self.recovery_phase != previous:
            self.depth_input.cache.clear()
            self._pending_pair = self._active_pair = None

    def _pair(self, capture):
        depth, status = self.depth_input.cache.sample(
            nanos(capture.header.stamp), self.capture_barrier, self.depth_input.pose
        )
        return capture, depth, status

    def capture(self, m):
        # 基类只保留一个候选。排队时即冻结深度与 TF，不在出队时重新取最新值。
        previous = self.pending
        super().capture(m)
        if self.pending is m and self.pending is not previous:
            self._pending_pair = self._pair(m)

    def start(self, m):
        # 空闲时基类在 capture 内直接调用 start，忙时在 tick 中启动候选。
        if self._pending_pair is None:
            self._active_pair = self._pair(m)
        else:
            self._active_pair, self._pending_pair = self._pending_pair, None
        super().start(m)

    def rgb_update(self, row):
        m = row["capture"]
        if (
            self.recovery_phase != "drive"
            or row["source_sim"] <= self.capture_barrier
            or self._active_pair is None  # 恢复切换前已在推理的旧帧
            or not m.state.valid
        ):
            self.previous_model_accepted = False
            return
        paired, depth, depth_status = self._active_pair
        if paired is not m or row["source_sim"] != nanos(m.header.stamp):
            raise ValueError("主体深度配对与视觉帧不一致")
        # 入队时已冻结的配对也必须晚于上次失锁，不能拿丢失期间的旧距离起步。
        if self.reacquisition and depth is not None and depth.stamp_ns <= self.reacquisition.depth_barrier:
            depth, depth_status = None, "recovery_depth_barrier"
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
                    if self.reacquisition:
                        self.reacquisition.anchor_rgb(row["source_sim"], bbox)
                    xyxy = clipped
                    center = ((clipped[0] + clipped[2]) * 0.5, (clipped[1] + clipped[3]) * 0.5)
        if center is None:
            # 真实框未通过裁界或关联时，下一拍不能提交这个候选。
            # 初始化和搜索中间态本来就没有框，保留它们各自的时效审查结果。
            if bbox is not None:
                self.previous_model_accepted = False
            bearing = bbox = None
        joints = dict(zip(m.state.joints.name, m.state.joints.position))
        angles = (joints["gimbal_yaw_joint"], joints["gimbal_pitch_joint"])
        twist = m.state.odometry.twist.twist
        stopped = math.hypot(twist.linear.x, twist.linear.y) <= 0.08 and abs(twist.angular.z) <= 0.10
        servo = self.servo.update(
            time_s, center, image_size, angles, target_bearing_rad=bearing, search_allowed=stopped
        )
        distance = self.get_parameter(follow_distance.FOLLOW_DISTANCE_PARAMETER).value
        decision = self.controller.update(
            stamp_ns=row["source_sim"],
            target_id=row["result"].get("selectionId") if xyxy is not None else None,
            bbox_xyxy=xyxy,
            image_size=image_size,
            rgb_k=tuple(m.camera_info.k),
            odom_from_optical=tuple(m.state.odom_from_optical),
            depth=depth,
            pose=pose,
            gimbal_rad=angles,
            servo_target_rad=servo.target_rad,
            follow_distance_m=distance,
        )
        intent = decision.intent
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
            obs.sight_rate_rad_s = decision.sight_rate_rad_s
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
        self.publish_rgb_gimbal(m, decision.gimbal_rad)
        self.publish_drive(pose, intent, row, twist.linear.x)
        aim = dict(
            source_sim=row["source_sim"],
            received_sim=self.sim,
            capture_id=m.capture_id,
            planner="subject_motion",
            subject=decision.diagnostics,
            body_depth_status=depth_status,
            body_depth_ns=depth.stamp_ns if depth else None,
            body_depth_frame=depth.frame_id if depth else None,
            body_depth_age_ms=(row["source_sim"] - depth.stamp_ns) / 1e6 if depth else None,
            measured_gimbal_rad=angles,
            target_gimbal_rad=decision.gimbal_rad,
            base_bearing_rad=bearing,
            odom_yaw_rad=yaw,
            image_size=image_size,
            bbox_center_px=center,
            mode=intent.mode.value,
            reason=intent.reason,
            intent_speed_m_s=intent.speed_m_s,
            intent_yaw_rad_s=intent.yaw_rate_rad_s,
            limited=any(
                abs(a) >= limit for a, limit in zip(decision.gimbal_rad, self.servo.angle_limits_rad)
            ),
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
        aim["target_box_scale"] = follow_distance.simulation_target_scale(distance)
        if self.reacquisition:
            aim["recovery"] = row["recovery"]
        self.aim_log.write(json.dumps(aim) + "\n")
        self.aim_log.flush()
        self.publish_view(m.rgb, bbox)
        self.view = dict(state=intent.mode.value, reason=intent.reason, scheme="subject_motion")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("config", "context", "out"):
        parser.add_argument("--" + key, type=Path, required=True)
    args = parser.parse_args(remove_ros_args()[1:])
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = SubjectFollowPlanner(args)
    done = False

    def stop(*_):
        nonlocal done
        done = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        while rclpy.ok() and not done:
            rclpy.spin_once(node, timeout_sec=0.01)
    finally:
        node.close()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
