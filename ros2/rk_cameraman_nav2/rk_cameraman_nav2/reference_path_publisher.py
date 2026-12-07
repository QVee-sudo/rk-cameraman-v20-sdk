"""Send a straight odom-frame reference path to the V20 Nav2 integration."""

import argparse
import math

from geometry_msgs.msg import PoseStamped, Quaternion
from nav_msgs.msg import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Header


class ReferencePathPublisher(Node):
    def __init__(self, x, y, stop_at):
        super().__init__("reference_path_publisher")
        self.pub = self.create_publisher(Path, "/avoidance/reference_path", 1)
        self.create_subscription(Clock, "/clock", self.publish, qos_profile_sensor_data)
        self.last_ns = None
        self.stop_at = stop_at
        yaw = math.atan2(y, x)
        self.orientation = Quaternion(z=math.sin(yaw/2), w=math.cos(yaw/2))
        length = math.hypot(x, y)
        count = math.ceil(length/.08)
        self.points = [(x*i/count, y*i/count) for i in range(count+1)]

    def publish(self, message):
        stamp = message.clock
        now = stamp.sec*10**9 + stamp.nanosec
        if now <= 0 or (self.last_ns is not None and now-self.last_ns < 200_000_000):
            return
        self.last_ns = now
        if self.stop_at is not None and now >= self.stop_at*10**9:
            return
        header = Header(frame_id="odom", stamp=stamp)
        path = Path(header=header)
        for x, y in self.points:
            pose = PoseStamped(header=header)
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation = self.orientation
            path.poses.append(pose)
        self.pub.publish(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--goal-x", type=float, default=10.)
    parser.add_argument("--goal-y", type=float, default=0.)
    parser.add_argument("--stop-at", type=float, help="Stop publishing at this simulation time")
    args = parser.parse_args(remove_ros_args()[1:])
    if not .10 <= math.hypot(args.goal_x, args.goal_y) <= 50.:
        parser.error("Use a finite goal between 0.10 and 50 m from the origin")
    if args.stop_at is not None and (not math.isfinite(args.stop_at) or args.stop_at <= 0.):
        parser.error("--stop-at must be a positive simulation time")
    rclpy.init()
    node = ReferencePathPublisher(args.goal_x, args.goal_y, args.stop_at)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
