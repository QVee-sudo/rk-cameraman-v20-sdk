import json
import socket
from threading import Event, Thread

import rclpy
from full_wire import Stream, down, listen, rgb, up
from geometry_msgs.msg import Twist
from hil_executor import spin_hil
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from resources import Monitor
from rk_cameraman_interfaces.msg import MotionCommand
from rk_cameraman_sim_bridge.depth_projection import (
    BASE_FROM_OPTICAL,
    CAMERA_POSITION,
    DEPTH_FRAME,
    transform,
)
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster
from trajectory_msgs.msg import JointTrajectory

rclpy.init(args=[])
node = Node("hil_motion")
pubs = [node.create_publisher(kind, name, 10) for kind, name in up]
tf = StaticTransformBroadcaster(node)
tf.sendTransform(
    transform(Header(frame_id="base_link"), DEPTH_FRAME, CAMERA_POSITION, BASE_FROM_OPTICAL)
)
stop = Event()
with listen(19422) as a, listen(19426) as b, listen(19428) as camera_rgb:
    print("ready", flush=True)
    motion = Stream(a.accept()[0])
    metrics = Stream(b.accept()[0])
    rgb_stream = Stream(camera_rgb.accept()[0])
motion.s.settimeout(4)
metrics.s.settimeout(2)
node.create_subscription(
    MotionCommand, "navigation/motion_command", lambda m: motion.send(9, m), 10, raw=True
)
node.create_subscription(JointTrajectory, "gimbal/command", lambda m: motion.send(10, m), 1, raw=True)
from rclpy.qos import qos_profile_sensor_data

rgb_pubs = [node.create_publisher(kind, topic, qos_profile_sensor_data) for kind, topic in rgb]


def receive_rgb():
    try:
        for k, data in rgb_stream.read():
            if stop.is_set():
                break
            rgb_pubs[k].publish(data)
    except (ConnectionError, EOFError):
        if not stop.is_set():
            raise


rgb_worker = Thread(target=receive_rgb, daemon=True)
rgb_worker.start()
counts = [0, 0]


# 监控链路直接转发 ROS 序列化消息，避免解码路径后逐点构造再编码。
def mirror(i, msg):
    if i == 0:
        counts[0] += 1
    metrics.send(i, msg)


for i, (kind, topic) in enumerate(down):
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL) if i == 0 else 1
    node.create_subscription(kind, topic, lambda m, i=i: mirror(i, m), qos, raw=True)


def raw(m):
    counts[1] += 1


node.create_subscription(Twist, "navigation/cmd_vel_raw", raw, 1, raw=True)


def observe():
    mon = Monitor()
    last = mon.t
    prev = counts[:]
    while not stop.wait(0.5):
        msg = mon.sample()
        t = mon.t
        msg["dt"] = t - last
        msg["rates"] = [round((a - b) / (t - last), 1) for a, b in zip(counts, prev)]
        last = t
        prev = counts[:]
        metrics.send(8, json.dumps(msg).encode())


Thread(target=observe, daemon=True).start()
thread = Thread(target=spin_hil, args=(node, stop.is_set))
thread.start()
try:
    for k, data in motion.read():
        # 工作站只提供仿真传感器与状态，不能覆盖板上生成的跟拍意图。
        if k in (4, 5, 6, 7):
            continue
        pubs[k].publish(data)
finally:
    stop.set()
    try:
        rgb_stream.s.shutdown(socket.SHUT_RD)
    except OSError:
        pass
    rgb_worker.join(timeout=1)
    thread.join()
    rclpy.try_shutdown()
