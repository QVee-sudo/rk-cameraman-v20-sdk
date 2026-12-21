"""导航 HIL 工作站入口。运动、深度与面板分别使用独立连接。"""

import argparse
import json
import math
import os
import queue
import re
import signal
import socket
import struct
import threading
import time
from collections import deque
from pathlib import Path as File
from types import SimpleNamespace

import numpy as np
from full_wire import Stream, down
from geometry_msgs.msg import Twist
from panel import Dashboard
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import deserialize_message as decode
from rclpy.serialization import serialize_message as encode
from rk_cameraman_interfaces.msg import MotionCommand
from rk_cameraman_nav2.bringup import navigation_limits
from rk_cameraman_sim_bridge import simulation_node as sim
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from trajectory_msgs.msg import JointTrajectory

now = time.monotonic

parser = argparse.ArgumentParser(description="V20 RK3588 在环工作站")
parser.add_argument("--output", required=True, type=File)
args = parser.parse_args()
out = args.output.resolve()
out.mkdir(parents=True, exist_ok=False)
speed, rng = navigation_limits(3.0, "")
wire_w, wire_h = 640, 352
width, height = 640, 540
duration = float(os.getenv("SECONDS_SIM", "0"))
# 固定渲染视场，最近邻采样避免在深度边缘插值出虚假障碍。
cols = ((np.arange(wire_w) + 0.5) * width / wire_w).astype(int)
rows = ((np.arange(wire_h) + 0.5) * height / wire_h).astype(int)


def pack_depth(image):
    z = image[np.ix_(rows, cols)]
    mm = np.rint(z * 1000)
    mm[~np.isfinite(mm) | (mm <= 0) | (mm > 65535)] = 0
    return mm.astype("<u2").tobytes()


class RecordedStream(Stream):
    def __init__(self, sock, port, sim_clock):
        super().__init__(sock)
        self.sim_clock = sim_clock
        self.record_file = (out / f"input_{port}.bin").open("wb", buffering=1024 * 1024)
        self.record_lock = threading.Lock()

    def send(self, k, b):
        t = self.sim_clock()
        super().send(k, b)
        with self.record_lock:
            if not self.record_file.closed:
                self.record_file.write(struct.pack("<dBI", t, k, len(b)))
                self.record_file.write(b)

    def close_record(self):
        with self.record_lock:
            self.record_file.close()


def connect(port, sim_clock=None):
    s = socket.create_connection(("127.0.0.1", port), timeout=3)
    if sim_clock and os.getenv("CAPTURE_INPUT") == "1":
        return RecordedStream(s, port, sim_clock)
    return Stream(s)


class Bridge(sim.SimulationNode):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.arm = connect(19423, lambda: self.sim.time_s)
        self.monitor = connect(19427)
        self.camera = connect(19425, lambda: self.sim.time_s)
        self.rgb_stream = connect(19429, lambda: self.sim.time_s)
        self.rgb_frames = queue.Queue(1)
        self.rgb_packet = []
        self.gimbal_commands = queue.Queue(8)
        for index, name in enumerate(("gimbal_image", "gimbal_info", "gimbal_joints")):
            pub = getattr(self, name)

            def tap(m, index=index, pub=pub):
                pub.publish(m)
                self.rgb_packet.append((index, encode(m)))

            setattr(self, name, SimpleNamespace(publish=tap))
        self.events = queue.SimpleQueue()
        self.commands = queue.Queue(120)
        self.frames = queue.Queue(1)
        self.fail = ""
        self.stats = {}
        self.windows = deque(maxlen=6)
        self.seen = 0.0
        self.drops = 0
        self.depth_im = None
        self.ages = deque(maxlen=400)
        self.acks = deque(maxlen=150)
        self.trace = deque(maxlen=200)
        self.delay = deque(maxlen=200)
        self.speed = float(os.getenv("PERSON_SPEED") or "2.0")
        self.keys = (0.0, 0.0)
        self.mark = 0
        self.marker_t = -100
        self.history = open(out / "monitor.jsonl", "w", buffering=1)
        self.times = open(out / "motion.csv", "w", buffering=1)
        self.times.write("sim_s,sequence,age_ms,accepted,reason,speed,yaw,odom_speed\n")
        self.txlog = open(out / "depth.csv", "w", buffering=1)
        self.txlog.write("sim_s,ack_ms,tx_drops\n")

        self.person_cmd = self.create_publisher(Twist, "simulation/person/cmd_vel", 1)
        self.marker = self.create_publisher(String, "simulation/marker", 10)
        self.mirrors = []
        for i, (kind, name) in enumerate(down):
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL) if not i else 1
            self.mirrors.append(self.create_publisher(kind, name, qos))

        def tap(p, k):
            def publish(m):
                p.publish(m)
                self.arm.send(k, encode(m))

            return SimpleNamespace(publish=publish)

        self.clock_pub = tap(self.clock_pub, 0)
        self.odom_pub = tap(self.odom_pub, 2)
        self.valid_pub = tap(self.valid_pub, 3)
        self.recovery_pub = tap(self.recovery_pub, 8)
        tf = self.tf

        def transform(m):
            tf.sendTransform(m)
            self.arm.send(1, encode(TFMessage(transforms=m if isinstance(m, list) else [m])))

        self.tf = SimpleNamespace(sendTransform=transform)
        self.ended = False

        def guard(fn):
            try:
                fn()
            except Exception as e:
                if not self.ended:
                    self.fail = f"{fn.__name__} {e!r}"

        for fn in (self.send_images, self.send_rgb, self.feedback, self.telemetry):
            threading.Thread(target=guard, args=(fn,), daemon=True).start()

    def send_images(self):
        while True:
            frame = self.frames.get()
            if frame is None:
                return
            stamp, pose, im = frame
            t = now()
            self.camera.send(4, struct.pack("<8d", stamp, *pose) + pack_depth(im))
            if self.camera.s.recv(1) != b"A":
                raise ConnectionError("深度断开")
            ack = 1000 * (now() - t)
            self.acks.append((now(), ack))
            self.txlog.write(f"{stamp},{ack},{self.drops}\n")

    def send_rgb(self):
        while True:
            frame = self.rgb_frames.get()
            if frame is None:
                return
            for index, data in frame:
                self.rgb_stream.send(index, data)

    def publish_gimbal(self, frame=None):
        self.rgb_packet = []
        value = super().publish_gimbal(frame)
        if self.rgb_packet:
            if self.rgb_frames.full():
                try:
                    self.rgb_frames.get_nowait()
                except queue.Empty:
                    pass
            self.rgb_frames.put_nowait(self.rgb_packet)
        return value

    def feedback(self):
        for k, b in self.arm.read():
            if k == 10:
                if self.gimbal_commands.full():
                    try:
                        self.gimbal_commands.get_nowait()
                    except queue.Empty:
                        pass
                self.gimbal_commands.put_nowait(decode(b, JointTrajectory))
                continue
            if k != 9:
                raise ValueError(k)
            self.commands.put_nowait((now(), decode(b, MotionCommand)))
        raise ConnectionError("板端运动连接中断")

    def telemetry(self):
        for k, b in self.monitor.read():
            if k == 8:
                msg = json.loads(b)
                msg["wall"] = now()
                self.history.write(json.dumps(msg) + "\n")
                self.events.put(msg)
            else:
                self.mirrors[k].publish(b)
        raise ConnectionError("板端监控连接中断")

    def publish_depth(self, o, frame=None):
        if self.sim.recovery_enabled and not o.odometry_valid:
            return 0, 0
        im = self.depth.render()
        self.depth_im = im
        pose = o.base_in_odom
        if self.frames.full():
            try:
                self.frames.get_nowait()
                self.drops += 1
            except queue.Empty:
                pass
        self.frames.put_nowait((o.time_s, (*pose.position_m, *pose.quaternion_wxyz), im))
        return -1, -1

    def step(self):
        if self.fail:
            raise RuntimeError(self.fail)
        t = self.sim.time_s
        while not self.events.empty():
            self.stats = self.events.get()
            self.seen = self.stats["wall"]
            # 半秒窗口容易产生约 2 Hz 的跳变。仅合并显示，原始采样仍逐条存盘。
            self.windows.append(self.stats)
            seconds = sum(x["dt"] for x in self.windows)
            self.stats["hz"] = [
                sum(x["rates"][i] * x["dt"] for x in self.windows) / seconds for i in (0, 1)
            ] + [sum(len(x["depth"]) for x in self.windows) / seconds]
            self.stats["vision_hz"] = sum(x.get("vision_frames", 0) for x in self.windows) / seconds
            load = self.stats.get("npu_load") or ""
            samples = re.findall(r"Core[012]:\s*(\d+)%", load)
            if len(samples) == 3:
                self.stats["npu_cores"] = list(map(int, samples))
            for row in self.stats["nav"]:
                self.trace.append(row)
            for row in self.stats["depth"]:
                self.delay.append(row)
        while not self.gimbal_commands.empty():
            self.receive_gimbal(self.gimbal_commands.get_nowait())
        while not self.commands.empty():
            at, m = self.commands.get()
            if now() - at >= self.command_timeout:
                continue
            age = 1000 * (t - m.stamp.sec) - m.stamp.nanosec / 1e6
            self.ages.append((now(), age))
            self.receive_motion(m)
            self.times.write(
                f"{t},{m.sequence},{age},{int(self.navigation.order[1] == m.sequence)},{m.reason},{m.speed_m_s},{m.yaw_rate_rad_s},{self.sim.observation.odometry.forward_speed_m_s}\n"
            )
            if self.navigation.order[1] == m.sequence:
                break
        if self.mark:
            self.mark = 0
            self.marker_t = t
            self.marker.publish(String(data="M"))
        if round(t * 120) % 6 == 0:
            x, y = self.keys
            if os.getenv("PERSON_SCRIPT") == "straight":
                x, y = (
                    (1.0, 0.0) if 1.3 <= t < float(os.getenv("PERSON_MOVE_END", "24")) else (0.0, 0.0)
                )
            elif os.getenv("PERSON_SCRIPT") == "zigzag":
                # 同一人物路径脚本，两段斜行与直行，保持速度模长。
                if t < 1.3 or t >= 23:
                    x, y = 0.0, 0.0
                elif t < 7 or 12 <= t < 17:
                    x, y = 1.0, 0.0
                else:
                    x, y = math.sqrt(0.5), (-1 if t < 12 else 1) * math.sqrt(0.5)
            elif os.getenv("PERSON_SCRIPT") == "orbit":
                # 仅人物脚本，机器人继续由板端闭环指令驱动。
                self.speed = float(os.getenv("PERSON_SPEED") or "1.5")
                phase = max(0.0, t - 1.0) * self.speed / 8.0
                x, y = (math.cos(phase), math.sin(phase)) if t >= 1.0 else (0.0, 0.0)
            m = Twist()
            m.linear.x = x * self.speed
            m.linear.y = y * self.speed
            self.person_cmd.publish(m)
        o = super().step()
        if duration and o.time_s >= duration:
            os.kill(os.getpid(), signal.SIGINT)
        return o

    def destroy_node(self):
        self.ended = True
        for conn in (self.camera, self.arm, self.monitor, self.rgb_stream):
            try:
                conn.s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            conn.s.close()
            if isinstance(conn, RecordedStream):
                conn.close_record()
        try:
            self.frames.put_nowait(None)
        except queue.Full:
            pass
        if not self.rgb_frames.full():
            self.rgb_frames.put_nowait(None)
        super().destroy_node()


simulation_args = [
    "simulation",
    *([] if os.getenv("HEADLESS") == "1" else ["--viewer"]),
    "--gimbal-rgb",
    "--command-source",
    "navigation",
    "--pace",
    "guided",
    "--nav-speed",
    str(speed),
    "--nav-yaw",
    "1.2",
    "--depth-range",
    str(rng),
    "--log",
    str(out / "sim.csv"),
]
simulation_args += [
    "--manual-person",
    "--scene",
    "follow-room",
    "--world",
    os.getenv("WORLD", "big_spring_park"),
]
sim.main(simulation_args, node_type=Bridge, viewer_type=Dashboard, depth_size=(width, height))
