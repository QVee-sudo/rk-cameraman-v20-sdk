"""遥控仿真人物，并在同一窗口查看实时云台检测画面。"""
import argparse
import math
import signal
from time import monotonic
import tkinter as tk
from tkinter import ttk

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Image
from std_msgs.msg import String

from rk_cameraman_sim_bridge.manual_person import ManualPerson


COMMAND_TOPIC = "/simulation/person/cmd_vel"
MARKER_TOPIC = "/acceptance/event"
IMAGE_TOPIC = "/visual_follow/annotated"
MIN_SPEED = .20
MAX_SPEED = ManualPerson.max_speed_m_s
KEY_AXES = {"w": "w", "up": "w", "s": "s", "down": "s", "a": "a", "left": "a",
            "d": "d", "right": "d"}
CONTROL_KEYS = KEY_AXES.keys() | {"space", "m", "bracketleft", "bracketright"}


def keyboard_velocity(keys, speed):
    """WASD 对应世界平面，斜向也保持设定速率。"""
    if "space" in keys:
        return 0., 0.
    directions = {KEY_AXES[key] for key in keys if key in KEY_AXES}
    x = ("w" in directions) - ("s" in directions)
    y = ("a" in directions) - ("d" in directions)
    gain = speed/math.sqrt(2.) if x and y else speed
    return gain*x, gain*y


class PersonTeleop(Node):
    def __init__(self, root, speed):
        super().__init__("v20_person_teleop")
        self.root = root
        self.keys = set()
        self.releases = {}
        self.velocity = None
        self.last_sent = -math.inf
        self.marker_number = 0
        self.stopping = False
        self.image = None
        self.person_position = None
        self.command = self.create_publisher(Twist, COMMAND_TOPIC, 1)
        self.marker = self.create_publisher(String, MARKER_TOPIC, 10)
        latest_sample = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, IMAGE_TOPIC, self.show_image, latest_sample)
        self.create_subscription(PoseStamped, "/simulation/person/pose", self.show_person_pose, latest_sample)
        self.create_subscription(Odometry, "/odom", self.show_robot_speed, latest_sample)
        self.create_subscription(DiagnosticArray, "/visual_follow/status", self.show_tracking_status, 1)
        self.create_subscription(DiagnosticArray, "/avoidance/status", self.show_navigation_status, 1)

        root.title("V20 F2 人物遥控")
        style = ttk.Style(root)
        style.configure("Teleop.TLabel", font=("WenQuanYi Micro Hei", 11))
        content = ttk.Frame(root, padding=12)
        content.grid(sticky="nsew")
        ttk.Label(content, text="云台实时跟踪", font=("WenQuanYi Micro Hei", 14)).grid(sticky="w")
        self.canvas = tk.Canvas(content, width=320, height=240, highlightthickness=0, bg="#172130")
        self.canvas.grid(row=1, column=0, sticky="nw", pady=(5, 0))
        self.canvas.create_text(160, 120, text="等待云台图像", fill="#f0f5fe", font=("WenQuanYi Micro Hei", 12),
                                tags="placeholder")
        self.image_slot = self.canvas.create_image(0, 0, anchor="nw")
        side = ttk.Frame(content, padding=(12, 0, 0, 0))
        side.grid(row=1, column=1, sticky="nw")
        ttk.Label(side, text="WASD 或方向键移动，支持同时按键", style="Teleop.TLabel").grid(sticky="w")
        ttk.Label(side, text="松键或按空格让人物减速停下", style="Teleop.TLabel").grid(sticky="w")
        ttk.Label(side, text="[ / ] 调速，M 标记当前片段", style="Teleop.TLabel").grid(sticky="w")
        ttk.Label(side, text="人物指令方向（世界坐标）", style="Teleop.TLabel").grid(sticky="w", pady=(6, 2))
        self.direction = tk.Canvas(side, width=230, height=105, highlightthickness=0, bg="#172130")
        self.direction.grid(sticky="w")
        self.direction.create_oval(84, 21, 146, 83, outline="#8195ac")
        self.direction.create_oval(112, 49, 118, 55, fill="#c4d4e4", outline="")
        for x, y, text in ((115, 11, "W  +X"), (48, 52, "A  +Y"), (115, 95, "S  −X"), (182, 52, "D  −Y")):
            self.direction.create_text(x, y, text=text, fill="#f0f5fe", font=("WenQuanYi Micro Hei", 11))
        self.direction_arrow = self.direction.create_line(115, 52, 115, 52, fill="#45d7ff", width=4,
                                                         arrow=tk.LAST, state=tk.HIDDEN)
        self.speed = tk.DoubleVar(root, speed)
        self.command_label = tk.StringVar(root)
        self.person_speed_label = tk.StringVar(root, "人物实速 — m/s")
        self.robot_speed_label = tk.StringVar(root, "底盘速度估计 — m/s")
        self.tracking_label = tk.StringVar(root, "视觉 等待数据")
        self.navigation_label = tk.StringVar(root, "导航 等待数据")
        self.marker_label = tk.StringVar(root, "尚未添加验收标记")
        tk.Scale(side, label="人物设定速度 (m/s)", from_=MIN_SPEED, to=MAX_SPEED, resolution=.05,
                 orient="horizontal", variable=self.speed, length=230, takefocus=False,
                 font=("WenQuanYi Micro Hei", 11), command=self.change_speed).grid(sticky="w", pady=6)
        for label in (self.command_label, self.person_speed_label, self.robot_speed_label,
                      self.tracking_label, self.navigation_label, self.marker_label):
            ttk.Label(side, textvariable=label, style="Teleop.TLabel").grid(sticky="w")
        self.frame_label = tk.StringVar(root)
        ttk.Label(content, textvariable=self.frame_label, style="Teleop.TLabel").grid(row=2, column=0, sticky="w")
        root.bind("<KeyPress>", self.press)
        root.bind("<KeyRelease>", self.release)
        root.bind("<FocusOut>", lambda _event: root.after_idle(self.stop_if_unfocused))
        root.bind("<Button-1>", lambda _event: root.focus_set(), add="+")
        root.protocol("WM_DELETE_WINDOW", self.request_stop)
        root.after_idle(root.focus_set)
        root.after(0, self.poll)

    def show_image(self, frame):
        if (frame.encoding != "rgb8" or frame.width <= 0 or frame.height <= 0
                or frame.step != 3*frame.width or len(frame.data) != frame.step*frame.height):
            return
        header = f"P6\n{frame.width} {frame.height}\n255\n".encode("ascii")
        self.image = tk.PhotoImage(master=self.root, data=header+bytes(frame.data), format="ppm")
        self.canvas.delete("placeholder")
        self.canvas.itemconfigure(self.image_slot, image=self.image)
        stamp = frame.header.stamp
        self.frame_label.set(f"图像仿真时间 {stamp.sec+stamp.nanosec/1e9:.2f} s")

    def show_person_pose(self, msg):
        stamp, point = msg.header.stamp, msg.pose.position
        now = stamp.sec + stamp.nanosec/1e9
        previous = self.person_position
        self.person_position = (now, point.x, point.y)
        if previous is None or now <= previous[0]:
            self.person_speed_label.set("人物实速 — m/s")
            return
        speed = math.hypot(point.x-previous[1], point.y-previous[2])/(now-previous[0])
        self.person_speed_label.set(f"人物实速 {speed:.2f} m/s")

    def show_robot_speed(self, msg):
        speed = msg.twist.twist.linear.x
        self.robot_speed_label.set(f"底盘速度估计 {speed:+.2f} m/s")

    def show_tracking_status(self, msg):
        status = next((item.message for item in msg.status if item.name == "v20/visual_follow"), "")
        if status:
            name = {"TRACKING": "已锁定", "LOST": "失锁", "CONFIRMING": "确认目标",
                    "UNLOCKED": "等待人物", "STALE": "图像过期"}.get(status, status)
            self.tracking_label.set(f"视觉 {name}")

    def show_navigation_status(self, msg):
        status = next((item.message for item in msg.status if item.name == "v20/avoidance"), "")
        if status:
            name = {"PLAN_ACCEPTED": "执行路径", "GOAL_REACHED": "到达目标",
                    "COLLISION_MONITOR_STOP": "碰撞保护停车", "REFERENCE_INVALID": "等待有效路径",
                    "TF_UNAVAILABLE": "等待坐标变换", "ALIGNMENT_BLOCKED": "原地对正受阻",
                    "REFERENCE_LIMIT_EXCEEDED": "限速保护停车"}.get(status, status)
            self.navigation_label.set(f"导航 {name}")

    def press(self, event):
        key = event.keysym.lower()
        if key not in CONTROL_KEYS:
            return
        if key in self.releases:
            self.root.after_cancel(self.releases.pop(key))
        if key not in self.keys:
            self.keys.add(key)
            if key == "m":
                self.marker_number += 1
                self.marker.publish(String(data=f"marker_{self.marker_number:02d}"))
                self.marker_label.set(f"已记录验收标记 {self.marker_number:02d}")
            elif key in ("bracketleft", "bracketright"):
                delta = -.10 if key == "bracketleft" else .10
                self.speed.set(round(min(MAX_SPEED, max(MIN_SPEED, self.speed.get()+delta)), 2))
            self.publish_velocity()
        return "break"

    def release(self, event):
        key = event.keysym.lower()
        if key in CONTROL_KEYS and key not in self.releases:
            # X11 自动重复会发一组松键与按键事件，短窗口合并后再确认松键。
            self.releases[key] = self.root.after(15, self.finish_release, key)
            return "break"

    def finish_release(self, key):
        self.releases.pop(key, None)
        self.keys.discard(key)
        self.publish_velocity()

    def stop_if_unfocused(self):
        if self.root.focus_get() is None:
            for callback in self.releases.values():
                self.root.after_cancel(callback)
            self.releases.clear()
            self.keys.clear()
            self.publish_velocity()

    def change_speed(self, _value):
        self.publish_velocity()

    def publish_velocity(self, keep_alive=False):
        velocity = keyboard_velocity(self.keys, self.speed.get())
        if velocity != self.velocity or (keep_alive and any(velocity)):
            msg = Twist()
            msg.linear.x, msg.linear.y = velocity
            self.command.publish(msg)
            self.velocity = velocity
            self.last_sent = monotonic()
            x, y = velocity
            self.command_label.set(f"人物指令 X {x:+.2f} · Y {y:+.2f} m/s")
            speed = math.hypot(x, y)
            if speed:
                # 俯视图以 +X 朝上，+Y 朝左。
                self.direction.coords(self.direction_arrow, 115, 52, 115-29*y/speed, 52-29*x/speed)
            self.direction.itemconfigure(self.direction_arrow, state=tk.NORMAL if speed else tk.HIDDEN)

    def request_stop(self, *_args):
        self.stopping = True

    def poll(self):
        if self.stopping or not rclpy.ok():
            self.root.quit()
            return
        rclpy.spin_once(self, timeout_sec=0.)
        if monotonic()-self.last_sent >= .05:
            self.publish_velocity(keep_alive=True)
        self.root.after(10, self.poll)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--speed", type=float, default=.50, help="启动时的人物速度 (m/s)")
    args = parser.parse_args(remove_ros_args()[1:])
    if not MIN_SPEED <= args.speed <= MAX_SPEED:
        parser.error(f"人物速度应在 {MIN_SPEED:.2f}–{MAX_SPEED:.2f} m/s")
    display = tk.Tk()
    panel = None
    failure = None

    def stop_on_error(_kind, error, traceback):
        nonlocal failure
        failure = error.with_traceback(traceback)
        display.quit()

    display.report_callback_exception = stop_on_error
    try:
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        panel = PersonTeleop(display, args.speed)
        signal.signal(signal.SIGINT, panel.request_stop)
        signal.signal(signal.SIGTERM, panel.request_stop)
        display.mainloop()
    finally:
        if panel is not None:
            if rclpy.ok():
                panel.command.publish(Twist())
            panel.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        display.destroy()
    if failure is not None:
        raise failure


if __name__ == "__main__":
    main()
