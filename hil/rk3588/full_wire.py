import socket
import struct
from threading import Lock

from builtin_interfaces.msg import Time
from diagnostic_msgs.msg import DiagnosticArray
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rk_cameraman_interfaces.msg import VisualBearing
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage

up = [
    (Clock, "/clock"),
    (TFMessage, "/tf"),
    (Odometry, "odom"),
    (Bool, "navigation/odometry_valid"),
    (Path, "navigation/reference_path"),
    (SpeedLimit, "navigation/reference_speed_limit"),
    (VisualBearing, "follow/bearing"),
    (Time, "follow/turn_seen"),
    (DiagnosticArray, "simulation/recovery_state"),
]
rgb = [
    (Image, "gimbal/camera/image_raw"),
    (CameraInfo, "gimbal/camera/camera_info"),
    (JointState, "gimbal/joint_states"),
]

down = [
    (OccupancyGrid, "local_costmap/costmap"),
    (Path, "navigation/local_path"),
    (Path, "local_plan"),
    (DiagnosticArray, "navigation/status"),
]


class Stream:
    def __init__(self, s):
        self.s = s
        self.lock = Lock()
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def send(self, k, b):
        with self.lock:
            self.s.sendall(struct.pack("!BI", k, len(b)) + b)

    def read(self):
        with self.s.makefile("rb") as f:
            while h := f.read(5):
                k, n = struct.unpack("!BI", h)
                if n > 8_000_000:
                    raise ValueError("消息超出长度限制")
                b = f.read(n)
                if len(b) != n:
                    raise EOFError()
                yield k, b


def listen(port):
    s = socket.socket()
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("127.0.0.1", port))
    s.listen()
    return s
