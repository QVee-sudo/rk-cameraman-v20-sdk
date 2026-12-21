import queue
import socket
import struct
import sys
import threading
from time import monotonic as now
from types import SimpleNamespace as NS

import numpy as np
import rclpy
from fast_projection import Clouds
from rclpy.qos import qos_profile_sensor_data
from rk_cameraman_nav2.bringup import navigation_limits
from rk_cameraman_sim_bridge.depth_projection import DEPTH_FRAME, point_cloud, stamp
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header


def packets(sock, expected_size):
    with sock.makefile("rb") as f:
        while h := f.read(5):
            k, n = struct.unpack("!BI", h)
            if k != 4 or n != expected_size:
                raise ValueError("深度帧头不匹配")
            yield k, f.read(n)




def depth_main():
    speed, rng = navigation_limits(sys.argv[1], "")
    w, h = map(int, sys.argv[2:4])
    depth = Clouds(rng, "guided", speed, w, h)
    rclpy.init(args=[])
    node = rclpy.create_node("depth_receiver")
    obs, clear = [
        node.create_publisher(PointCloud2, "navigation/" + t + "_points", qos_profile_sensor_data)
        for t in ["obstacle", "clearing"]
    ]
    mailbox = queue.Queue(maxsize=1)

    def receive():
        try:
            for k, b in packets(sock, 64 + w * h * 2):
                ready = now()
                if len(b) != 64 + w * h * 2:
                    raise ValueError(len(b))
                sock.sendall(b"A")
                try:
                    mailbox.put_nowait((b, ready))
                except queue.Full:
                    try:
                        dropped = mailbox.get_nowait()
                        print("discard", struct.unpack_from("<d", dropped[0])[0], flush=True)
                    except queue.Empty:
                        pass
                    mailbox.put_nowait((b, ready))
        finally:
            mailbox.put(None)

    with socket.socket() as s:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(("127.0.0.1", 19424))
        s.listen()
        print("ready", flush=True)
        sock, _ = s.accept()
        threading.Thread(target=receive, daemon=True).start()
        while (item := mailbox.get()) is not None:
            b, ready = item
            t = now()
            sim, *p = struct.unpack_from("<8d", b)
            im = np.frombuffer(b, dtype="<u2", offset=64).reshape(h, w).astype(np.float32) / 1000.0
            ret, ob = depth.clouds(im, NS(quaternion_wxyz=p[3:], position_m=p[:3]))
            t1 = now()
            hdr = Header(stamp=stamp(sim), frame_id=DEPTH_FRAME)
            obs.publish(point_cloud(hdr, ob))
            clear.publish(point_cloud(hdr, ret))
            print(
                "depth",
                t,
                sim,
                (t1 - t) * 1000,
                (now() - t) * 1000,
                len(ob),
                (t - ready) * 1000,
                flush=True,
            )

    node.destroy_node()
    rclpy.try_shutdown()


depth_main()
