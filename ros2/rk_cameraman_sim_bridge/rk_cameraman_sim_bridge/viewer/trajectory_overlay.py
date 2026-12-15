"""在 MuJoCo 观察窗口显示上游参考、局部引导和 DWB 的路径。"""

from dataclasses import dataclass
from functools import partial
import math

import mujoco
from nav_msgs.msg import Path
import numpy as np


@dataclass(frozen=True)
class PathStyle:
    topic: str
    label: str
    color: tuple[float, float, float]
    ttl_s: float
    height_m: float
    width_m: float


PATH_STYLES = (
    PathStyle("navigation/reference_path", "上游参考", (.13, .76, 1.), .60, .035, .049),
    PathStyle("navigation/local_path", "局部引导", (1., .68, .12), .60, .075, .035),
    PathStyle("local_plan", "DWB 候选", (.98, .28, .62), .25, .115, .027),
)
MAX_DRAW_POINTS = 160


class TrajectoryOverlay:
    def __init__(self, node, initial_odom, initial_world_xy, initial_world_yaw):
        yaw = initial_world_yaw - initial_odom.yaw_rad
        c, s = math.cos(yaw), math.sin(yaw)
        self.world_from_odom = np.array(((c, -s), (s, c)))
        self.origin = np.asarray(initial_world_xy) - self.world_from_odom @ (initial_odom.x_m, initial_odom.y_m)
        self.yaw_offset = yaw
        self.paths = {}
        self.last_draw_s = -math.inf
        for style in PATH_STYLES:
            node.create_subscription(Path, style.topic, partial(self.receive, style), 1)

    def receive(self, style, path):
        if path.header.frame_id != "odom":
            return
        stamp = path.header.stamp
        time_s = stamp.sec + stamp.nanosec*1e-9
        previous = self.paths.get(style)
        if previous is not None and time_s < previous[0]:
            return
        points = None
        end_yaw = 0.
        if path.poses:
            xy = np.array([(pose.pose.position.x, pose.pose.position.y) for pose in path.poses])
            if np.isfinite(xy).all():
                if len(xy) > MAX_DRAW_POINTS:
                    xy = xy[np.linspace(0, len(xy)-1, MAX_DRAW_POINTS, dtype=int)]
                points = xy
                q = path.poses[-1].pose.orientation
                end_yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        self.paths[style] = time_s, points, end_yaw

    def visible(self, now_s):
        """两种视图共用 odom 路径和过期判定，仅在三维绘制时转换为世界坐标。"""
        if now_s < self.last_draw_s:
            self.paths.clear()
        self.last_draw_s = now_s
        for style in PATH_STYLES:
            sample = self.paths.get(style)
            if sample is None:
                continue
            time_s, points, yaw = sample
            if points is None or not -1e-6 <= now_s-time_s <= style.ttl_s:
                continue
            yield style, points, yaw

    def draw(self, scene, now_s):
        for style, xy, yaw in self.visible(now_s):
            world_xy = xy @ self.world_from_odom.T + self.origin
            points = np.column_stack((world_xy, np.full(len(xy), style.height_m)))
            yaw += self.yaw_offset
            moving = np.linalg.norm(np.diff(points, axis=0), axis=1) > .005
            color = np.asarray((*style.color, 1.), dtype=np.float32)
            if moving.any():
                for start, end in zip(points[:-1][moving], points[1:][moving]):
                    if scene.ngeom == scene.maxgeom:
                        return
                    connect(scene, mujoco.mjtGeom.mjGEOM_CAPSULE, style.width_m, color, start, end)
            elif math.isfinite(yaw):
                if scene.ngeom == scene.maxgeom:
                    return
                start = points[0]
                end = start + .48*np.array((math.cos(yaw), math.sin(yaw), 0.))
                connect(scene, mujoco.mjtGeom.mjGEOM_ARROW, style.width_m, color, start, end)


def connect(scene, geom_type, width, color, start, end):
    geom = scene.geoms[scene.ngeom]
    mujoco.mjv_initGeom(geom, geom_type, np.zeros(3), start, np.eye(3).ravel(), color)
    mujoco.mjv_connector(geom, geom_type, width, start, end)
    scene.ngeom += 1


def draw_person_command(scene, person, offset=0):
    # 只写观察窗口叠加场景，箭头随人物移动且由世界坐标指令定向。
    x, y = person.command_velocity
    speed = math.hypot(x, y)
    scene.ngeom = offset
    if speed > 0. and offset < scene.maxgeom:
        geom = scene.geoms[offset]
        scene.ngeom += 1
        arrow = mujoco.mjtGeom.mjGEOM_ARROW
        start = np.array((person.x, person.y, 1.95))
        end = start + np.array((x, y, 0.))*(.90/speed)
        color = np.array((.08, .85, 1., 1.), dtype=np.float32)
        mujoco.mjv_initGeom(geom, arrow, np.zeros(3), start, np.eye(3).ravel(), color)
        mujoco.mjv_connector(geom, arrow, .045, start, end)
