"""MuJoCo 观察窗右栏。显示云台原帧和 Nav2 局部代价地图，仅供观察。"""
import math

import mujoco
from nav_msgs.msg import OccupancyGrid
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from rclpy.qos import DurabilityPolicy, QoSProfile

from .trajectory_overlay import PATH_STYLES


SIDE, PAD, MAP_TOP = 320, 16, 328
PANEL_SIZE = (SIDE + 2*PAD, 724)
BACKGROUND, INSET = "#111d2b", "#263549"
# 下标 -1 对应未知，0 为空闲，1～99 为膨胀代价，100 为实占。
COST_COLORS = np.array([(219, 233, 236), *np.linspace((255, 222, 151), (245, 142, 58), 99),
                        (222, 65, 68), (55, 72, 94)], dtype=np.uint8)
RESAMPLE = getattr(Image, "Resampling", Image)


def panel_template():
    """固定文字和图例只绘制一次。未安装中文字体时保留英文说明。"""
    try:
        title, small = (ImageFont.truetype("NotoSansCJK-Regular.ttc", size, index=2) for size in (18, 14))
        names = ("云台相机", "局部代价地图", "等待相机画面", "等待有效地图")
        legend = ("未知", "空闲", "膨胀", "障碍", "车头", "参考", "引导", "DWB")
    except OSError:
        try:
            title, small = (ImageFont.truetype("DejaVuSans.ttf", size) for size in (17, 13))
        except OSError:
            title = small = ImageFont.load_default()
        names = ("Gimbal", "Costmap", "Waiting for RGB", "Waiting for map")
        legend = ("Unknown", "Free", "Cost", "Block", "Robot", "Ref", "Guide", "DWB")
    canvas = Image.new("RGB", PANEL_SIZE, BACKGROUND)
    draw = ImageDraw.Draw(canvas)
    for i, (top, height) in enumerate(((42, 240), (MAP_TOP, SIDE))):
        draw.text((PAD, top-22), names[i], font=title, anchor="lm")
        draw.rectangle((PAD, top, PAD+SIDE-1, top+height-1), INSET)
        draw.text((PAD+SIDE//2, top+height//2), names[i+2], font=small, fill="#bdccde", anchor="mm")
    draw.text((SIDE+PAD, 20), "RGB   320 × 240", font=small, anchor="rm", fill="#9cffe2")
    axes = "odom    +X ↑   +Y ←" if hasattr(small, "getname") else "odom   +X up   +Y left"
    draw.text((SIDE+PAD, MAP_TOP-22), axes, font=small, anchor="rm", fill="#9cffe2")
    colors = [tuple(COST_COLORS[k]) for k in (-1, 0, 55, 100)]
    colors += ["#28d6a5", *(tuple(round(c*255) for c in style.color) for style in PATH_STYLES)]
    for i, (name, color) in enumerate(zip(legend, colors)):
        x, y = PAD + i%4*82, 671 + i//4*29
        draw.rectangle((x, y-5, x+10, y+5), fill=color)
        draw.text((x+16, y), name, font=small, anchor="lm", fill="#e9f0fa")
    return canvas, small


class ViewerPanel:
    def __init__(self, node):
        self.template, self.font = panel_template()
        self.grid = None
        self.stamp_s = -math.inf
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, "/local_costmap/costmap", self.receive_map, qos)

    def receive_map(self, msg):
        info, stamp = msg.info, msg.header.stamp
        t = stamp.sec + stamp.nanosec*1e-9
        w, h = info.width, info.height
        pos, rot = info.origin.position, info.origin.orientation
        aligned = abs(rot.x)+abs(rot.y)+abs(rot.z) <= 1e-6
        # Nav2 滚动栅格与 odom 轴对齐。只接受完整地图，避免错误的车头和轨迹投影。
        if (msg.header.frame_id != "odom" or t < self.stamp_s or not (1 <= w <= 2048 and 1 <= h <= 2048)
                or len(msg.data) != w*h or not .001 <= info.resolution <= 1.
                or not math.isfinite(pos.x + pos.y) or not aligned):
            return
        cells = np.asarray(msg.data, dtype=np.int8).reshape(h, w)
        if cells.min() < -1 or cells.max() > 100:
            return
        # 与手动场景初始视角一致，+X 向上，+Y 向左。代价地图首格原点是左下角。
        scale = SIDE / max(w, h)
        width, height = max(1, round(h*scale)), max(1, round(w*scale))
        pixels = Image.fromarray(COST_COLORS[cells.T[::-1, ::-1]])
        self.grid = Image.new("RGB", (SIDE, SIDE), INSET)
        self.grid.paste(pixels.resize((width, height), RESAMPLE.NEAREST), ((SIDE-width)//2, (SIDE-height)//2))
        self.center = np.array([pos.x + w*info.resolution/2, pos.y + h*info.resolution/2])
        self.px_per_m = scale / info.resolution
        self.stamp_s = t
        length = min(2., 10.**math.floor(math.log10(100/self.px_per_m)))
        draw = ImageDraw.Draw(self.grid)
        draw.rectangle((6, SIDE-24, 54+length*self.px_per_m, SIDE-6), fill=BACKGROUND)
        draw.line((12, SIDE-15, 12+length*self.px_per_m, SIDE-15), fill="white", width=2)
        draw.text((18+length*self.px_per_m, SIDE-16), f"{length:g} m", font=self.font, anchor="lm")

    def project(self, points):
        return SIDE/2 - (np.asarray(points)-self.center)[..., ::-1]*self.px_per_m

    def compose(self, observation, rgb, paths):
        canvas = self.template.copy()
        if rgb is not None:
            canvas.paste(Image.fromarray(rgb), (PAD, 42))
        if not observation.odometry_valid or self.stamp_s > observation.time_s + 1e-6:
            self.grid = None
            self.stamp_s = -math.inf
        if self.grid is None or observation.time_s-self.stamp_s > .60:
            return canvas
        grid = self.grid.copy()
        draw = ImageDraw.Draw(grid)
        for style, points, _ in paths:
            if len(points) > 1:
                color = tuple(round(c*255) for c in style.color)
                line = [tuple(point) for point in self.project(points)]
                draw.line(line, BACKGROUND, width=5)
                draw.line(line, color, width=3)
        odom = observation.odometry
        x, y = self.project((odom.x_m, odom.y_m))
        s, c = math.sin(odom.yaw_rad), math.cos(odom.yaw_rad)
        nose = [(x-a*s+b*c, y-a*c-b*s) for a, b in ((13, 0), (-8, 9), (-5, 0), (-8, -9))]
        draw.polygon(nose, fill="#28d6a5", outline=BACKGROUND, width=2)
        canvas.paste(grid, (PAD, MAP_TOP))
        return canvas


def panel_rect(width, height):
    ratio = min(width*.32/PANEL_SIZE[0], (height-24)/PANEL_SIZE[1])
    # OpenGL 默认按四字节对齐 RGB 行。
    w = int(PANEL_SIZE[0]*ratio)//4*4
    h = round(w*PANEL_SIZE[1]/PANEL_SIZE[0])
    return mujoco.MjrRect(width-w-12, (height-h)//2, w, h)
