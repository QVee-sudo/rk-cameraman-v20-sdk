"""渲染线程负责性能面板。过期数据只显示失联，不能把旧数值当实时值。"""

import os
from collections import deque
from functools import lru_cache
from pathlib import Path
from time import monotonic as now

import glfw
import mujoco
import numpy as np
from OpenGL import GL
from PIL import Image, ImageDraw, ImageFont
from rk_cameraman_sim_bridge.person_teleop import keyboard_velocity
from rk_cameraman_sim_bridge.viewer.simulation_viewer import SimulationViewer
from rk_cameraman_sim_bridge.viewer.viewer_panel import panel_rect

BG = "#0c1725"
CARD = "#152539"
TEXT = "#edf5ff"
GRAY = "#acbed2"
MINT = "#56e4bf"
BLUE = "#62baff"
GOLD = "#ffbe65"
PINK = "#fd86ae"


@lru_cache(None)
def font(size):
    return ImageFont.truetype("NotoSansCJK-Regular.ttc", size, index=2)


@lru_cache(1000)
def label(s, c, size):
    f = font(size)
    bounds = f.getbbox(s)
    im = Image.new("RGBA", (max(1, bounds[2] + 3), size * 2))
    ImageDraw.Draw(im).text((1, size), s, font=f, fill=c, anchor="lm")
    return im


def text(canvas, x, y, s, c=TEXT, size=16):
    im = label(str(s), c, size)
    canvas.paste(im, (x, y - size), im)


def value(x):
    return "—" if x is None else f"{x:.0f}"


def metric(values):
    if not values:
        return "—"
    return "%3.0f    %3.0f    %3.0f" % (values[-1], np.mean(values), np.percentile(values, 99))


def blit(im, x, y, w, h, ctx):
    GL.glDisable(GL.GL_SCISSOR_TEST)
    GL.glDisable(GL.GL_DEPTH_TEST)
    w = w // 4 * 4
    if w <= 0 or h <= 0:
        return
    px = np.array(im.resize((w, h), getattr(Image, "Resampling", Image).BILINEAR))
    mujoco.mjr_drawPixels(px[::-1].ravel(), None, mujoco.MjrRect(x, y, w, h), ctx)


def line(draw, rows, t, idx, limit, x, y, width, color):
    pts = [
        (x + int(width * (1 + (r[0] - t) / 10)), y - int(101 * max(0, min(float(r[idx]) / limit, 1))))
        for r in rows
        if r[0] >= t - 10 and r[idx] != ""
    ]
    if len(pts) > 1:
        draw.line(pts, color, 2)


class Dashboard(SimulationViewer):
    def __init__(self, bridge, manual):
        self.link = bridge
        self.expanded = True
        self.hist = deque(maxlen=200)
        self.speeds = deque(maxlen=200)
        self.fps = 0
        self.rtf = 0
        self.frames = 0
        self.last = now()
        self.prev = 0
        self.refresh = 0
        self.saved = False
        self.video_frame = 0
        self.video_at = 0.0
        self.out = Path(bridge.times.name).parent
        self.t = 0
        self.log = open(self.out / "gui.csv", "w", buffering=1)
        self.log.write("sim_s,wall_s,fps,rtf,expanded,age_p99_ms\n")
        super().__init__(bridge, manual)

    def open(self):
        super().open()
        mode = glfw.get_video_mode(glfw.get_primary_monitor())
        if mode:
            glfw.set_window_size(
                self.window, min(1680, mode.size.width - 64), min(940, mode.size.height - 108)
            )
        glfw.set_window_title(self.window, "V20  |  RK3588 Navigation HIL")
        glfw.set_key_callback(self.window, self.key)

    def key(self, window, key, scan, action, mods):
        if action != glfw.PRESS:
            return
        if key == glfw.KEY_P:
            self.expanded = not self.expanded
        if key == glfw.KEY_M:
            self.link.mark = 1
        if key in (glfw.KEY_EQUAL, glfw.KEY_KP_ADD, glfw.KEY_RIGHT_BRACKET):
            self.link.speed = min(3.5, self.link.speed + 0.25)
        if key in (glfw.KEY_MINUS, glfw.KEY_KP_SUBTRACT, glfw.KEY_LEFT_BRACKET):
            self.link.speed = max(0.25, self.link.speed - 0.25)

    def keys(self):
        pressed = {
            s
            for s in ["w", "a", "s", "d", "space", "up", "down", "left", "right"]
            if glfw.get_key(self.window, getattr(glfw, "KEY_" + s.upper()))
        }
        if not glfw.get_window_attrib(self.window, glfw.FOCUSED):
            pressed.clear()
        self.link.keys = keyboard_velocity(pressed, 1.0)

    def present(self, obs, frame):
        if not self.pending.is_set():
            self.t = obs.time_s
            self.speeds.append(
                (self.t, obs.odometry.forward_speed_m_s, self.link.sim.truth().axle_forward_speed_m_s)
            )
            super().present(obs, frame)

    def charts(self, b, t, age):
        im = Image.new("RGB", (1600, 195), BG)
        d = ImageDraw.Draw(im)
        for x, title in [(24, "纵向速度  /  m/s"), (820, "处理与通信  /  ms")]:
            text(im, x, 25, title, TEXT, 18)
            for y in [58, 108, 159]:
                d.line((x + 40, y, x + 739, y), fill="#33495f")
            text(im, x + 40, 177, "−10 s", GRAY, 13)
            text(im, x + 690, 177, "当前", GRAY, 13)
            text(im, x, 158, "0", GRAY, 14)
        text(im, 24, 59, "4", GRAY, 14)
        text(im, 820, 59, "200", GRAY, 14)
        for i, (title, c) in enumerate(
            [
                ("上层限速", GRAY),
                ("DWB", BLUE),
                ("最终指令", GOLD),
                ("里程计", MINT),
                ("深度", BLUE),
                ("引导裁决", MINT),
                ("传输确认", GOLD),
                ("指令年龄", PINK),
            ]
        ):
            x = (206 if i < 4 else 1050) + (i % 4) * 119
            d.line((x, 25, x + 16, 25), c, 3)
            text(im, x + 20, 25, title, c, 15)
        d.line((694, 25, 710, 25), PINK, 3)
        text(im, 714, 25, "真值", PINK, 15)
        for rows, i, c in [
            (b.trace, 7, GRAY),
            (b.trace, 2, BLUE),
            (b.trace, 3, GOLD),
            (self.speeds, 1, MINT),
            (self.speeds, 2, PINK),
        ]:
            line(d, list(rows), t, i, 4, 64, 159, 699, c)
        for rows, i, c in [
            (b.delay, 1, BLUE),
            (b.trace, 1, MINT),
            (self.hist, 1, GOLD),
            (self.hist, 2, PINK),
        ]:
            line(d, list(rows), t, i, 200, 860, 159, 699, c)
        for x in range(860, 1559, 10):
            d.line((x, 83, x + 4, 83), "#91536b")
        if 0 <= t - b.marker_t <= 10:
            for x in [64, 860]:
                p = x + int(699 * (1 + (b.marker_t - t) / 10))
                d.line((p, 48, p, 160), PINK, 2)
        return im

    def paint(self):
        b = self.link
        t = self.t
        s = b.stats
        fresh = now() - b.seen < 2.0
        ages = [v for k, v in list(b.ages) if now() - k < 10]
        acks = [v for k, v in list(b.acks) if now() - k < 10]
        self.hist.append((t, acks[-1] if acks else "", ages[-1] if ages else ""))
        top = Image.new("RGB", (1600, 56), BG)
        text(top, 20, 28, "V20   /   导航硬件在环", TEXT, 21)
        text(top, 286, 28, "●  RK3588   在线" if fresh else "●  等待板端", MINT if fresh else GOLD, 17)
        text(top, 503, 28, f"仿真 {t:.1f} s     RTF {self.rtf:.2f}     GUI {self.fps:.0f} FPS", GRAY)
        text(
            top,
            911,
            28,
            (
                "WASD  人物    ±  %.2f m/s" % b.speed
                if self.manual
                else "固定参考    /    "
                + {"open": "开阔地", "single": "单箱绕行", "multi": "多障碍", "dense": "密集障碍"}.get(
                    os.getenv("SCENE_VARIANT", "single"), "固定路径"
                )
            ),
            BLUE,
        )
        text(
            top,
            1220,
            28,
            "M  已标记" if t - b.marker_t < 2 else "M  标记",
            PINK if t - b.marker_t < 2 else GRAY,
        )
        text(top, 1340, 28, "P  收起面板     Esc  退出", GRAY)
        im = Image.new("RGB", (660, 660), BG)
        d = ImageDraw.Draw(im)
        for rect in [(4, 4, 304, 235), (4, 240, 304, 492), (4, 497, 304, 654), (310, 4, 654, 654)]:
            d.rounded_rectangle(rect, 10, CARD)
        text(im, 18, 24, "RK3588    /    硬件负载", TEXT, 17)
        text(im, 324, 24, "云台 RGB", TEXT, 17)
        text(im, 493, 24, "固定深度", TEXT, 17)
        im.paste(self.sidebar.crop((16, 42, 336, 282)).resize((158, 122)), (321, 44))
        if b.depth_im is not None:
            a = np.array(
                Image.fromarray(b.depth_im).resize(
                    (158, 122), getattr(Image, "Resampling", Image).NEAREST
                )
            )
            valid = np.isfinite(a) & (a > 0) & (a <= b.sim.depth_range)
            z = np.clip(np.nan_to_num(a) / b.sim.depth_range, 0, 1)
            rgb = np.stack(
                [255 * (1 - z) ** 2, 70 + 165 * np.sin(z * 3.14), 55 + 194 * z], axis=2
            ).astype("uint8")
            rgb[~valid] = [16, 27, 39]
            im.paste(Image.fromarray(rgb), (486, 44))
        text(im, 322, 181, "320 × 240", GRAY, 14)
        text(im, 487, 181, f"{b.depth.rays.shape[1]} × {b.depth.rays.shape[0]}", GRAY, 14)
        text(im, 323, 210, "局部代价地图    /    5 cm", TEXT, 17)
        im.paste(self.sidebar.crop((16, 328, 336, 648)).resize((320, 320)), (322, 228))
        im.paste(self.sidebar.crop((6, 655, 346, 720)).resize((336, 64)), (314, 555))
        text(im, 322, 636, "深度色标   近", GRAY, 14)
        text(im, 426, 636, "橙", GOLD, 14)
        text(im, 457, 636, "→", GRAY, 14)
        text(im, 485, 636, "蓝", BLUE, 14)
        text(im, 512, 636, f"  远  {b.sim.depth_range:.1f} m", GRAY, 14)
        if fresh:
            text(im, 18, 57, f"CPU  {s['load'][0]:.0f}%", MINT, 22)
            text(im, 186, 57, value(s["temp"]) + " °C", GOLD, 21)
            text(im, 18, 88, f"内存    {s['used']} / {s['total']} MiB", GRAY)
            for i, load in enumerate(s["load"][1:]):
                x = 18 + (i % 2) * 145
                y = 116 + (i // 2) * 24
                text(im, x, y, f"{i}   {load:3.0f}%", TEXT, 14)
                d.rectangle((x + 64, y - 3, x + 123, y + 3), "#334960")
                d.rectangle((x + 64, y - 3, x + 64 + int(load * 0.59), y + 3), MINT if i < 4 else BLUE)
            npu = s.get("npu_cores")
            text(
                im,
                18,
                215,
                "NPU  " + (" / ".join(f"{x}%" for x in npu) if npu else "等待采样"),
                GRAY,
                14,
            )
            text(im, 18, 261, "进程", TEXT, 17)
            text(im, 138, 261, "单核 %     RSS MiB", GRAY, 14)
            for j, (k, l) in enumerate(
                [
                    ("depth", "深度处理"),
                    ("controller_serv", "DWB + 地图"),
                    ("local_navigatio", "局部导航"),
                    ("collision_monit", "碰撞监控"),
                    ("bridge", "通信桥"),
                    ("follow_planner", "跟拍规划"),
                    ("vision_rknn", "RKNN 服务"),
                ]
            ):
                y = 284 + 19 * j
                text(im, 18, y, l, TEXT, 15)
                text(im, 146, y, value(s["cpu"].get(k)), MINT)
                text(im, 235, y, value(s["rss"].get(k)), GRAY)
            text(
                im,
                18,
                419,
                "墙钟 Hz ≈3s  超龄 %d/%d" % (sum(x >= 150 for x in ages), len(ages)),
                GRAY,
                14,
            )
            text(im, 18, 443, f"地图发布  {s['hz'][0]:.1f}     DWB  {s['hz'][1]:.1f}", BLUE, 15)
            text(
                im,
                18,
                470,
                f"深度 {s['hz'][2]:.1f}    视觉 {s.get('vision_hz', 0):.1f}",
                TEXT,
                15,
            )
            text(im, 17, 519, "耗时 ms", TEXT)
            text(im, 113, 519, "当前    均值    P99", GRAY, 14)
            for j, (title, vs) in enumerate(
                [
                    ("深度处理", [x[1] for x in b.delay if x[0] >= t - 10]),
                    ("引导裁决", [x[1] for x in b.trace if x[0] >= t - 10]),
                    ("传输确认", acks),
                    ("指令年龄", ages),
                ]
            ):
                text(im, 17, 546 + j * 22, title, GRAY, 14)
                for i, v in enumerate(metric(vs).split()):
                    text(im, 115 + i * 58, 546 + j * 22, v, TEXT, 14)
            if b.trace:
                reason = b.trace[-1][5]
                text(
                    im,
                    16,
                    636,
                    {
                        "PLAN_ACCEPTED": "通行",
                        "DEPTH_STALE": "深度过期",
                        "COMMAND_MISMATCH": "回执未匹配",
                        "REFERENCE_STALE": "参考过期",
                        "NO_ACTIVE_PLAN": "等待规划",
                        "COLLISION_MONITOR_STOP": "碰撞保护",
                        "COMMAND_STALE": "指令过期",
                        "REFERENCE_CLEAR": "参考撤销",
                    }.get(reason, reason)[:25],
                    MINT if reason == "PLAN_ACCEPTED" else GOLD,
                    14,
                )
                text(im, 205, 636, f"{b.trace[-1][3]:.2f} m/s", GOLD, 14)
        else:
            text(im, 18, 80, "等待板端遥测", GOLD)
        self.top = top
        self.right = im
        self.graph = self.charts(b, t, ages)
        self.log.write(
            f"{t},{now()},{self.fps},{self.rtf},{int(self.expanded)},{np.percentile(ages, 99) if ages else -1}\n"
        )

    def render(self):
        ctx = None
        try:
            self.open()
            glfw.make_context_current(self.window)
            glfw.swap_interval(0)
            ctx = mujoco.MjrContext(self.model, mujoco.mjtFontScale.mjFONTSCALE_100)
            while not self.stopping.is_set():
                glfw.poll_events()
                if glfw.window_should_close(self.window) or glfw.get_key(self.window, glfw.KEY_ESCAPE):
                    break
                self.keys()
                if glfw.get_key(self.window, glfw.KEY_HOME):
                    self.angles = self.initial_angles
                    self.pan = np.zeros(3)
                    self.zoom = 1.0
                if not self.pending.wait(0.03):
                    continue
                if self.stopping.is_set():
                    break
                w, h = glfw.get_framebuffer_size(self.window)
                if min(w, h) < 160:
                    self.pending.clear()
                    continue
                self.frames += 1
                dt = now() - self.last
                if dt >= 1:
                    self.fps = self.frames / dt
                    self.rtf = (self.t - self.prev) / dt
                    self.frames = 0
                    self.prev = self.t
                    self.last = now()
                if now() > self.refresh:
                    self.paint()
                    self.refresh = now() + 0.15
                GL.glDisable(GL.GL_SCISSOR_TEST)
                mujoco.mjr_rectangle(mujoco.MjrRect(0, 0, w, h), 0.05, 0.09, 0.14, 1.0)
                if self.expanded:
                    scale = min(w / 1600, h / 910)
                    rh = int(660 * scale)
                    sw = rh // 4 * 4
                    top = int(56 * scale)
                    bt = int(195 * scale)
                    side_y = bt + (h - top - bt - rh) // 2
                    mujoco.mjr_render(mujoco.MjrRect(0, bt, w - sw - 6, h - bt - top), self.scene, ctx)
                    blit(self.top, 0, h - top, w, top, ctx)
                    blit(self.right, w - sw, side_y, sw, rh, ctx)
                    blit(self.graph, 0, 0, w, bt, ctx)
                else:
                    rect = panel_rect(w, h)
                    mujoco.mjr_render(mujoco.MjrRect(0, 0, rect.left - 12, h), self.scene, ctx)
                    blit(self.sidebar, rect.left, rect.bottom, rect.width, rect.height, ctx)
                if (
                    os.getenv("HIL_CAPTURE")
                    and not self.saved
                    and self.t >= float(os.environ["HIL_CAPTURE"])
                ):
                    rgb = np.empty((h, w, 3), np.uint8)
                    mujoco.mjr_readPixels(rgb.ravel(), None, mujoco.MjrRect(0, 0, w, h), ctx)
                    Image.fromarray(rgb[::-1]).save(self.out / "screen.png")
                    self.saved = True
                if os.getenv("HIL_VIDEO_FRAMES") == "1" and now() >= self.video_at:
                    # 仅交付演示录制，取当前完整窗口帧，不捕获桌面其他窗口。
                    folder = self.out / "video_frames"
                    folder.mkdir(exist_ok=True)
                    rgb = np.empty((h, w, 3), np.uint8)
                    mujoco.mjr_readPixels(rgb.ravel(), None, mujoco.MjrRect(0, 0, w, h), ctx)
                    Image.fromarray(rgb[::-1]).save(
                        folder / f"frame{self.video_frame:05d}.jpg", quality=85
                    )
                    self.video_frame += 1
                    self.video_at = now() + 0.10
                glfw.swap_buffers(self.window)
                self.pending.clear()
        except Exception as e:
            self.error = e
        finally:
            if ctx:
                ctx.free()
            if self.window:
                glfw.destroy_window(self.window)
            glfw.terminate()
            self.stopping.set()
