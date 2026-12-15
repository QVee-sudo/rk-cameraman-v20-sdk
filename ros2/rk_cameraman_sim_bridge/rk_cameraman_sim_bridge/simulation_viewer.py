"""ROS 2 仿真观察窗。主线程写入一帧快照，绘图线程只读取已完成的场景和侧栏。"""
import math
from threading import Event, Thread

import glfw
import mujoco
import numpy as np

from rk_cameraman_sim.control.motion import heading_frame
from rk_cameraman_sim.worlds import geom_options
from .trajectory_overlay import TrajectoryOverlay, draw_person_command
from .viewer_panel import ViewerPanel, panel_rect


class SimulationViewer:
    def __init__(self, bridge, manual):
        self.panel = ViewerPanel(bridge)
        sim = bridge.sim
        self.model, self.data = sim._backend.model, sim._backend.data
        self.person = sim._person
        self.manual = manual
        self.trajectories = None
        if bridge.navigation is not None:
            # 仅用于三维显示的出生坐标变换。代价地图和导航始终使用估计里程计。
            initial = sim.truth().state
            _, yaw, _ = heading_frame(initial)
            self.trajectories = TrajectoryOverlay(bridge, sim.observation.odometry,
                                                  initial.base.world_position_m[:2], yaw)
        self.scene = mujoco.MjvScene(self.model, maxgeom=10000)
        self.opt = geom_options()
        self.opt.geomgroup[4] = 1
        self.camera = mujoco.MjvCamera()
        # 跟随场景从人车上方观察，避免室内近墙遮挡。与地图同向，W 朝上、A 朝左。
        self.initial_angles = (0., -70.) if self.person is not None else (135., -24.)
        self.zoom = 1.
        self.pan = np.zeros(3)
        self.pending, self.stopping = Event(), Event()
        self.error = None
        self.angles = self.initial_angles
        self.window = None
        self.worker = Thread(target=self.render, name="v20-viewer")
        self.worker.start()

    def open(self):
        if not glfw.init():
            raise RuntimeError("无法打开图形界面，请检查 DISPLAY 或用 viewer:=false")
        self.window = glfw.create_window(1280, 800, "MuJoCo : RK-Cameraman V20", None, None)
        if not self.window:
            raise RuntimeError("无法创建 MuJoCo 视窗")
        # 慢帧期间按下又松开的 Esc 和 Home 也要响应。
        glfw.set_input_mode(self.window, glfw.STICKY_KEYS, glfw.TRUE)
        glfw.set_cursor_pos_callback(self.window, self.drag)
        glfw.set_scroll_callback(self.window, self.scroll)
        self.cursor = glfw.get_cursor_pos(self.window)

    def drag(self, window, x, y):
        dx, dy = x-self.cursor[0], y-self.cursor[1]
        self.cursor = x, y
        if glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_LEFT):
            azimuth, elevation = self.angles
            self.angles = azimuth-.25*dx, np.clip(elevation-.25*dy, -89.9, 0.)
        elif glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_RIGHT):
            a = math.radians(self.angles[0])
            c, s = math.cos(a), math.sin(a)
            self.pan = self.pan + self.zoom*6./max(1, glfw.get_window_size(window)[1])*np.array(
                (dy*c-dx*s, dy*s+dx*c, 0.))

    def scroll(self, window, dx, dy):
        self.zoom = np.clip(self.zoom * .89**dy, .15, 4.)

    def is_running(self):
        if self.error:
            raise RuntimeError("仿真窗口绘制失败") from self.error
        return not self.stopping.is_set()

    def present(self, observation, frame):
        # 只让观察窗丢帧，不能让慢显示器拖住控制步进或积压图像。
        if self.pending.is_set():
            return
        data, person = self.data, self.person
        self.camera.azimuth, self.camera.elevation = self.angles
        rx, ry = data.body("base_link").xpos[:2]
        if person is None:
            self.camera.lookat[:] = (rx, ry, .35)
            self.camera.distance = 6.*self.zoom
        else:
            px, py = person.body.xpos[:2]
            self.camera.lookat[:] = ((rx+px)/2, (ry+py)/2, .85)
            self.camera.distance = max(7.5, 2.+1.55*math.hypot(px-rx, py-ry))*self.zoom
        self.camera.lookat[:] += self.pan
        mujoco.mjv_updateScene(self.model, data, self.opt, None, self.camera,
                               mujoco.mjtCatBit.mjCAT_ALL, self.scene)
        if self.manual and person is not None:
            draw_person_command(self.scene, person, self.scene.ngeom)
        paths = ()
        if self.trajectories is not None and observation.odometry_valid:
            self.trajectories.draw(self.scene, observation.time_s)
            paths = self.trajectories.visible(observation.time_s)
        self.sidebar = self.panel.compose(observation, frame.rgb if frame is not None else None, paths)
        self.pending.set()

    def render(self):
        renderer = None
        try:
            # 窗口的 OpenGL 上下文始终留在此线程，与仿真线程的离屏相机隔离。
            self.open()
            glfw.make_context_current(self.window)
            glfw.swap_interval(0)
            renderer = mujoco.MjrContext(self.model, mujoco.mjtFontScale.mjFONTSCALE_100)
            while not self.stopping.is_set():
                glfw.poll_events()
                if glfw.window_should_close(self.window) or glfw.get_key(self.window, glfw.KEY_ESCAPE):
                    break
                if glfw.get_key(self.window, glfw.KEY_HOME):
                    self.angles = self.initial_angles
                    self.pan = np.zeros(3)
                    self.zoom = 1.
                if not self.pending.wait(.03) or self.stopping.is_set():
                    continue
                width, height = glfw.get_framebuffer_size(self.window)
                if min(width, height) < 80:
                    self.pending.clear()
                    continue
                rect = panel_rect(width, height)
                view = mujoco.MjrRect(0, 0, rect.left-12, height)
                mujoco.mjr_render(view, self.scene, renderer)
                strip = mujoco.MjrRect(view.width, 0, width-view.width, height)
                mujoco.mjr_rectangle(strip, .067, .114, .169, 1.)
                pixels = np.asarray(self.sidebar.resize((rect.width, rect.height)))
                # OpenGL 的首行在底部，Pillow 的首行在顶部。
                mujoco.mjr_drawPixels(pixels[::-1].ravel(), None, rect, renderer)
                glfw.swap_buffers(self.window)
                self.pending.clear()
        except Exception as exc:
            self.error = exc
        finally:
            if renderer is not None:
                renderer.free()
            self.stopping.set()
            if self.window:
                glfw.destroy_window(self.window)
            glfw.terminate()

    def close(self):
        self.stopping.set()
        self.pending.set()
        self.worker.join()
