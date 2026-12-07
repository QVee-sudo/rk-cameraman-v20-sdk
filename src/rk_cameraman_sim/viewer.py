"""键盘操作界面与外部调用共用同一个仿真步进方法。"""
import math
import time

import glfw
import mujoco

from .types import MotionCommand
from .worlds import geom_options


def pressed(window, key):
    return glfw.get_key(window, key) == glfw.PRESS


class KeyboardSpeed:
    def __init__(self, cap, dt):
        self.cap, self.dt = cap, dt
        self.speed = 0.
        self.was_driving = False
        self.braking = False
        self._brake_pending = False

    def request_brake(self):
        self._brake_pending = True

    def update(self, direction, brake, speed_reference):
        brake = brake or self._brake_pending
        self._brake_pending = False
        self.braking = brake
        if brake:
            self.speed = 0.
        elif direction:
            self.speed = direction * self.cap
        else:
            if self.was_driving:
                # 松开行驶键时，从当前速度参考开始逐渐收回指令。
                self.speed = max(-self.cap, min(self.cap, speed_reference))
            self.speed = math.copysign(max(0., abs(self.speed) - .40 * self.dt), self.speed)
        self.was_driving = bool(direction) and not brake
        return self.speed


def show(sim, duration_s=None, *, speed_m_s=.2):
    if not glfw.init():
        raise RuntimeError("Open a graphical desktop or use --headless")
    window = None
    renderer = None
    try:
        window = glfw.create_window(1120, 700, "RK-Cameraman V20", None, None)
        if window is None:
            raise RuntimeError("Could not open the MuJoCo window")
        glfw.make_context_current(window)
        glfw.swap_interval(1)
        model, data = sim._backend.model, sim._backend.data
        speed_cap = min(speed_m_s, sim._controller.ref.speed_limit)
        camera = mujoco.MjvCamera()
        camera.distance, camera.azimuth, camera.elevation = 1.7, 135., -18.
        options = geom_options()
        scene = mujoco.MjvScene(model, maxgeom=10000)
        renderer = mujoco.MjrContext(model, mujoco.mjtFontScale.mjFONTSCALE_150)
        pool = mujoco.MjvPerturb()
        step_s = 1./sim.control_hz
        keyboard = KeyboardSpeed(speed_cap, step_s)

        def on_key(_window, key, _scancode, action, _mods):
            if key == glfw.KEY_SPACE and action == glfw.PRESS:
                keyboard.request_brake()

        glfw.set_key_callback(window, on_key)
        started = previous = time.monotonic()
        pending, hip = 0., 45.
        reset_held = False
        while not glfw.window_should_close(window):
            glfw.poll_events()
            current = time.monotonic()
            if duration_s is not None and current-started >= duration_s:
                break
            focused = glfw.get_window_attrib(window, glfw.FOCUSED)
            keys = lambda key: bool(focused and pressed(window, key))
            if keys(glfw.KEY_ESCAPE):
                break
            reset = keys(glfw.KEY_R)
            if reset and not reset_held:
                sim.reset()
                hip = 45.
                keyboard = KeyboardSpeed(speed_cap, step_s)
            reset_held = reset
            forward = int(keys(glfw.KEY_W))-int(keys(glfw.KEY_S))
            turn = int(keys(glfw.KEY_A))-int(keys(glfw.KEY_D))
            lift = int(keys(glfw.KEY_E))-int(keys(glfw.KEY_Q))
            brake = not focused or keys(glfw.KEY_SPACE)
            pending += min(.05, current-previous)
            previous = current
            while pending >= step_s:
                hip = max(43., min(47., hip+lift*step_s))
                speed = keyboard.update(forward, brake, sim.observation.speed_reference_m_s)
                sim.step(MotionCommand(speed, 0. if keyboard.braking else .55*turn, hip))
                pending -= step_s

            camera.lookat[:] = (*data.body("base_link").xpos[:2], .24)
            camera.type = (mujoco.mjtCamera.mjCAMERA_FIXED if sim._camera_id >= 0 and keys(glfw.KEY_C)
                           else mujoco.mjtCamera.mjCAMERA_FREE)
            camera.fixedcamid = sim._camera_id
            mujoco.mjv_updateScene(model, data, options, pool, camera, mujoco.mjtCatBit.mjCAT_ALL, scene)
            scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False
            width, height = glfw.get_framebuffer_size(window)
            viewport = mujoco.MjrRect(0, 0, width, height)
            mujoco.mjr_render(viewport, scene, renderer)
            state = sim.observation
            help_text = "W/S: drive (release to slow)   A/D: turn\nQ/E: posture   Space: brake\nC: camera   R: reset   Esc: exit"
            status = (f"{state.time_s:.2f} s   {state.odometry.forward_speed_m_s:+.2f} m/s\n"
                      f"Speed cap {speed_cap:.2f} m/s")
            if sim._hil is not None:
                status += "\nHIL controller connected" if not sim._hil.pending_reset else "\nHIL waiting for board"
            if sim.recovery_phase != "off":
                odom = "valid" if state.odometry_valid else "suspended"
                status += f"\nRecovery: {sim.recovery_phase}   Odometry: {odom}"
                if sim.recovery_reason:
                    status += f"\n{sim.recovery_reason}"
            mujoco.mjr_overlay(mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                               viewport, help_text, status, renderer)
            glfw.swap_buffers(window)
    finally:
        if renderer is not None:
            renderer.free()
        if window is not None:
            glfw.destroy_window(window)
        glfw.terminate()
