"""单人箱体仿真专用。后方无实时传感器，不能移植到实机直接使用。"""
from collections import deque
import math
import os

import numpy as np

from .velocity_safety import NAV2_LETHAL_COST, STOPPED_SPEED_M_S, rotation_is_blocked

REVERSE = (-.14, 0.)
MAX_BACK_M = .075
COAST_M = .04  # 0.14 m/s 下实测发送零速后还有约 4 至 5 厘米余动
TRACE_M = .21  # 包括控制响应及停车余动


def simulated_box():
    return os.getenv("V20_MANUAL") == "1" and os.getenv("V20_SCENE") == "follow-box"


def authorized(velocity, reason):
    return reason == "SHORT_RETREAT" and velocity == REVERSE and simulated_box()


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def corridor_clear(grid, xy, yaw, length):
    """用四条分离轴检查倒退扫过的整块足迹，包括边缘相交的未知方格。"""
    rot = rotation(yaw)
    center = np.asarray(xy) + (.02 - length/2)*rot[:, 0]
    size = np.array([.21 + length/2, .23]) + .006
    radius = abs(rot) @ size
    low, high = grid.indices(center-radius), grid.indices(center+radius)+1
    if (low < 0).any() or (high > grid.costs.shape).any():
        return False
    cells = grid.costs[low[0]:high[0], low[1]:high[1]]
    delta = grid.centers(np.argwhere((cells < 0) | (cells >= NAV2_LETHAL_COST))+low)-center
    h = grid.resolution/2
    world = np.all(abs(delta) <= radius+h, axis=1)
    local = np.all(abs(delta @ rot) <= size+h*abs(rot).sum(axis=0), axis=1)
    return not np.any(world & local)


class ShortRetreat:
    def __init__(self):
        self.history = deque(maxlen=1800)
        self.wait = self.active = self.used_at = None
        self.settle_until = -math.inf
        self.guard = "IDLE"
        self.broken = False

    def observe(self, t, xy, yaw):
        if self.history:
            prev, x, y, _ = self.history[-1]
            if not 0 < t-prev <= .15 or math.dist(xy, (x,y)) > .06:
                self.history.clear()
                self.wait = None
                self.broken = True
        self.history.append((t, *xy, yaw))
        if self.used_at is not None and self.active is None and math.dist(xy, self.used_at) > .5:
            self.used_at = None

    def came_from_here(self, t, xy, yaw):
        if not self.history or t-self.history[-1][0] > .15:
            return False
        rot = rotation(yaw)
        for stamp, x, y, angle in reversed(self.history):
            forward, lateral = (np.array([x, y])-xy) @ rot
            if (t-stamp > 12. or abs(lateral) > .025 or forward > .04
                    or math.cos(angle-yaw) < math.cos(.12)):
                return False
            if forward <= -TRACE_M:
                return True
        return False

    def step(self, t, grid, xy, yaw, speed, spin, turn, allowed, blocked, depth):
        """返回独立恢复动作或 None。原地能转就不退，同一处只准尝试一次。"""
        if self.active is not None:
            start, origin, angle = self.active
            if not allowed or self.broken:
                return self.stop(t, "CANCEL")
            back, side = (origin-np.asarray(xy)) @ rotation(angle)
            if (t-start >= 1.60 or back >= MAX_BACK_M or back < -.04
                    or abs(side) > .02 or math.cos(yaw-angle) < math.cos(.07)
                    or speed > .22 or abs(spin) > .15 or not self.history):
                return self.stop(t, "BOUND")
            if not corridor_clear(grid, xy, yaw, TRACE_M-max(back, 0.)):
                return self.stop(t, "CORRIDOR")
            if not rotation_is_blocked(grid, xy, yaw, spin, turn, drift_m=.035):
                return self.stop(t, "TURN_CLEAR")
            return "SHORT_RETREAT"
        if t < self.settle_until:
            return "RETREAT_STOP"
        self.guard = "IDLE"
        if (not allowed or not blocked or self.used_at is not None or speed > STOPPED_SPEED_M_S or abs(spin) > .08
                or not all(rotation_is_blocked(grid, xy, yaw, spin, w) for w in (-abs(turn), abs(turn)))):
            self.wait = None
            return None
        self.guard = "WAIT_TURN"
        if self.wait is None or self.wait[2]*turn <= 0.:
            self.wait = (t, depth, turn)
        if t-self.wait[0] < .20-1e-7 or depth-self.wait[1] < .19:
            return None
        pos = np.array(xy)
        if not self.came_from_here(t, pos, yaw):
            self.guard = "NO_TRACE"
        elif not corridor_clear(grid, pos, yaw, TRACE_M):
            self.guard = "CORRIDOR"
        elif rotation_is_blocked(grid, pos-(MAX_BACK_M+COAST_M)*rotation(yaw)[:, 0], yaw, 0., turn, drift_m=.035):
            self.guard = "NO_EXIT"
        else:
            self.broken = False
            self.active, self.used_at, self.wait = (t, pos, yaw), pos, None
            self.guard = "BACK"
            return "SHORT_RETREAT"
        return None

    def stop(self, t, reason):
        self.active, self.guard, self.settle_until = None, reason, t+.45
        return "RETREAT_STOP"
