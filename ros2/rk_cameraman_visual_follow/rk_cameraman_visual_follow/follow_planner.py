"""将二维视觉运动意图与局部代价地图合成为一条参考路径。"""
import math

import numpy as np

from rk_cameraman_nav2.local_path_guide import local_guide

from .follow_intent import FollowMode
from .reference_path import ReferencePathSettings, build_reference_path


class FollowPlanner:
    def __init__(self, settings=ReferencePathSettings(), *, clearance=.34):
        self.settings = settings
        self.clearance = clearance
        self.reset()

    def reset(self):
        self.side = 0.
        self.detour_heading = None

    def plan(self, pose, intent, grid):
        reference = build_reference_path(pose, intent, self.settings)
        if not reference:
            self.reset()
            return "STOP", ()
        if grid is None:
            return "MAP_UNAVAILABLE", ()
        if intent.mode == FollowMode.TURN_ONLY:
            self.detour_heading = None
            return "VISUAL_ALIGNMENT", reference

        xy = np.asarray(reference)[:, :2]
        status, detour = local_guide(grid, xy, pose[:2], self.side, clearance=self.clearance)
        if status == "REFERENCE_CLEAR":
            self.reset()
            return status, reference
        if status == "CLEARANCE_EXIT":
            # 撤离方向可能离开人物视野。视觉入口仍按受阻语义停车。
            return "PATH_BLOCKED", ()
        if detour is None:
            return status, ()
        if not self.side and status != "PASSAGE":
            forward, deviation = xy[-1]-xy[0], detour[len(detour)//3]-detour[0]
            self.side = math.copysign(1., forward[0]*deviation[1]-forward[1]*deviation[0])
        headings = np.arctan2(*np.diff(detour, axis=0)[:, ::-1].T)
        # 先对准绕行入口再前进，避免车头仍指着箱体时触发前向停车区。
        yaw = pose[2]
        heading = headings[0] if self.detour_heading is None else self.detour_heading
        error = math.remainder(heading-yaw, math.tau)
        if self.detour_heading is not None or abs(error) > .24:
            if intent.bearing_rad is not None:
                # 保留观测余量，避免绕行对正与视觉的云台边缘对正来回切换。
                along_sight = error-intent.bearing_rad
                error = intent.bearing_rad+max(-.22, min(.22, along_sight))
            if abs(error) > (.10 if self.detour_heading is not None else .12):
                delta = math.copysign(min(abs(error), self.settings.max_alignment_yaw_rad), error)
                self.detour_heading = math.remainder(yaw+delta, math.tau)
                return "DETOUR_ALIGNMENT", (pose, (*pose[:2], self.detour_heading))
        self.detour_heading = None
        return status, tuple((x, y, yaw) for (x, y), yaw in zip(detour, np.r_[headings, headings[-1]]))
