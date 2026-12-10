"""随包安装的 MJCF 场景及跟拍房间内按脚本运动的人物。"""
import json,os
import math
from pathlib import Path

import mujoco
import numpy as np

from .types import PersonPose, TargetObservation


ASSETS = Path(__file__).resolve().parent/"assets"
ROBOT = ASSETS/"robot"
WORLD_NAMES = ("flat", "track", "follow_room")
CAMERA = "follow_rgbd"
CAMERA_WIDTH, CAMERA_HEIGHT = int(os.environ.get('CAMERAMAN_GIMBAL_WIDTH','320')), int(os.environ.get('CAMERAMAN_GIMBAL_HEIGHT','240'))
if not (80 <= CAMERA_WIDTH <= 1280 and 60 <= CAMERA_HEIGHT <= 720):raise ValueError('Camera dimensions')
PERSON = "follow_person"
ROOM_GROUP = 5
ROBOT_GROUP = 3


def world_path(world):
    if isinstance(world, str) and world in WORLD_NAMES:
        return ASSETS/"worlds"/f"{world}.xml", world
    path = Path(world).expanduser().resolve()
    if not path.is_file():
        raise FileNotFoundError(f"No installed world or MJCF file named {world!r}")
    return path, "flat"


def geom_options():
    options = mujoco.MjvOption()
    options.geomgroup[3:5] = 0
    options.geomgroup[ROOM_GROUP] = 1
    return options


class Person:
    def __init__(self, model, data):
        self.model = model
        self.data = data
        self.body = data.body(PERSON)
        self.mocap_id = model.body(PERSON).mocapid.item()
        self.capsule = model.geom("follow_person_capsule").id
        self.frames = tuple(model.geom(f"follow_walk_{i}").id for i in range(16))
        self.robot_geoms = set(np.flatnonzero(model.geom_group == ROBOT_GROUP))
        self.route = tuple(json.loads((ASSETS/"worlds/follow_route.json").read_text()))
        self.frame = None

    def update(self, time_s):
        for begin, end in zip(self.route, self.route[1:]):
            start_s, x0, y0 = begin
            end_s, x1, y1 = end
            if time_s < end_s or end == self.route[-1]:
                fraction = min(1., max(0., (time_s-start_s)/(end_s-start_s)))
                dx, dy = x1-x0, y1-y0
                yaw = math.atan2(dy, dx) if dx or dy else math.pi/2
                x, y = x0+dx*fraction, y0+dy*fraction
                speed = math.hypot(dx, dy)/(end_s-start_s) if time_s < end_s else 0.
                break
        self._apply_pose(x, y, yaw, max(0., time_s-self.route[1][0]) if speed > 0. else 0.)

    def _apply_pose(self, x, y, yaw, gait_time_s):
        self.data.mocap_pos[self.mocap_id] = (x, y, 0.)
        self.data.mocap_quat[self.mocap_id] = (math.cos(yaw/2), 0., 0., math.sin(yaw/2))
        index = int(gait_time_s*11) % len(self.frames)
        if self.frame != index:
            if self.frame is not None:
                self.model.geom_rgba[self.frames[self.frame], 3] = 0.
            self.model.geom_rgba[self.frames[index], 3] = 1.
            self.frame = index

    @property
    def pose(self):
        x, y = self.body.xpos[:2]
        forward = self.body.xmat.reshape(3, 3)[:, 0]
        return PersonPose(float(x), float(y), math.atan2(forward[1], forward[0]))

    def measure(self):
        distance = np.empty(6)
        clearance = min(mujoco.mj_geomDistance(self.model, self.data, int(g), self.capsule, 5., distance)
                        for g in sorted(self.robot_geoms))
        hits = sum(self.capsule in contact.geom and bool(self.robot_geoms.intersection(contact.geom))
                   for contact in self.data.contact)
        return float(clearance), hits


class Visibility:
    """读取内置仿真场景中的理想相对目标观测。"""

    def __init__(self, model, data, camera, width, height):
        self.model, self.data = model, data
        self.camera = camera
        self.tangent = math.tan(math.radians(float(model.cam_fovy[camera]))/2.)
        self.aspect = width/height
        self.mask = np.zeros(6, dtype=np.uint8)
        self.mask[ROOM_GROUP] = 1
        self.hit_geom = np.empty(1, dtype=np.int32)

    def target(self, time_s, person, axle, heading):
        origin = self.data.cam_xpos[self.camera]
        optical = self.data.cam_xmat[self.camera].reshape(3, 3).T
        for height in (.55, .90, 1.25):
            direction = np.array([person.x_m, person.y_m, height])-origin
            x, y, back = optical @ direction
            depth = -back
            if depth <= 0. or abs(y) > depth*self.tangent or abs(x) > depth*self.tangent*self.aspect:
                continue
            length = np.linalg.norm(direction)
            hit = mujoco.mj_ray(self.model, self.data, origin, direction/length, self.mask, True, -1, self.hit_geom)
            if hit < 0. or hit >= length:
                dx, dy = person.x_m-axle[0], person.y_m-axle[1]
                c, s = math.cos(heading), math.sin(heading)
                return TargetObservation(time_s, c*dx+s*dy, -s*dx+c*dy,
                                         math.remainder(person.yaw_rad-heading, math.tau))
        return None
