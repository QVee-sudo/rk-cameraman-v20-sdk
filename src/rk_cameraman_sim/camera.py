"""First-person RGB-D with measured gimbal angles and simulation timestamps."""
import math

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from .types import CameraFrame
from .worlds import CAMERA_HEIGHT as HEIGHT, CAMERA_WIDTH as WIDTH, geom_options


CAMERA_HZ = 15
OPENGL_FROM_OPTICAL = np.diag([1., -1., -1., 1.])


def transform(translation, rotation):
    matrix = np.eye(4)
    matrix[:3, :3] = rotation.as_matrix()
    matrix[:3, 3] = translation
    return matrix


class RgbdCamera:
    def __init__(self, model, data, camera_id, control_hz):
        self.model, self.data, self.camera_id = model, data, camera_id
        self._interval = control_hz//CAMERA_HZ
        self._options = geom_options()

        body = int(model.cam_bodyid[camera_id])
        base = model.body("base_link").id
        chain = []
        while body != base:
            if body == 0:
                raise ValueError("follow_rgbd must be mounted on base_link or a descendant")
            if model.body_jntnum[body] > 1:
                raise ValueError("The camera mount supports one hinge per body")
            joint = int(model.body_jntadr[body]) if model.body_jntnum[body] else None
            if joint is not None and model.jnt_type[joint] != mujoco.mjtJoint.mjJNT_HINGE:
                raise ValueError("The camera mount supports hinges")
            at_zero = transform(model.body_pos[body], Rotation.from_quat(model.body_quat[body], scalar_first=True))
            chain.append((at_zero, joint))
            body = int(model.body_parentid[body])
        self._chain = tuple(reversed(chain))
        self._mount = transform(model.cam_pos[camera_id], Rotation.from_quat(model.cam_quat[camera_id], scalar_first=True))
        focal = .5*HEIGHT/math.tan(math.radians(float(model.cam_fovy[camera_id]))/2.)
        self._intrinsics = np.array([[focal, 0., (WIDTH-1)/2], [0., focal, (HEIGHT-1)/2], [0., 0., 1.]])
        self._intrinsics.setflags(write=False)

        self._renderer = mujoco.Renderer(model, height=HEIGHT, width=WIDTH)
        self.reset()

    def _extrinsics(self, observation):
        joint_position = {joint.name: joint.position_rad for joint in observation.joints}
        base_from_mount = np.eye(4)
        for at_zero, joint in self._chain:
            base_from_mount = base_from_mount@at_zero
            if joint is not None:
                motor = self.model.joint(joint)
                reference = self.model.qpos0[self.model.jnt_qposadr[joint]]
                rotation = Rotation.from_rotvec(motor.axis*(joint_position[motor.name]-reference))
                offset = motor.pos-rotation.apply(motor.pos)
                base_from_mount = base_from_mount@transform(offset, rotation)
        return base_from_mount@self._mount@OPENGL_FROM_OPTICAL

    def reset(self):
        self._latest = None
        self._last_cycle = -self._interval

    def read(self, observation, cycle):
        if cycle-self._last_cycle < self._interval:
            return self._latest
        self._renderer.update_scene(self.data, self.camera_id, self._options)
        rgb = self._renderer.render().copy()
        self._renderer.enable_depth_rendering()
        try:
            depth = self._renderer.render().copy()
        finally:
            self._renderer.disable_depth_rendering()
        base_from_optical = self._extrinsics(observation)
        for array in (rgb, depth, base_from_optical):
            array.setflags(write=False)
        self._latest = CameraFrame(observation.time_s, rgb, depth, self._intrinsics, base_from_optical)
        self._last_cycle = cycle
        return self._latest

    def close(self):
        self._renderer.close()
