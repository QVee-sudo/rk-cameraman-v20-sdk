"""V20 planar four-bar geometry in the ROS base axes, shared by simulators."""
from dataclasses import dataclass

import numpy as np
import yaml

SIDES = ("left", "right")


def xz(vector):
    return np.asarray(vector)[[0, 2]]


def cross(a, b):
    return a[0] * b[1] - a[1] * b[0]


def pitch(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, s], [-s, c]])


def angle_between(start, end):
    # Positive ROS rotation about +Y is clockwise in the X/Z plane.
    return np.arctan2(-cross(start, end), start @ end)


@dataclass(frozen=True)
class Leg:
    a: np.ndarray
    b: np.ndarray
    c0: np.ndarray
    d0: np.ndarray
    w0: np.ndarray
    wheel_y: float
    cad_zero_deg: float
    branch: float

    def solve(self, hip_q):
        """Return auxiliary/knee coordinates and XYZ wheel center in the base."""
        c = self.a + pitch(hip_q) @ (self.c0 - self.a)
        bd, cd = np.linalg.norm(self.d0 - self.b), np.linalg.norm(self.d0 - self.c0)
        b_to_c = c - self.b
        length = np.linalg.norm(b_to_c)
        direction = b_to_c / length
        chord = (bd**2 - cd**2 + length**2) / (2 * length)
        height_squared = bd**2 - chord**2
        if height_squared <= 0:
            raise ValueError(f"Four-bar has no nonsingular assembly at hip q={hip_q:g}")
        # Use the signed intersection measured in the source CAD assembly.
        d = self.b + chord * direction + self.branch * np.sqrt(height_squared) * np.array(
            [-direction[1], direction[0]])
        auxiliary = angle_between(self.d0 - self.b, d - self.b)
        shin = angle_between(self.d0 - self.c0, d - c)
        w = c + pitch(shin) @ (self.w0 - self.c0)
        return auxiliary, shin - hip_q, np.array([w[0], self.wheel_y, w[1]])


def load_legs(source):
    joints = yaml.safe_load((source / "config/joints.yaml").read_text())
    closures = yaml.safe_load((source / "config/closed_loop_constraints.yaml").read_text())
    origins = joints["link_frame_origins_ros_m"]
    by_name = {row["name"]: row for row in joints["joints"]}
    legs = {}
    for side, closure in zip(SIDES, closures["constraints"], strict=True):
        assert closure["name"] == f"{side}_closure_joint"
        a, b, c, w = [np.asarray(origins[f"{side}_{part}"]) for part in ("thigh", "auxiliary", "shin", "wheel")]
        d = b + closure["parent_origin_xyz_m"]
        np.testing.assert_allclose(d, c + closure["child_origin_xyz_m"], rtol=0, atol=1e-11)
        a, b, c, d, wheel = map(xz, (a, b, c, d, w))
        zero = by_name[f"{side}_hip_joint"]["zero"]["design_hip_angle_at_cad_zero_deg"]
        legs[side] = Leg(a, b, c, d, wheel, w[1], zero, np.sign(cross(c - b, d - b)))
    return legs
