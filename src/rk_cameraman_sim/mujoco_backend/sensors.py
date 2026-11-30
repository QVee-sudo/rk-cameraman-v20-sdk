"""Named MuJoCo encoder and IMU channels for sensor feedback."""
from ..control.control_api import ImuState, JOINT_NAMES, JointState
from ..control.sensor_state import SensorFrame


class SensorReader:
    """Bind only named MJCF sensors. No pose, contact, or rigid-body velocity views."""

    def __init__(self, data):
        self.joints = tuple((name, data.sensor(f"{name}_position").data,
                             data.sensor(f"{name}_velocity").data) for name in JOINT_NAMES)
        self.acceleration = data.sensor("base_imu_accel").data
        self.gyro = data.sensor("base_imu_gyro").data

    def sample(self, step, time_s):
        joints = tuple(JointState(name, p.item(), v.item(), 0.) for name, p, v in self.joints)
        return SensorFrame(step, time_s, joints,
                           ImuState(tuple(self.acceleration), tuple(self.gyro)))
