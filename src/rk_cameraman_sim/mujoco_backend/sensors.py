"""用于传感器反馈的具名 MuJoCo 编码器与 IMU 通道。"""
from ..control.control_api import ImuState, JOINT_NAMES, JointState
from ..control.sensor_state import SensorFrame


class SensorReader:
    """仅绑定 MJCF 中具名的传感器通道，隔离位姿、接触及刚体速度真值。"""

    def __init__(self, data):
        self.joints = tuple((name, data.sensor(f"{name}_position").data,
                             data.sensor(f"{name}_velocity").data) for name in JOINT_NAMES)
        self.acceleration = data.sensor("base_imu_accel").data
        self.gyro = data.sensor("base_imu_gyro").data

    def sample(self, step, time_s):
        joints = tuple(JointState(name, p.item(), v.item(), 0.) for name, p, v in self.joints)
        return SensorFrame(step, time_s, joints,
                           ImuState(tuple(self.acceleration), tuple(self.gyro)))
