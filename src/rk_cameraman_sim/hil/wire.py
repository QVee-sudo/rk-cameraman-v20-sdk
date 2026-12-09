"""在单条可靠的硬件在环字节流上传输长度受限的 JSON 消息。"""
from dataclasses import astuple, dataclass
import hashlib
import json
import math
from pathlib import Path

from ..control.control_api import ImuState, JOINT_NAMES, JointState
from ..control.sensor_state import SensorFrame
from ..types import MotionCommand, MotionSetpoint, Observation, Odometry, JointReading, Pose, SafetyStop


VERSION = 3
MAX_LINE = 8192
ASSET_FILES = (
    "assets/profiles/default.json", "assets/robot/config/dynamics.yaml",
    "assets/robot/config/joints.yaml", "assets/robot/config/closed_loop_constraints.yaml",
)
GUARDS = frozenset(f"{joint}:{kind}" for joint in JOINT_NAMES for kind in ("speed", "torque"))
PHASES = frozenset(("off", "drive", "balance", "settle", "rise", "capture", "neutral", "paused"))


def _fingerprint_paths(root):
    return (*ASSET_FILES, "types.py", "hil/wire.py", "hil/worker.py",
            *(str(path.relative_to(root)) for path in sorted((root/"control").glob("*.py"))))


def worker_files():
    root = Path(__file__).resolve().parents[1]
    return ("__init__.py", "hil/__init__.py", *_fingerprint_paths(root))


def fingerprint():
    root = Path(__file__).resolve().parents[1]
    paths = _fingerprint_paths(root)
    digest = hashlib.sha256()
    for path in paths:
        digest.update(path.encode()+b"\0")
        digest.update(hashlib.sha256((root/path).read_bytes()).digest())
    return digest.hexdigest()


def frame_bytes(message):
    data = json.dumps(message, separators=(",", ":"), allow_nan=False).encode()+b"\n"
    if len(data) > MAX_LINE:
        raise ValueError("HIL frame exceeds size limit")
    return data


def decode(data):
    if len(data) > MAX_LINE or not data.endswith(b"\n"):
        raise ValueError("Invalid HIL frame length")
    message = json.loads(data)
    if not isinstance(message, dict):
        raise ValueError("Expected a HIL message object")
    return message


def finite(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("HIL expected a finite number")
    return value


def vector(values, size):
    if not isinstance(values, (list, tuple)) or len(values) != size:
        raise ValueError("HIL vector length mismatch")
    return tuple(map(finite, values))


def pack_command(cmd):
    if cmd is None:
        return None
    safety = cmd.safety_stop
    return (cmd.speed_m_s, cmd.yaw_rate_rad_s, cmd.hip_deg, cmd.gimbal_yaw_rad, cmd.gimbal_pitch_rad,
            cmd.level_roll, cmd.stamp_s, cmd.source, cmd.valid,
            None if safety is None else (safety.active, safety.reason, safety.rapid), cmd.sequence)


def unpack_command(values):
    if values is None:
        return None
    if not isinstance(values, list) or len(values) != 11 or type(values[5]) is not bool:
        raise ValueError("HIL motion command shape mismatch")
    speed, yaw, hip, pan, tilt = vector(values[:5], 5)
    level, stamp, source, valid, safety, sequence = values[5:]
    if safety is not None and (not isinstance(safety, list) or len(safety) != 3):
        raise ValueError("HIL safety status shape mismatch")
    return MotionCommand(speed, yaw, hip, level, pan, tilt,
                         None if stamp is None else finite(stamp), source, valid,
                         None if safety is None else SafetyStop(*safety), sequence)


@dataclass(frozen=True)
class FeedbackFrame(SensorFrame):
    guards: tuple[str, ...]


def pack_frame(frame, guards):
    return (frame.step_index, frame.time_s, [j.position_rad for j in frame.joints],
            [j.velocity_rad_s for j in frame.joints], frame.imu.specific_force_m_s2,
            frame.imu.angular_velocity_rad_s, guards)


def unpack_frame(values, physics_hz):
    if not isinstance(values, list) or len(values) != 7:
        raise ValueError("HIL sensor frame shape mismatch")
    step, t, positions, velocities, accel, gyro, guards = values
    if type(step) is not int or step < 0 or not math.isclose(finite(t), step/physics_hz, abs_tol=1e-7):
        raise ValueError("HIL sensor timestamp does not match the physics tick")
    if not isinstance(guards, list) or len(guards) > len(GUARDS) or any(g not in GUARDS for g in guards):
        raise ValueError("HIL motor guard flags are invalid")
    joints = tuple(JointState(n, p, v, 0.) for n, p, v in zip(JOINT_NAMES, vector(positions, 6), vector(velocities, 6)))
    return FeedbackFrame(step, t, joints, ImuState(vector(accel, 3), vector(gyro, 3)), tuple(guards))


def pack_observation(obs):
    odom = obs.odometry
    return (obs.step_index, obs.time_s, obs.base_in_odom.position_m, obs.base_in_odom.quaternion_wxyz,
            (odom.x_m, odom.y_m, odom.yaw_rad, odom.forward_speed_m_s, odom.left_speed_m_s, odom.yaw_rate_rad_s),
            pack_command(obs.command), obs.speed_reference_m_s, obs.yaw_reference_rad_s, obs.odometry_valid,
            None if obs.motion_reference is None else astuple(obs.motion_reference))


def unpack_observation(values, frame, guards, physics_hz):
    if not isinstance(values, list) or len(values) != 10:
        raise ValueError("HIL observation shape mismatch")
    step, t, position, attitude, odom, command, speed_ref, yaw_ref, valid, motion_ref = values
    if type(step) is not int or step != frame.step_index or abs(finite(t)-step/physics_hz) > 1e-7:
        raise ValueError("HIL observation is not from the submitted sensor tick")
    if type(valid) is not bool or command is None:
        raise ValueError("HIL observation flags are invalid")
    joints = tuple(JointReading(j.name, j.position_rad, j.velocity_rad_s) for j in frame.joints)
    return Observation(step, t, Odometry(t, *vector(odom, 6)), Pose(vector(position, 3), vector(attitude, 4)),
                       frame.imu, joints, unpack_command(command), finite(speed_ref), finite(yaw_ref), guards, valid,
                       None if motion_ref is None else MotionSetpoint(*vector(motion_ref, 8)))
