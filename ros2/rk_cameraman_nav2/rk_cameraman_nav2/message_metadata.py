"""对高频 ROS 消息只解码导航所需的字段。"""

import struct
from types import SimpleNamespace
from rclpy.serialization import deserialize_message
from std_msgs.msg import Header
from sensor_msgs.msg import PointCloud2
from dwb_msgs.msg import LocalPlanEvaluation
from nav_msgs.msg import Path


def path_stamp(data):
    try:
        header, _, _ = cdr_header_and_array_offset(data)
    except (ValueError, struct.error):
        header = deserialize_message(data, Path).header
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def cdr_header_and_array_offset(data):
    """CDR1 Header 后第一个四字节字段的位置。其他编码由 ROS 完整解码。"""
    if data[:2] not in (b"\x00\x00", b"\x00\x01"):
        raise ValueError("非 CDR1")
    endian = "<" if data[1] else ">"
    sec, nanosec, size = struct.unpack_from(endian + "iII", data, 4)
    end = 16 + size
    if size < 1 or end > len(data) or data[end - 1] != 0:
        raise ValueError("无效 Header")
    frame = data[16 : end - 1].decode("utf-8")
    offset = (end + 3) & ~3
    header = Header()
    header.stamp.sec = sec
    header.stamp.nanosec = nanosec
    header.frame_id = frame
    return header, endian, offset


def cloud_metadata(data):
    try:
        header, endian, offset = cdr_header_and_array_offset(data)
        _, width = struct.unpack_from(endian + "II", data, offset)
        return SimpleNamespace(header=header, width=width)
    except (ValueError, struct.error, UnicodeError):
        return deserialize_message(data, PointCloud2)


def evaluation_metadata(data):
    try:
        header, endian, offset = cdr_header_and_array_offset(data)
        (count,) = struct.unpack_from(endian + "I", data, offset)
        if count > len(data):
            raise ValueError("无效候选数")
        return SimpleNamespace(header=header, twists=range(count))
    except (ValueError, struct.error, UnicodeError):
        return deserialize_message(data, LocalPlanEvaluation)
