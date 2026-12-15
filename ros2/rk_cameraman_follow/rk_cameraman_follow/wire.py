"""跟拍消息与内部参考之间的无损转换。"""

import math

from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rk_cameraman_follow_interfaces.msg import MotionReference, RunContext
from std_msgs.msg import Header


def stamp(value):
    return Time(sec=int(value // 10**9), nanosec=int(value % 10**9))


def nanos(t):
    return t.sec * 10**9 + t.nanosec


def context_msg(ctx):
    return RunContext(
        session_id=ctx["session"], boot_id=ctx["boot"], epoch=ctx["epoch"], config_id=ctx["config"]
    )


def context_dict(ctx):
    return dict(session=ctx.session_id, boot=ctx.boot_id, epoch=ctx.epoch, config=ctx.config_id)


def path_msg(points, t):
    p = Path(header=Header(stamp=stamp(t), frame_id="odom"))
    for x, y, yaw in points:
        pose = PoseStamped(header=p.header)
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        p.poses.append(pose)
    return p


def reference_msg(r):
    m = MotionReference(
        header=Header(stamp=stamp(r["issued_sim"]), frame_id="odom"),
        context=context_msg(r["context"]),
        request_id=r["id"],
        sequence=r["sequence"],
        action=r["action"],
        source_stamp=stamp(r["source_sim"]),
        expires_stamp=stamp(r["expires_sim"]),
        source_steady_ns=r["source_wall"],
        issued_steady_ns=r["issued_wall"],
        expires_steady_ns=r["expires_wall"],
        core_session_id=r["core"][0],
        core_sequence=r["core"][1],
        core_issued_at=float(r["core"][2]),
        path=path_msg(r["path"], r["issued_sim"]),
        path_xyyaw=[float(v) for p in r["path"] for v in p],
        speed_limit_m_s=float(r["speed_limit"]),
        has_gimbal_target=r["has_gimbal"],
        gimbal_yaw_rad=float(r["gimbal"][0]),
        gimbal_pitch_rad=float(r["gimbal"][1]),
        reason=r["reason"],
    )
    return m


def reference_dict(m):
    flat = list(m.path_xyyaw)
    if len(flat) % 3 or len(flat) > 768 or len(flat) != 3 * len(m.path.poses):
        raise ValueError("PATH_PAIR_SHAPE")
    points = [flat[i : i + 3] for i in range(0, len(flat), 3)]
    if m.path.header.frame_id != "odom" or nanos(m.path.header.stamp) != nanos(m.header.stamp):
        raise ValueError("PATH_FRAME_STAMP")
    for p, (x, y, yaw) in zip(m.path.poses, points):
        q = p.pose.orientation
        if (
            abs(p.pose.position.x - x) > 1e-9
            or abs(p.pose.position.y - y) > 1e-9
            or abs(math.remainder(math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z) - yaw, math.tau)) > 1e-9
        ):
            raise ValueError("PATH_GEOMETRY_MISMATCH")
    return dict(
        context=context_dict(m.context),
        id=m.request_id,
        sequence=m.sequence,
        action=m.action,
        issued_sim=nanos(m.header.stamp),
        source_sim=nanos(m.source_stamp),
        expires_sim=nanos(m.expires_stamp),
        source_wall=m.source_steady_ns,
        issued_wall=m.issued_steady_ns,
        expires_wall=m.expires_steady_ns,
        core=[m.core_session_id, m.core_sequence, m.core_issued_at],
        path=points,
        speed_limit=m.speed_limit_m_s,
        has_gimbal=m.has_gimbal_target,
        gimbal=[m.gimbal_yaw_rad, m.gimbal_pitch_rad],
        reason=m.reason,
    )
