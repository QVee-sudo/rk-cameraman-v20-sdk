"""启动机器人仿真、DWB 控制器和碰撞监控器。"""

import atexit
import fcntl
import math
import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from rk_cameraman_nav2.bringup import (
    log_directory,
    navigation_limits,
    navigation_nodes,
    rviz_node,
    shutdown_on_exit,
)

MANUAL_SCENES = ("follow-open", "follow-sight", "follow-box")
FOLLOW_SCENES = ("follow-room", *MANUAL_SCENES)
SCENES = ("flat", "box", "wall", *FOLLOW_SCENES)
BOOLEAN_CHOICES = ("false", "true")


def _setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    scene = value("scene")
    reference = value("reference")
    speed, depth_range = navigation_limits(value("max_speed"), value("depth_range"), reference=reference)
    yaw_limit = float(value("max_yaw")) if value("max_yaw") else None
    duration = float(value("duration"))
    if not math.isfinite(duration) or duration < 0.0:
        raise ValueError("duration must be a nonnegative number")

    domain = context.environment.get("ROS_DOMAIN_ID", "79")
    if not domain.isdecimal() or not 0 <= int(domain) <= 232:
        raise ValueError("ROS_DOMAIN_ID must be in 0–232")
    lock_path = Path(os.environ.get("XDG_RUNTIME_DIR", "/tmp")) / f"v20-nav2-{os.getuid()}-{domain}.lock"
    lock = lock_path.open("a")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as exc:
        lock.close()
        raise RuntimeError(f"ROS domain {domain} already has a V20 navigation stack") from exc
    atexit.register(lock.close)

    output = log_directory(value("output_dir"))
    world = value("world") or ("follow_room" if scene in FOLLOW_SCENES else "track")
    bridge_args = [
        "--world",
        world,
        "--scene",
        scene,
        "--pace",
        "guided",
        "--nav-speed",
        str(speed),
        "--depth-range",
        str(depth_range),
        "--command-source",
        "navigation",
        "--log",
        str(output / "simulation.csv"),
    ]
    if yaw_limit is not None:
        bridge_args.extend(["--nav-yaw", str(yaw_limit)])
    session = context.environment.get("RK_FOLLOW_LOCKSTEP_SESSION")
    lockstep = context.environment.get("RK_FOLLOW_LOCKSTEP") == "1"
    if lockstep:
        if (scene != "follow-room" or reference != "external_limited" or value("hil")
                or value("manual_person") == "true" or not value("person_route")
                or context.environment.get("RK_FOLLOW_FLOW_MODE") != "fix"
                or not session or len(session) != 32 or any(c not in "0123456789abcdef" for c in session)
                or session != output.resolve().parent.name):
            raise ValueError("Visual lockstep requires a dedicated, non-HIL simulator session")
        bridge_args.append("--visual-lockstep")
    if value("hil"):
        bridge_args.extend(["--hil", value("hil")])
    manual_person = value("manual_person") == "true"
    if manual_person:
        if scene not in FOLLOW_SCENES or value("person_route"):
            raise ValueError("人物遥控须使用未指定脚本路线的跟拍场景")
        bridge_args.append("--manual-person")
    if value("person_route"):
        bridge_args.extend(["--person-route", value("person_route")])
    if value("gimbal_rgb") == "true" or scene in FOLLOW_SCENES:
        bridge_args.append("--gimbal-rgb")
    show_viewer = value("viewer") == "true"
    if show_viewer:
        bridge_args.append("--viewer")
    bridge = Node(
        package="rk_cameraman_sim_bridge", executable="simulation", arguments=bridge_args, output="log"
    )
    processes = navigation_nodes(
        output,
        speed,
        depth_range,
        reference=reference, visual_lockstep=lockstep,
        diagnostic_candidates=value("diagnostic_candidates") == "true",
        yaw_limit=yaw_limit,
        namespace=context.launch_configurations.get("ros_namespace", ""),
    )
    actions = [
        SetEnvironmentVariable("ROS_DOMAIN_ID", domain),
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", context.environment.get("ROS_LOCALHOST_ONLY", "1")),
        SetEnvironmentVariable("MUJOCO_GL", context.environment.get("MUJOCO_GL", "egl")),
        SetEnvironmentVariable(
            "OPENBLAS_NUM_THREADS", context.environment.get("OPENBLAS_NUM_THREADS", "1")
        ),
        SetEnvironmentVariable("LP_NUM_THREADS", context.environment.get("LP_NUM_THREADS", "2")),
        LogInfo(msg=f"V20 Nav2 · ROS_DOMAIN_ID={domain} · {output}"),
    ]
    success_reason = "MuJoCo 窗口已关闭" if show_viewer else None
    if lockstep:
        success_reason = "Lockstep ROS horizon settled"
    actions.append(shutdown_on_exit(bridge, success_reason=success_reason))
    actions.extend(shutdown_on_exit(process) for process in processes)
    actions.extend([bridge, *processes])
    if value("rviz") == "true":
        rviz = rviz_node(value("rviz_config"), software=value("rviz_software") == "true")
        if not manual_person:
            actions.append(shutdown_on_exit(rviz, success_reason="RViz 窗口已关闭"))
        actions.append(rviz)
    if duration:
        actions.append(
            TimerAction(period=duration, actions=[EmitEvent(event=Shutdown(reason="Duration reached"))])
        )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("scene", default_value="box", choices=SCENES),
            DeclareLaunchArgument(
                "world", default_value="", description="SDK world name or custom MJCF path"
            ),
            DeclareLaunchArgument("person_route", default_value="", description="可选 JSON 人物时序路点"),
            DeclareLaunchArgument("manual_person", default_value="false", choices=BOOLEAN_CHOICES),
            DeclareLaunchArgument(
                "reference",
                default_value="external",
                choices=("fixed", "external", "visual", "external_limited"),
            ),
            DeclareLaunchArgument(
                "max_speed", default_value="1.30", description="Forward speed limit in m/s"
            ),
            DeclareLaunchArgument("max_yaw", default_value="", description="偏航角速度上限，rad/s"),
            DeclareLaunchArgument(
                "depth_range", default_value="", description="Override depth cutoff in metres"
            ),
            DeclareLaunchArgument(
                "diagnostic_candidates",
                default_value="false",
                choices=BOOLEAN_CHOICES,
                description="保留高速 DWB 候选评估",
            ),
            DeclareLaunchArgument("hil", default_value="", description="HIL YAML profile or loopback"),
            DeclareLaunchArgument("gimbal_rgb", default_value="false", choices=BOOLEAN_CHOICES),
            DeclareLaunchArgument(
                "viewer",
                default_value="false",
                choices=BOOLEAN_CHOICES,
                description="同窗显示 MuJoCo 三维视角、局部代价地图和云台 RGB",
            ),
            DeclareLaunchArgument("rviz", default_value="false", choices=BOOLEAN_CHOICES),
            DeclareLaunchArgument("rviz_config", default_value=""),
            DeclareLaunchArgument("rviz_software", default_value="false", choices=BOOLEAN_CHOICES),
            DeclareLaunchArgument(
                "duration", default_value="0", description="Wall time in seconds, 0 runs until stopped"
            ),
            DeclareLaunchArgument(
                "output_dir", default_value="", description="New directory for simulation CSV logs"
            ),
            OpaqueFunction(function=_setup),
        ]
    )
