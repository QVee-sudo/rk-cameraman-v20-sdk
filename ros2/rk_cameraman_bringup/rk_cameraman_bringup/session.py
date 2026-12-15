"""统一分配会话、模型和参数。等待推理服务与跟拍节点就绪后再启动仿真时钟。"""

import json
import math
import os
from pathlib import Path
from time import monotonic
from uuid import uuid4

import yaml
from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from rk_cameraman_follow.configuration import config_id, load_profile
from rk_cameraman_follow.planning.follow_distance import simulation_target_scale
from rk_cameraman_nav2.bringup import navigation_limits, shutdown_on_exit
from rk_cameraman_nav2.velocity_safety import command_limits, NAV_LINEAR_ACCEL_M_S2


FOLLOW = "rk_cameraman_follow"
BRINGUP = "rk_cameraman_bringup"


def config(package, name):
    path = get_package_share_path(package) / "config" / name
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def wait_for(ready, timeout, label, actions):
    """轮询就绪信号时让 launch 事件循环继续处理子进程退出。"""
    deadline = monotonic() + timeout

    def check(context):
        if context.is_shutdown:
            return []
        if ready():
            return actions
        if monotonic() > deadline:
            raise RuntimeError(f"等待{label}超时")
        return [TimerAction(period=0.1, actions=[OpaqueFunction(function=check)])]

    return OpaqueFunction(function=check)


def _setup(context, simulation):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    runtime = Path(value("model_config")).expanduser().resolve()
    if not runtime.is_file():
        raise FileNotFoundError(f"缺少模型配置 {runtime}，请按 models/README.md 准备模型。")
    session = uuid4().hex
    output = Path(value("output_dir")).expanduser().resolve() / session
    output.mkdir(parents=True)
    channel = Path("/tmp") / f"rk-follow-{session}.sock"
    profile = config(FOLLOW, "tracking.yaml") | config(FOLLOW, "following.yaml")
    speed, _ = navigation_limits(value("max_speed"), None, reference="external_limited")
    speed, yaw = command_limits("guided", speed, yaw_limit=float(value("max_yaw")))
    planner = config("rk_cameraman_nav2", "nav2_params.yaml")["controller_server"]["ros__parameters"][
        "FollowPath"
    ]
    robot = config(BRINGUP, "robot.yaml")
    profile.update(
        max_speed_m_s=speed,
        max_yaw_rad_s=yaw,
        manual_session=True,
        keep_frames=value("record") == "true",
        target_height_fraction=simulation_target_scale(float(value("follow_distance"))),
        acceleration_m_s2=NAV_LINEAR_ACCEL_M_S2,
        prediction_horizon_s=planner["sim_time"],
        gimbal_limits_rad=[math.radians(v) for v in robot["gimbal_limits_deg"]],
        gimbal_rates_rad_s=robot["gimbal_rates_rad_s"],
        publish_turn_visibility=False,
    )
    settings = output / "profile.yaml"
    settings.write_text(yaml.safe_dump(profile, sort_keys=False))
    ctx = output / "context.json"
    ctx.write_text(
        json.dumps(
            dict(session=session, boot=uuid4().hex, epoch=1, config=config_id(load_profile(settings)))
        )
    )
    shared = ["--config", str(settings), "--context", str(ctx)]
    server = Node(
        package=FOLLOW,
        executable="inference_server",
        output="screen",
        arguments=[
            "--runtime",
            str(runtime),
            "--out",
            str(output / "model"),
            "--image-root",
            str(output.parent),
        ],
    )
    follow = Node(
        package=FOLLOW,
        executable="follow_planner",
        output="screen",
        arguments=shared + ["--out", str(output)],
    )
    bridge = Node(
        package=FOLLOW,
        executable="follow_bridge",
        output="screen",
        arguments=shared + ["--log", str(output / "adapter.csv")],
    )
    after = [shutdown_on_exit(bridge), bridge]
    if simulation:
        world = value("world")
        start = get_package_share_path(BRINGUP) / "launch/simulation.launch.py"
        arguments = dict(
            scene="follow-room",
            world=world,
            reference="external_limited",
            manual_person="true",
            viewer=value("viewer"),
            max_speed=str(speed),
            max_yaw=str(yaw),
            output_dir=str(output / "navigation"),
            duration=value("duration"),
        )
        after.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(start)), launch_arguments=arguments.items()
            )
        )
        if value("teleop") == "true":
            panel = Node(
                package="rk_cameraman_sim_bridge",
                executable="person_teleop",
                output="screen",
                arguments=["--speed", value("person_speed"), "--follow-distance-control"],
            )
            after.extend([shutdown_on_exit(panel, success_reason="人物遥控已关闭"), panel])
    if value("record") == "true":
        from .recording import TOPICS

        recorder = ExecuteProcess(
            cmd=["ros2", "bag", "record", "--use-sim-time", "-o", str(output / "rosbag"), *TOPICS],
            output="log",
            sigterm_timeout="15",
        )
        after.extend([shutdown_on_exit(recorder), recorder])
    # 同一 ROS 域中的全部进程共用时钟与命令源。启动前不发布任何底盘指令。
    env = {
        "ROS_DOMAIN_ID": context.environment.get("ROS_DOMAIN_ID", "79"),
        "ROS_LOCALHOST_ONLY": context.environment.get("ROS_LOCALHOST_ONLY", "1"),
        "OPENBLAS_NUM_THREADS": "1",
        "OMP_NUM_THREADS": "1",
        "LP_NUM_THREADS": "2",
        "CAMERAMAN_MODEL_SOCKET": str(channel),
    }
    return [
        *(SetEnvironmentVariable(k, v) for k, v in env.items()),
        LogInfo(msg=f"跟拍会话 {output}，等待推理服务就绪"),
        shutdown_on_exit(server),
        server,
        wait_for(
            channel.is_socket,
            90,
            "推理服务",
            [
                shutdown_on_exit(follow),
                follow,
                wait_for((output / "planner.ready").is_file, 20, "跟拍应用", after),
            ],
        ),
    ]


def launch_description(simulation):
    defaults = config(BRINGUP, "robot.yaml")
    args = [
        DeclareLaunchArgument(
            "model_config",
            default_value=os.environ.get(
                "RK_CAMERAMAN_MODEL_RUNTIME", "~/.config/rk_cameraman/model-runtime.json"
            ),
        ),
        DeclareLaunchArgument("output_dir", default_value="~/.ros/rk_cameraman"),
        DeclareLaunchArgument("max_speed", default_value=str(defaults["max_speed_m_s"])),
        DeclareLaunchArgument("max_yaw", default_value=str(defaults["max_yaw_rad_s"])),
        DeclareLaunchArgument("follow_distance", default_value=str(defaults["follow_distance_m"])),
        DeclareLaunchArgument("record", default_value="false", choices=["true", "false"]),
    ]
    if simulation:
        args.extend(
            [
                DeclareLaunchArgument("world", default_value="big_spring_park"),
                DeclareLaunchArgument("viewer", default_value="true", choices=["true", "false"]),
                DeclareLaunchArgument("teleop", default_value="true", choices=["true", "false"]),
                DeclareLaunchArgument("person_speed", default_value=str(defaults["person_speed_m_s"])),
                DeclareLaunchArgument(
                    "duration", default_value="0", description="仿真进程墙钟时长上限，零表示手动退出"
                ),
            ]
        )
    return LaunchDescription([*args, OpaqueFunction(function=_setup, kwargs={"simulation": simulation})])
