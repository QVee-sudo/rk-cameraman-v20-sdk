"""跟拍侧独立管理模型、协议桥和就绪顺序。只向外部交付公共接口。"""

import json
import math
import os
from pathlib import Path
from time import monotonic
from uuid import uuid4

import yaml
from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from rk_cameraman_follow.configuration import config_id, load_profile
from rk_cameraman_follow.planning.follow_distance import simulation_target_scale

FOLLOW = "rk_cameraman_follow"


def unexpected_exit(event, context):
    if not context.is_shutdown:
        raise RuntimeError(f"{event.process_name} 意外退出，退出码 {event.returncode}")
    return []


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


def _setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    default_model = os.getenv("RK_CAMERAMAN_MODEL_RUNTIME", "~/.config/rk_cameraman/model-runtime.json")
    runtime = Path(value("model_config") or default_model).expanduser().resolve()
    if not runtime.is_file():
        raise FileNotFoundError(f"缺少模型配置 {runtime}，请按 models/README.md 准备模型。")
    output = Path(value("session_dir"))
    session = output.name
    channel = Path("/tmp") / f"rk-follow-{session}.sock"
    config = get_package_share_path(FOLLOW) / "config"
    profile = yaml.safe_load((config / "tracking.yaml").read_text())
    profile.update(yaml.safe_load((config / "following.yaml").read_text()))
    robot = yaml.safe_load(Path(value("robot_config")).read_text())
    profile.update(
        max_speed_m_s=float(value("max_speed")),
        max_yaw_rad_s=float(value("max_yaw")),
        manual_session=True,
        keep_frames=value("record") == "true",
        target_height_fraction=simulation_target_scale(float(value("follow_distance"))),
        acceleration_m_s2=float(value("acceleration_m_s2")),
        prediction_horizon_s=float(value("prediction_horizon_s")),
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
        on_exit=unexpected_exit,
        executable="inference_server",
        additional_env={"CAMERAMAN_MODEL_SOCKET": str(channel)},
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
        on_exit=unexpected_exit,
        executable="follow_planner",
        additional_env={"CAMERAMAN_MODEL_SOCKET": str(channel)},
        output="screen",
        arguments=shared + ["--out", str(output)],
    )
    bridge = Node(
        package=FOLLOW,
        on_exit=unexpected_exit,
        executable="follow_bridge",
        output="screen",
        arguments=shared + ["--log", str(output / "adapter.csv"), "--ready-file", value("ready_file")],
    )
    return [
        server,
        wait_for(channel.is_socket, 90, "推理服务", [
            follow,
            wait_for((output / "planner.ready").is_file, 20, "跟拍应用", [bridge]),
        ]),
    ]


def generate_launch_description():
    # 由统一入口传入会话目录和车辆边界，跟拍包不读取导航或仿真包的配置。
    required = (
        "session_dir", "ready_file", "robot_config", "max_speed", "max_yaw",
        "acceleration_m_s2", "prediction_horizon_s", "follow_distance",
    )
    return LaunchDescription([
        *(DeclareLaunchArgument(name) for name in required),
        DeclareLaunchArgument("model_config", default_value=""),
        DeclareLaunchArgument("record", default_value="false", choices=["true", "false"]),
        OpaqueFunction(function=_setup),
    ])
