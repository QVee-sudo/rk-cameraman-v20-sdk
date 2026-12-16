"""组装跟拍、导航和仿真。上层自行管理推理进程、跟拍参数与内部通信。"""

from pathlib import Path
from time import monotonic
from uuid import uuid4

import yaml
from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from rk_cameraman_nav2.bringup import navigation_limits, prediction_horizon, shutdown_on_exit
from rk_cameraman_nav2.velocity_safety import command_limits, NAV_LINEAR_ACCEL_M_S2


FOLLOW = "rk_cameraman_follow"
BRINGUP = "rk_cameraman_bringup"


def robot_config():
    return get_package_share_path(BRINGUP) / "config" / "robot.yaml"


def after_ready(ready_file, actions):
    """轮询就绪信号时让 launch 事件循环继续处理子进程退出。"""
    deadline = monotonic() + 120

    def check(context):
        if context.is_shutdown:
            return []
        if ready_file.is_file():
            return actions
        if monotonic() > deadline:
            raise RuntimeError("等待跟拍应用就绪超时")
        return [TimerAction(period=0.1, actions=[OpaqueFunction(function=check)])]

    return OpaqueFunction(function=check)


def _setup(context, simulation):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    output = Path(value("output_dir")).expanduser().resolve() / uuid4().hex
    output.mkdir(parents=True)
    ready_file = output / "follow.ready"
    speed, _ = navigation_limits(value("max_speed"), None, reference="external_limited")
    speed, yaw = command_limits("guided", speed, yaw_limit=float(value("max_yaw")))
    follow = get_package_share_path(FOLLOW) / "launch" / "follow.launch.py"
    arguments = dict(
        session_dir=str(output),
        ready_file=str(ready_file),
        robot_config=str(robot_config()),
        acceleration_m_s2=str(NAV_LINEAR_ACCEL_M_S2),
        prediction_horizon_s=str(prediction_horizon()),
        model_config=value("model_config"),
        max_speed=str(speed),
        max_yaw=str(yaw),
        follow_distance=value("follow_distance"),
        record=value("record"),
    )
    application = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(follow)), launch_arguments=arguments.items()
    )
    after = []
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
    }
    return [
        *(SetEnvironmentVariable(k, v) for k, v in env.items()),
        LogInfo(msg=f"跟拍会话 {output}，等待上层就绪"),
        GroupAction(actions=[application]),
        after_ready(ready_file, after),
    ]


def launch_description(simulation):
    defaults = yaml.safe_load(robot_config().read_text(encoding="utf-8"))
    args = [
        DeclareLaunchArgument("model_config", default_value="", description="可选跟拍模型配置"),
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
