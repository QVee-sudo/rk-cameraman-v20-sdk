"""记录用于人工跟随验收的话题，以仿真时钟对齐。"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration


TOPICS = (
    "/clock", "/tf", "/tf_static", "/odom", "/avoidance/odometry_valid",
    "/gimbal/joint_states", "/gimbal/command", "/gimbal_rgb/image", "/gimbal_rgb/camera_info",
    "/visual_follow/annotated", "/visual_follow/status", "/base_depth/image", "/base_depth/camera_info",
    "/avoidance/reference_path", "/avoidance/reference_speed_limit",
    "/avoidance/controller_speed_limit", "/avoidance/guided_path", "/avoidance/selected_trajectory",
    "/local_costmap/costmap", "/avoidance/stop_polygon", "/avoidance/status",
    "/avoidance/cmd_vel_raw", "/avoidance/cmd_vel_filtered", "/avoidance/cmd_vel_rotation_filtered",
    "/avoidance/passage_stop_polygon", "/avoidance/cmd_vel_passage_filtered",
    "/avoidance/motion_command", "/cmd_vel", "/simulation/recovery_state",
    "/simulation/person/cmd_vel", "/simulation/person/pose", "/acceptance/event",
)


def setup(context):
    output = Path(LaunchConfiguration("bag_path").perform(context)).expanduser().resolve()
    if output.exists():
        raise ValueError(f"录包目录已存在，请使用新路径：{output}")
    # Humble 根据发布者选择 QoS，可接收图像的 BestEffort 和晚加入时缓存的静态 TF。
    recorder = ExecuteProcess(
        cmd=["ros2", "bag", "record", "--use-sim-time", "--storage", "sqlite3", "--output", str(output), *TOPICS],
        name="v20_acceptance_bag",
        output="screen",
        sigterm_timeout="15",
    )

    def on_exit(event, context):
        if not context.is_shutdown:
            raise RuntimeError(f"人工验收录包提前退出，退出码 {event.returncode}，目录 {output}")
        return []

    return [
        LogInfo(msg=f"人工验收录包目录 {output}"),
        RegisterEventHandler(OnProcessExit(target_action=recorder, on_exit=on_exit)),
        recorder,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("bag_path", description="新的 rosbag2 输出目录"),
        OpaqueFunction(function=setup),
    ])
