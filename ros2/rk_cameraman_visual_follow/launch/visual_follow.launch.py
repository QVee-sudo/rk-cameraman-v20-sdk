"""以同一仿真时钟启动视觉跟随、导航和联调画面。"""
from pathlib import Path
from tempfile import mkdtemp

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


PACKAGE = "rk_cameraman_visual_follow"


def setup(context):
    def get(name):
        return LaunchConfiguration(name).perform(context)

    model, tracker = (Path(get(name)).expanduser().resolve() for name in ("model", "tracker_root"))
    if not model.is_file() or not tracker.is_dir():
        raise ValueError("请指定 YOLOv6n ONNX 文件和 SparseTrack 运行时目录")
    share = get_package_share_path(PACKAGE)
    route = get("person_route") or str(share/"config/open_follow_route.json")
    vision_speed, nav_speed = float(get("follow_speed")), float(get("max_speed"))
    if not .2 <= nav_speed <= 3. or not 0. < vision_speed <= nav_speed:
        raise ValueError("要求 0 < follow_speed <= max_speed，且 max_speed 在 0.2–3 m/s")
    output = Path(get("output_dir")).expanduser().resolve() if get("output_dir") else Path(mkdtemp(prefix="v20-follow-"))
    if get("output_dir"):
        output.mkdir(parents=True, exist_ok=False)
    nav = get_package_share_path("rk_cameraman_nav2")/"launch/simulation_launch.py"
    simulation = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(nav)), launch_arguments={
        "scene": "follow-open",
        "reference": "visual",
        "max_speed": str(nav_speed),
        "person_route": route,
        "viewer": get("viewer"),
        "rviz": get("rviz"),
        "rviz_config": str(share/"rviz/visual_follow.rviz"),
        "rviz_software": get("rviz_software"),
        "gimbal_rgb": "true",
        "output_dir": str(output/"navigation"),
        "duration": get("duration"),
    }.items())
    follow = Node(package=PACKAGE, executable="visual_gimbal_tracker", output="log", arguments=[
        "--model", str(model), "--tracker-root", str(tracker), "--annotated", "--log", str(output/"vision.csv"),
        "--follow-log", str(output/"follow.csv"), "--follow-speed", str(vision_speed),
        "--navigation-speed", str(nav_speed),
    ])

    def on_exit(event, context):
        if not context.is_shutdown:
            raise RuntimeError(f"视觉跟踪进程异常退出，退出码 {event.returncode}")
        return []

    return [simulation, RegisterEventHandler(OnProcessExit(target_action=follow, on_exit=on_exit)), follow]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("model", description="现有 YOLOv6n ONNX 文件"),
        DeclareLaunchArgument("tracker_root", description="SparseTrack 运行时目录"),
        DeclareLaunchArgument("person_route", default_value="", description="覆盖人物路线的 JSON"),
        DeclareLaunchArgument("max_speed", default_value=".65"),
        DeclareLaunchArgument("follow_speed", default_value=".60"),
        DeclareLaunchArgument("viewer", default_value="false", choices=("false", "true")),
        DeclareLaunchArgument("rviz", default_value="false", choices=("false", "true")),
        DeclareLaunchArgument("rviz_software", default_value="false", choices=("false", "true")),
        DeclareLaunchArgument("output_dir", default_value=""),
        DeclareLaunchArgument("duration", default_value="0"),
        OpaqueFunction(function=setup),
    ])
