"""以同一仿真时钟启动视觉跟随、导航和联调画面。"""
from pathlib import Path
from tempfile import mkdtemp

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from rk_cameraman_nav2.velocity_safety import corridor_guide_clearance_m
from rk_cameraman_visual_follow.follow_intent import MAX_VISUAL_SPEED_M_S


PACKAGE = "rk_cameraman_visual_follow"


def setup(context):
    def get(name):
        return LaunchConfiguration(name).perform(context)

    model, tracker = (Path(get(name)).expanduser().resolve() for name in ("model", "tracker_root"))
    if not model.is_file() or not tracker.is_dir():
        raise ValueError("请指定 YOLOv6n ONNX 文件和 SparseTrack 运行时目录")
    share = get_package_share_path(PACKAGE)
    manual = get("manual_person") == "true"
    target_height = float(get("target_height_fraction") or (".50" if manual else ".46"))
    if not 0. < target_height < 1.:
        raise ValueError("人物框高度占比须在 0 到 1 之间")
    route = get("person_route")
    if manual and route:
        raise ValueError("人物遥控和脚本路线只能选择一种")
    if not manual and not route:
        route_name = "box_follow_route.json" if get("scene") == "follow-box" else "open_follow_route.json"
        route = str(share/"config"/route_name)
    nav_speed = float(get("max_speed") or ("1.45" if manual else ".65"))
    vision_speed = float(get("follow_speed") or (str(nav_speed) if manual else ".60"))
    if not .2 <= nav_speed <= 3. or not 0. < vision_speed <= MAX_VISUAL_SPEED_M_S:
        raise ValueError("导航上限须在 0.2–3 m/s，视觉期望上限须大于 0 且不超过 3.5 m/s")
    output = Path(get("output_dir")).expanduser().resolve() if get("output_dir") else Path(mkdtemp(prefix="v20-follow-"))
    if get("output_dir"):
        output.mkdir(parents=True, exist_ok=False)
    nav = get_package_share_path("rk_cameraman_sim_bridge")/"launch/simulation_launch.py"
    simulation = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(nav)), launch_arguments={
        "scene": get("scene"),
        "reference": "visual",
        "max_speed": str(nav_speed),
        "dynamic_stop": get("dynamic_stop"),
        "diagnostic_candidates": get("diagnostic_candidates"),
        "person_route": route,
        "manual_person": get("manual_person"),
        "viewer": get("viewer"),
        "rviz": get("rviz"),
        "rviz_config": str(share/"rviz/visual_follow.rviz"),
        "rviz_software": get("rviz_software"),
        "gimbal_rgb": "true",
        "output_dir": str(output/"navigation"),
        "duration": get("duration"),
    }.items())
    follow_args = [
        "--model", str(model), "--tracker-root", str(tracker), "--annotated", "--log", str(output/"vision.csv"),
        "--follow-log", str(output/"follow.csv"), "--follow-speed", str(vision_speed),
        "--navigation-speed", str(nav_speed), "--target-height-fraction", str(target_height),
        "--scale-metric", get("scale_metric"), "--loss-strategy", get("loss_strategy"),
    ]
    if get("scene") == "follow-box":
        clearance = corridor_guide_clearance_m(nav_speed, dynamic_stop=get("dynamic_stop") == "true")
        follow_args.extend(["--guide-clearance", str(clearance)])
    if manual:
        follow_args.extend(["--single-person-reacquire", "--scale-rate-gain", "1.5"])
    follow = Node(package=PACKAGE, executable="visual_gimbal_tracker", output="log", arguments=follow_args)

    def on_exit(event, context):
        if not context.is_shutdown:
            raise RuntimeError(f"视觉跟踪进程异常退出，退出码 {event.returncode}")
        return []

    actions = [LogInfo(msg=f"视觉跟随输出目录 {output}"), simulation,
               RegisterEventHandler(OnProcessExit(target_action=follow, on_exit=on_exit)), follow]
    if manual:
        panel = Node(package=PACKAGE, executable="person_teleop", output="log",
                     arguments=["--speed", get("person_speed")])

        def panel_exit(event, context):
            if context.is_shutdown:
                return []
            if event.returncode != 0:
                raise RuntimeError(f"人物遥控异常退出，退出码 {event.returncode}")
            return [EmitEvent(event=Shutdown(reason="人物遥控窗口已关闭"))]

        actions.extend([RegisterEventHandler(OnProcessExit(target_action=panel, on_exit=panel_exit)), panel])
    if get("record_bag") == "true":
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share/"launch/record_acceptance.launch.py")),
            launch_arguments={"bag_path": str(output/"rosbag")}.items(),
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("model", description="现有 YOLOv6n ONNX 文件"),
        DeclareLaunchArgument("tracker_root", description="SparseTrack 运行时目录"),
        DeclareLaunchArgument("person_route", default_value="", description="覆盖人物路线的 JSON"),
        DeclareLaunchArgument("scene", default_value="follow-open",
                              choices=("follow-open", "follow-sight", "follow-box")),
        DeclareLaunchArgument("manual_person", default_value="false", choices=("false", "true")),
        DeclareLaunchArgument("person_speed", default_value=".50", description="人物遥控初始速度，m/s"),
        DeclareLaunchArgument("record_bag", default_value="false", choices=("false", "true")),
        DeclareLaunchArgument("max_speed", default_value="", description="导航速度上限，遥控默认 1.45 m/s"),
        DeclareLaunchArgument("follow_speed", default_value="", description="视觉期望上限，可试到 3.5 m/s"),
        DeclareLaunchArgument("dynamic_stop", default_value="false", choices=("false", "true"),
                              description="本地仿真按速度与转向检查制动净空"),
        DeclareLaunchArgument("diagnostic_candidates", default_value="false", choices=("false", "true"),
                              description="记录高速档的 DWB 候选"),
        DeclareLaunchArgument("target_height_fraction", default_value="", description="人物框高度占比，遥控默认 0.50"),
        DeclareLaunchArgument("scale_metric", default_value="area", choices=("area", "height")),
        DeclareLaunchArgument("loss_strategy", default_value="hold", choices=("hold", "search")),
        DeclareLaunchArgument("viewer", default_value="false", choices=("false", "true")),
        DeclareLaunchArgument("rviz", default_value="false", choices=("false", "true")),
        DeclareLaunchArgument("rviz_software", default_value="false", choices=("false", "true")),
        DeclareLaunchArgument("output_dir", default_value=""),
        DeclareLaunchArgument("duration", default_value="0"),
        OpaqueFunction(function=setup),
    ])
