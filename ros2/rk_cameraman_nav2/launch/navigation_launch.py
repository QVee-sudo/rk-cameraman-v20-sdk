"""启动使用外部传感器话题和仿真时钟的局部导航。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from rk_cameraman_nav2.bringup import (
    log_directory, navigation_limits, navigation_nodes, rviz_node, shutdown_on_exit,
)


def _setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    speed, depth_range = navigation_limits(value('max_speed'), value('depth_range'))
    output = log_directory(value('output_dir'))
    processes = navigation_nodes(output, speed, depth_range,
                                 stop_corridor_clearance=value('stop_corridor_clearance') == 'true')
    actions = [LogInfo(msg=f'V20 navigation · {output}')]
    actions.extend(shutdown_on_exit(process) for process in processes)
    actions.extend(processes)
    if value('rviz') == 'true':
        rviz = rviz_node()
        actions.extend([shutdown_on_exit(rviz, success_reason='RViz 窗口已关闭'), rviz])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('max_speed', default_value='1.30', description='Forward speed limit in m/s'),
        DeclareLaunchArgument('depth_range', default_value='', description='Override depth cutoff in metres'),
        DeclareLaunchArgument('stop_corridor_clearance', default_value='false', choices=('false', 'true'),
                              description='Check the box-scene stop corridor'),
        DeclareLaunchArgument('rviz', default_value='false', choices=('false', 'true')),
        DeclareLaunchArgument('output_dir', default_value='', description='New directory for navigation logs'),
        OpaqueFunction(function=_setup),
    ])
