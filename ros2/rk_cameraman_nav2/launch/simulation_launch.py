"""兼容已有的 V20 一键仿真启动命令。"""

from ament_index_python.packages import PackageNotFoundError, get_package_share_path
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    try:
        share = get_package_share_path('rk_cameraman_sim_bridge')
    except PackageNotFoundError as error:
        raise RuntimeError('仿真联调需要 rk_cameraman_sim_bridge，请运行仓库的 scripts/setup.sh。') from error
    source = PythonLaunchDescriptionSource(str(share / 'launch/simulation_launch.py'))
    return LaunchDescription([IncludeLaunchDescription(source)])
