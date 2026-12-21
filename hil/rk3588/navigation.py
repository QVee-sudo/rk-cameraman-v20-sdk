"""在板端启动与工作站相同的导航节点，启用 RK3588 调度和栅格插件。"""

import signal

signal.signal(signal.SIGINT, signal.default_int_handler)
from pathlib import Path

from launch import LaunchDescription, LaunchService
from rk_cameraman_nav2.bringup import navigation_limits, navigation_nodes

if __name__ == "__main__":
    speed, depth_range = navigation_limits(3.0, "")
    service = LaunchService(argv=[], noninteractive=True)
    service.include_launch_description(
        LaunchDescription(
            navigation_nodes(
                Path.cwd(), speed, depth_range, reference="external_limited", yaw_limit=1.2, rk3588=True
            )
        )
    )
    raise SystemExit(service.run())
