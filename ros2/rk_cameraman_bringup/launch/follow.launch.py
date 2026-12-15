"""仅启动跟拍应用与协议桥，由外部节点提供时钟和传感器。"""

from rk_cameraman_bringup.session import launch_description


def generate_launch_description():
    return launch_description(simulation=False)
