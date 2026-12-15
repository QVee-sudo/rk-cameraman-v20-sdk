"""启动湖滨场景、人物遥控、视觉跟拍和局部导航。"""

from rk_cameraman_bringup.session import launch_description


def generate_launch_description():
    return launch_description(simulation=True)
