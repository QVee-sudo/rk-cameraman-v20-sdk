# V20 仿真桥

`rk_cameraman_sim_bridge` 提供两个 ROS 2 节点。`simulation` 推进 MuJoCo、发布传感器并执行运动指令。`person_teleop` 用于遥控场景里的人物，不向机器人底盘发速度。

## 在工作站启动

按[安装说明](../../docs/sdk.md#安装与运行)准备环境并[配置跟拍模型](../../models/README.md)，在仓库根目录运行完整跟拍。

```bash
source /opt/ros/humble/setup.bash
source .venv/bin/activate
source install/local_setup.bash
ros2 launch rk_cameraman_bringup bringup.launch.py
```

只看场景和传感器可运行 `ros2 launch rk_cameraman_bringup simulation.launch.py scene:=follow-room viewer:=true`。该入口使用跟拍房间，不加载模型。机器人等待外部参考路径。

## 三视图窗口

| 位置 | 内容 | 操作与图例 |
| --- | --- | --- |
| 左侧 | MuJoCo 三维场景 | 左键拖动旋转、右键拖动平移、滚轮缩放。Home 恢复视角，Esc 关闭仿真窗口 |
| 右上 | 云台原始 RGB，320 × 240，15 Hz | 跟拍算法按 10 Hz 取帧。人物遥控面板另行显示跟踪结果 |
| 右下 | Nav2 局部代价地图 | `odom` 坐标系中 +X 向上、+Y 向左。绿色箭头为机器人估计位姿，蓝灰为未知，浅色为空闲，橙色为膨胀代价，红色为障碍 |

三维场景和地图中，青色为上游参考 `/navigation/reference_path`，橙色为局部引导 `/navigation/local_path`，粉色为 DWB 候选轨迹 `/local_plan`。经导航裁决后的轨迹见 `/navigation/selected_trajectory`，实际下发速度和停车原因见 `/navigation/motion_command`。

三维路径按当前仿真车身的真值位置和航向对齐，仅用于显示。右侧地图与导航仍使用估计里程计。评估漂移时，在 `navigation/simulation.csv` 中筛选 `odometry_valid=1` 的行，对比基座估计 `x_odom, y_odom` 与同点真值 `base_odom_x_truth, base_odom_y_truth`。

参考和引导超过 0.60 s、DWB 预测超过 0.25 s 后隐藏。地图超过 0.60 s 或里程计无效时显示等待提示，时间均按仿真时钟计算。自定义场景缺少云台相机时，右上角也会提示等待。[三视图截图](../../docs/images/simulation-viewer.png)

## 人物遥控

点击人物面板后按住 WASD 或方向键移动，可同时按两个方向键。松键或按空格让人物停下，方括号每次调速 0.1 m/s，M 发送 `/simulation/marker`。跟距按钮通过可选服务 `/follow/distance` 读取或设置期望构图距离（米），下限由上层返回。服务离线时按钮禁用，人物遥控和导航仍可独立运行。

人工遥控期间，`navigation/events.csv` 自动保存 M 键标记、仿真时间、恢复阶段、里程计有效性和倾角。需要同时录制传感器数据时，给完整跟拍命令加上 `record:=true`。默认会话保存在 `~/.ros/rk_cameraman/<会话编号>/`，其中 `rosbag/` 为录包目录。关闭人物遥控窗口后等待终端返回。

## 接口与源码

| 源文件 | 职责 |
| --- | --- |
| [simulation_node.py](rk_cameraman_sim_bridge/simulation_node.py) | 发布 `/clock`、`/odom`、TF、`/camera/depth/image_raw` 和可选的 `/gimbal/camera/image_raw` |
| [motion_command.py](rk_cameraman_sim_bridge/motion_command.py) | 校验底盘指令来源、顺序和时效 |
| [depth_projection.py](rk_cameraman_sim_bridge/depth_projection.py)、[ground_returns.py](rk_cameraman_sim_bridge/ground_returns.py) | 将深度图投影为 `/navigation/obstacle_points` 和 `/navigation/clearing_points` |
| [person_teleop.py](rk_cameraman_sim_bridge/person_teleop.py)、[person_controller.py](rk_cameraman_sim_bridge/person_controller.py) | 键盘控制、人物运动和步态。人物真值只供仿真展示和评测 |
| [viewer/](rk_cameraman_sim_bridge/viewer/) | 三维场景、云台图像、代价地图、路径叠加与交互 |

[导航接口](../rk_cameraman_nav2/README.md) · [硬件在环](../../hil/README.md)
