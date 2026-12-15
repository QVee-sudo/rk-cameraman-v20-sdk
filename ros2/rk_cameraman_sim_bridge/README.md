# V20 ROS 2 仿真桥

仿真桥把共享 Python SDK 接入 ROS 2，发布 `/clock`、里程计、TF、机身深度和可选云台 RGB。综合启动同时加载导航包，并通过 `/avoidance/motion_command` 接收带停车语义的底盘裁决。底盘在本机或 HIL 板端运行。独立运行仿真桥时可用 `--command-source twist` 接收手动速度。 [导航话题与参数](../rk_cameraman_nav2/README.md#轨迹契约)

使用仓库根目录的同一套环境。 [工作站安装](../../docs/sdk.md#安装与运行)

```bash
source /opt/ros/humble/setup.bash
source .venv/bin/activate
source install/local_setup.bash
ros2 launch rk_cameraman_sim_bridge simulation_launch.py scene:=follow-room viewer:=true
```

## 三视图窗口

在有桌面的工作站给综合启动命令加 `viewer:=true` 即可。`rviz` 默认关闭。保留默认的 `viewer:=false` 可无窗口跑回归。单独运行 `v20-sim` 只启动 SDK，不会启动 Nav2 或订阅代价地图。

| 位置 | 内容 | 如何读图 |
| --- | --- | --- |
| 左侧 | MuJoCo 三维场景 | 左键拖动旋转、右键拖动平移、滚轮缩放。Home 恢复视角，Esc 或关闭窗口结束本次仿真 |
| 右上 | 云台原始 RGB，320 × 240，15 Hz | 直接看相机当前构图。跟随场景复用发布给上游的相机帧，不叠加检测框 |
| 右下 | Nav2 的 `/local_costmap/costmap` | `odom` 坐标系中 +X 向上，+Y 向左。绿色箭头标出估计位置与车头方向，蓝灰为未知，浅色为空闲，橙色为膨胀代价，红色为障碍 |

**看路径。** 青色为上游参考 `/avoidance/reference_path`，橙色为局部引导 `/avoidance/guided_path`，粉色为 DWB 局部轨迹 `/local_plan`。三维场景和地图共用同一批路径。最终下发的速度和停车原因请看 `/avoidance/motion_command`。

**看不到轨迹或地图时。** 先确认上游已发路径。参考和引导超过 0.60 s、DWB 轨迹超过 0.25 s 后隐藏。地图超过 0.60 s 或里程计无效时显示等待提示，时间均按仿真时钟计算。自定义场景缺少云台相机时，右上角也会提示等待。字体缺失时图例会回退到英文，可安装 `fonts-noto-cjk` 恢复中文。

**接入跟随。** [罗马庭院示例](../../maps/mujoco/courtyard/README.md#接入-ros-2)使用独立人物遥控面板和外部参考。仅看三视图无需启动人物遥控、检测模型或 RViz。[查看实跑截图](../../docs/images/simulation-viewer.png)

## 代码入口

| 文件 | 职责 |
| --- | --- |
| `launch/simulation_launch.py` | 选择世界和运行参数，启动桥及导航 |
| `mujoco_bridge.py` | 同步推进仿真，接收底盘速度，发布传感器话题 |
| [simulation_viewer.py](rk_cameraman_sim_bridge/simulation_viewer.py) | 生成三维场景快照，在独立绘图线程处理窗口和鼠标交互 |
| [viewer_panel.py](rk_cameraman_sim_bridge/viewer_panel.py) | 合成云台画面、代价地图、车头和图例 |
| [trajectory_overlay.py](rk_cameraman_sim_bridge/trajectory_overlay.py) | 两个视图共用的轨迹订阅、配色和时效检查 |
| `depth_projection.py` | 将米制深度投影为点云 |
| `ground_returns.py` | 估计地面高度，区分障碍点和清障回波 |
| `manual_person.py` | 按仿真时钟推进遥控人物、朝向和步态 |

传入 `hil:=loopback` 使用本机进程回环，或传入板卡配置文件启用硬件在环。 [HIL 配置](../../hil/README.md)
