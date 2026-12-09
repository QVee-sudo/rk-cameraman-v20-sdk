# V20 ROS 2 仿真桥

仿真桥把共享 Python SDK 接入 ROS 2，发布 `/clock`、里程计、TF、机身深度和可选云台 RGB。综合启动同时加载导航包，并通过 `/avoidance/motion_command` 接收带停车语义的底盘裁决。底盘在本机或 HIL 板端运行。独立运行仿真桥时可用 `--command-source twist` 接收手动速度。 [导航话题与参数](../rk_cameraman_nav2/README.md#轨迹契约)

使用仓库根目录的同一套环境。 [工作站安装](../../docs/sdk.md#安装与运行)

```bash
source /opt/ros/humble/setup.bash
source .venv/bin/activate
source install/local_setup.bash
ros2 launch rk_cameraman_sim_bridge simulation_launch.py scene:=box
```

| 文件 | 职责 |
| --- | --- |
| `launch/simulation_launch.py` | 选择世界和运行参数，启动桥及导航 |
| `mujoco_bridge.py` | 同步推进仿真，接收底盘速度，发布传感器话题 |
| `depth_projection.py` | 将米制深度投影为点云 |
| `ground_returns.py` | 估计地面高度，区分障碍点和清障回波 |
| `manual_person.py` | 按仿真时钟推进遥控人物、朝向和步态 |

传入 `hil:=loopback` 使用本机进程回环，或传入板卡配置文件启用硬件在环。 [HIL 配置](../../hil/README.md)
