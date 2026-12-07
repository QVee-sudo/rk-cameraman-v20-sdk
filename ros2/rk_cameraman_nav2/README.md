# V20 ROS 2 跟拍轨迹联调

算法节点发布参考路径。V20 根据固定深度、里程计和局部代价地图绕开障碍，再由 DWB、Collision Monitor 和指令时效检查生成最终底盘速度。

```mermaid
flowchart LR
    RGB["云台 RGB"] --> App["上层跟拍算法"]
    Odom["估计里程计与 TF"] --> App
    App -->|"nav_msgs/Path"| Guide["局部引导与 DWB"]
    Depth["机身固定深度"] --> Map["滚动代价地图"]
    Odom --> Map
    Map --> Guide
    Guide --> Monitor["Collision Monitor 与时效检查"]
    Depth --> Monitor
    Monitor -->|"/cmd_vel"| Control["V20 底盘控制"]
```

## 安装与启动

联调包 `rk_cameraman_nav2` 采用 ROS 2 Humble 的 `ament_python` 布局。工作站需要 Linux、MuJoCo EGL、ROS 2 Humble 和以下依赖。使用图形查看时可另外安装 `ros-humble-rviz2`。

在 SDK 仓库根目录安装并构建。

```bash
sudo apt install python3-colcon-common-extensions python3-venv \
  ros-humble-nav2-controller ros-humble-nav2-dwb-controller \
  ros-humble-nav2-collision-monitor ros-humble-nav2-lifecycle-manager
source /opt/ros/humble/setup.bash
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -e . && \
  python /usr/bin/colcon build --base-paths ros2 --packages-select rk_cameraman_nav2
source install/local_setup.bash
```

用当前 venv 的 Python 运行 colcon，使安装的节点可导入同一环境中的 MuJoCo SDK。默认使用箱体场景和 1.30 m/s 前进指令上限。障碍中心位于世界 X = 5.50 m。

```bash
export ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1
ros2 launch rk_cameraman_nav2 simulation_launch.py scene:=box
```

在另一个终端启动参考路径发布节点。原点到 X = 12 m 的参考线穿过箱体，可观察避障后的路径与速度。

```bash
source /opt/ros/humble/setup.bash
source .venv/bin/activate
source install/local_setup.bash
export ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1
ros2 run rk_cameraman_nav2 reference_path_publisher --goal-x 12
```

用 `rviz:=true` 显示点云、代价地图、参考线和获准轨迹。用 `scene:=follow-room` 启动带人物与云台 RGB 的场景。其他场景为 `flat` 和 `wall`。可用 `world:=/path/to/world.xml` 指定含 V20 模型的自定义 MJCF，并用 `output_dir:=/path/to/new_directory` 指定日志输出目录。按 Ctrl+C 结束相应 ROS 2 进程。

## 轨迹契约

| 接口 | 类型 | 语义 |
| --- | --- | --- |
| `/avoidance/reference_path` | `nav_msgs/Path` | 上游输入，建议每秒 5 次。路径和每个点都使用 `odom`，位置以米表示，Y 朝左。至少两个平面位姿，`position.z=0`，朝向使用归一化的 Yaw 四元数 |
| `/clock` | `rosgraph_msgs/Clock` | 仿真时间源。路径头和各点的时间戳使用该时钟 |
| `/odom`、`/tf` | `nav_msgs/Odometry`、`tf2_msgs/TFMessage` | 传感器估计状态，坐标链为 `odom → base_footprint → base_link` |
| `/base_depth/image`、`/base_depth/camera_info` | `sensor_msgs/Image`、`sensor_msgs/CameraInfo` | 机身固定深度，默认 160×120、15 Hz，编码 `32FC1`，单位为米，无效值为 NaN |
| `/gimbal_rgb/image`、`/gimbal_rgb/camera_info` | `sensor_msgs/Image`、`sensor_msgs/CameraInfo` | 跟拍场景的 320×240 云台 RGB 与内参。图像编码 `rgb8`。以同帧时间戳查询 `base_link → gimbal_rgb_optical` |
| `/local_costmap/costmap` | `nav_msgs/OccupancyGrid` | 局部滚动栅格，使用 `odom`。未知格为 −1 |
| `/avoidance/guided_path` | `nav_msgs/Path` | 局部引导路径，绕障时可偏离上游参考 |
| `/avoidance/selected_trajectory` | `nav_msgs/Path` | 与当前准许速度匹配的 DWB 预测。停车或无可用预测时为空 |
| `/avoidance/status` | `diagnostic_msgs/DiagnosticArray` | 执行状态、停车原因、参考时间戳和引导状态 |
| `/cmd_vel` | `geometry_msgs/Twist` | 发给底盘的最终速度。线速度为 m/s，角速度为 rad/s。上游可订阅做反馈 |

首版参考是**有序几何路径**。DWB 根据路径与周围净空选择速度。逐点速度、到达时间或需要倒车的轨迹应在双方确认接口后接入。路径有效期为 0.60 s。发送空路径或停止发布会请求停车。全零速度为停止指令，底层根据速度和姿态自动选择制动参考。 [停车策略](../../docs/sdk.md#停车策略)

发布参考路径时使用 Reliable。深度和 RGB 示例接收端可使用 Best Effort，代价地图订阅可使用 Transient Local 获取最新快照。

## 文件职责与调试

| 文件 | 职责 |
| --- | --- |
| `launch/simulation_launch.py`、`config/nav2_params.yaml` | 启动和配置仿真、DWB、Collision Monitor 和生命周期管理器 |
| `mujoco_bridge` | 仿真步进、深度投影、地面筛选和 ROS 2 话题发布 |
| `avoidance_coordinator` | 轨迹验收、局部引导、时效检查和最终速度 |
| `track_braking.py` | 在仿真桥中接入根据速度和姿态自动选择制动轨迹的停车策略 |
| `rviz/avoidance.rviz` | RViz 显示配置 |
| `reference_path_publisher` | 独立参考路径示例，可换成算法部的节点 |

`simulation.csv` 记录仿真评测，`commands.csv` 记录 DWB 候选、过滤结果和停障原因。联调时可订阅 `/avoidance/status` 判断当前是执行、等待参考、感知过期还是前方受阻。高速档适用于评估开阔场景的导航接口。
