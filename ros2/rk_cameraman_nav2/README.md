# V20 ROS 2 跟拍轨迹联调

算法节点发布参考路径。固定路径与外部参考由导航包做局部绕行。视觉跟随包结合滚动代价地图选路。各入口共用 DWB、Collision Monitor 和协调器。

```mermaid
flowchart LR
    RGB["云台 RGB"] --> App["上层跟拍算法"]
    Odom["估计里程计与 TF"] --> App
    App -->|"路径与限速"| Intake["协调器提交 FollowPath"]
    Depth["机身固定深度"] --> Map["滚动代价地图"]
    Odom --> Map
    Map --> App
    Map --> DWB["Nav2 DWB"]
    Intake --> DWB
    DWB --> Monitor["Collision Monitor"]
    Depth --> Monitor
    Monitor --> Gate["协调器检查时效并裁决"]
    Gate -->|"/avoidance/motion_command"| Control["V20 底盘控制"]
```

## 安装与启动

`rk_cameraman_nav2` 负责局部导航，`rk_cameraman_sim_bridge` 提供综合仿真入口。先完成仓库根目录的共用安装流程。使用 RViz 时可另外安装 `ros-humble-rviz2`。 [工作站安装](../../docs/sdk.md#安装与运行)

在仓库根目录加载共用环境。默认使用箱体场景和 1.30 m/s 前进指令上限。障碍中心位于世界 X = 5.50 m。

```bash
source /opt/ros/humble/setup.bash
source .venv/bin/activate
source install/local_setup.bash
export ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1
ros2 launch rk_cameraman_sim_bridge simulation_launch.py scene:=box
```

原命令 `ros2 launch rk_cameraman_nav2 simulation_launch.py` 在共用环境中仍可转发到同一入口。默认在工作站执行底层控制。若要把底层控制放到板卡，在启动命令末尾追加 `hil:=hil/local/board.yaml`。用 `hil:=loopback` 可先验证本机通信。 [HIL 接入指南](../../hil/README.md)

在另一个终端启动参考路径发布节点。原点到 X = 12 m 的参考线穿过箱体，可观察避障后的路径与速度。

```bash
source /opt/ros/humble/setup.bash
source .venv/bin/activate
source install/local_setup.bash
export ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1
ros2 run rk_cameraman_nav2 reference_path_publisher --goal-x 12
```

用 `rviz:=true` 显示点云、代价地图、参考线和获准轨迹。用 `scene:=follow-room` 启动带人物与云台 RGB 的场景。其他场景为 `flat` 和 `wall`。可用 `world:=/path/to/world.xml` 指定含 V20 模型的自定义 MJCF，并用 `output_dir:=/path/to/new_directory` 指定日志输出目录。按 Ctrl+C 结束相应 ROS 2 进程。

视觉跟随联调可用 `scene:=follow-open` 启动带人物的 100×40 m 开阔地，`person_route:=/path/to/route.json` 指定人物路点。每项为 `[时间秒, x米, y米]`，路点时间从零开始且严格递增。用 `viewer:=true` 打开同一仿真的 MuJoCo 视图。遇到 RViz 原生 OpenGL 启动异常时，可加 `rviz_software:=true` 仅为 RViz 切换到软件绘制。

将导航与仿真桥分开运行时，在同一 ROS 域使用 `ros2 launch rk_cameraman_nav2 navigation_launch.py`。该入口从外部接收 `/clock`、里程计、深度点云和参考路径，并发布底盘裁决。

## 轨迹契约

| 接口 | 类型 | 语义 |
| --- | --- | --- |
| `/avoidance/reference_path` | `nav_msgs/Path` | 上游输入，建议每秒 5 次。路径和每个点都使用 `odom`，位置以米表示，Y 朝左。至少两个平面位姿，`position.z=0`，朝向使用归一化的 Yaw 四元数 |
| `/clock` | `rosgraph_msgs/Clock` | 仿真时间源。路径头和各点的时间戳使用该时钟 |
| `/odom`、`/tf` | `nav_msgs/Odometry`、`tf2_msgs/TFMessage` | 传感器估计状态，坐标链为 `odom → base_footprint → base_link` |
| `/base_depth/image`、`/base_depth/camera_info` | `sensor_msgs/Image`、`sensor_msgs/CameraInfo` | 机身固定深度，默认 160×120、10 Hz，编码 `32FC1`，单位为米，无效值为 NaN |
| `/gimbal_rgb/image`、`/gimbal_rgb/camera_info` | `sensor_msgs/Image`、`sensor_msgs/CameraInfo` | 跟拍场景的 320×240、15 Hz 云台 RGB 与内参。图像编码 `rgb8`。以同帧时间戳查询 `base_link → gimbal_rgb_optical` |
| `/gimbal/joint_states` | `sensor_msgs/JointState` | 跟拍场景的云台编码器，使用 RGB 时戳，单位 rad 和 rad/s |
| `/gimbal/command` | `trajectory_msgs/JointTrajectory` | 一个立即生效的位置点，使用 RGB 时间戳和两轴关节名。拒收超过 0.35 s 或顺序倒退的新消息，保持最后接受的角度 |
| `/local_costmap/costmap` | `nav_msgs/OccupancyGrid` | 局部滚动栅格，使用 `odom`。未知格为 −1 |
| `/avoidance/guided_path` | `nav_msgs/Path` | 局部引导路径，绕障时可偏离上游参考 |
| `/avoidance/selected_trajectory` | `nav_msgs/Path` | 与当前准许速度匹配的 DWB 预测。停车或无可用预测时为空 |
| `/avoidance/status` | `diagnostic_msgs/DiagnosticArray` | 执行状态、停车原因、参考时间戳和引导状态 |
| `/avoidance/motion_command` | `rk_cameraman_interfaces/MotionCommand` | 发给底盘的最终裁决。线速度 m/s、角速度 rad/s，附仿真时戳、发布顺序、来源、有效性、停车等级及原因 |
| `/cmd_vel` | `geometry_msgs/Twist` | 最终速度的兼容输出，供录包和上层订阅反馈 |

用 `reference:=visual` 接收视觉规划器已选好的局部路径。协调器校验滚动地图时效后原样提交路径。上游同时向 `/avoidance/reference_speed_limit` 发布 `nav2_msgs/SpeedLimit`。两条消息共用同一个递增的 `odom` 头部时戳，限速为正值 m/s，`percentage=false`。失锁、地图过期或规划无解时发送空路径请求停车。缺少同拍限速、限速失效或超时也进入停止状态。

原地对正在当前轮轴中心发送两个同位置的平面位姿，第一个是现有朝向，第二个是期望朝向，配套正限速取系统前进上限以保留偏航速度范围。车速降到 0.08 m/s 以内后，DWB 的 `Align` 候选只采样偏航，碰撞过滤和最终指令时效仍生效。安全监督器在对正期间将线速度保持为零。DWB 对足迹扫掠的未知区仍按不可通行处理。

协调器取视觉和系统限速的最小值，并以该值占系统上限的正百分比向 Controller Server 下发。Humble DWB 在候选生成阶段按比例限制前进和偏航速度。Humble 的 `SpeedLimit=0` 表示解除限速，协调器在接收到该值作为视觉约束时使路径作废。最终安全监督器对规划过渡期越限和碰撞监控器的停止请求输出零速度。 [Humble DWB 运动约束源码](https://api.nav2.org/nav2-humble/html/kinematic__parameters_8cpp_source.html)

首版参考是**有序几何路径**。DWB 根据路径与周围净空选择速度。逐点速度、到达时间或需要倒车的轨迹应在双方确认接口后接入。路径有效期为 0.60 s。发送空路径或停止发布会请求停车。

导航启动时，仿真桥只接收裁决消息。独立启动仿真桥可用 `--command-source twist` 接收手动速度。导航裁决端在常规停车和原地旋转时可明确解除自身的安全停车。路径和限速未配对、速度超过当前净空上限时执行受控停车。净空不足、碰撞监控介入或感知失效时发出快速停车。仿真桥丢弃倒序消息，上一条指令的有效期照常计算。缺少有效指令时请求零速。已激活的安全停车等待同一裁决端发送有效的解除消息。

高速视觉跟随时，如果已提交路径的剩余长度接近 DWB 的预测距离，协调器可以提前提交新路径。提前换路仍要求同拍限速和有效里程计，最低间隔为 0.20 s。原地对正单独使用偏航控制器。

Collision Monitor 使用深度回波拦截当前速度。协调器另行检查深度与障碍点云、TF、里程计、路径和指令的时效，控制最终下发的速度及停车等级。点云中断时，滚动地图中的历史障碍仍可留存，协调器按输入过期停车。

各导航入口统一依据制动距离表，在滚动地图上检查 DWB 指令和里程计实速的弧线。制动时偏航可能先于纵速衰减，实速检查同时覆盖曲率衰减和直线制动。占用格和中心视野的未知格会截短净空。协调器将净空限速发给 DWB，再检查过滤后的指令是否与已校验的原始指令同值。

Collision Monitor 的前向近距停车区向前 0.57 m、向后 0.20 m。速度上限在 1 m/s 以内时，横向半宽取 0.38 m，其余取 0.60 m。绕行时在同一半宽上留出 0.12 m 净空。协调器仅在指令线速度为零、里程计平移速度不超过 0.02 m/s 且存在转向请求时，使用原地扫掠圆的点云裁决，其半径为足迹外接圆加 3 cm。原地转向仍按实测和指令偏航速度检查未来 0.5 s 内扫到的未知格。任何平移继续使用前向近距裁决及制动净空检查。

手绘和固定参考起点落入绕行余量时，局部引导可从已观测栅格中生成一小段远离障碍的退出路径，再接回原路径。退出速度上限为 0.30 m/s。代价地图、前向制动和点云停障检查仍然生效。

正常绕障由 DWB 提前调速和转向。停车裁决交给 V3 底盘，通过轮矩和俯仰协调减速。净空不足、近距障碍和感知失效触发快速停车。位于安全包络内的普通降速继续通过 `v, ω` 指令跟踪。

导航偏航角速度上限为 0.55 rad/s。当配置的前进速度上限较高时，按额定赛道 1.6 m/s² 的侧向加速度上限约束线角速度组合。行驶转弯半径由实际线速度和角速度共同决定，尖角附近仍需减速。

发布参考路径时使用 Reliable。深度和 RGB 示例接收端可使用 Best Effort，代价地图订阅可使用 Transient Local 获取最新快照。

## 文件职责与调试

| 文件 | 职责 |
| --- | --- |
| `launch/navigation_launch.py`、`config/nav2_params.yaml` | 启动和配置 DWB、Collision Monitor 和生命周期管理器 |
| `bringup.py` | 统一生成两种启动方式使用的导航参数和节点 |
| `avoidance_coordinator.py` | 轨迹验收、局部引导、时效检查和最终速度 |
| `rviz/avoidance.rviz` | RViz 显示配置 |
| `examples/reference_path_publisher.py` | 联调参考路径示例，可换成算法部的节点 |

`simulation.csv` 记录仿真评测，`commands.csv` 记录 DWB 候选、过滤结果和停障原因。联调时可订阅 `/avoidance/status` 判断当前是执行、等待参考、感知过期还是前方受阻。高速档适用于评估开阔场景的导航接口。
