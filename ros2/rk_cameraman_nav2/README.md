# 局部规划与避障

`local_navigation` 接收参考路径，用滚动地图选择绕行引导，向 Nav2 请求速度并检查碰撞与数据时效。完整跟拍使用 `external_limited`，上层负责跟拍意图，导航负责局部绕行。视觉检测、跟踪器和机位算法均在导航包之外。

```mermaid
flowchart LR
    App["跟拍规划"] -->|"路径 + 限速"| Intake["局部引导"]
    Depth["机身固定深度点云"] --> Map["滚动代价地图"]
    Odom["估计里程计与 TF"] --> Map
    Map --> Intake
    Map --> DWB["Nav2 DWB"]
    Intake -->|"FollowPath"| DWB
    DWB --> Monitor["Collision Monitor"]
    Depth --> Monitor
    Monitor --> Gate["时效检查与速度裁决"]
    Gate -->|"/navigation/motion_command"| Control["底盘控制"]
```

## 独立验证导航

完成[工作站安装](../../docs/sdk.md#安装与运行)后，打开两个终端并加载同一个 ROS 2 环境。如需完整视觉跟拍，请先[配置模型](../../models/README.md)，再运行 `ros2 launch rk_cameraman_bringup bringup.launch.py`。下面的箱体测试改用穿过箱体的固定直线作为参考，只验证局部绕行与停车。

**终端一**　启动仿真和导航。箱体中心位于世界坐标 X = 5.50 m，前进速度上限为 1.30 m/s。

```bash
source /opt/ros/humble/setup.bash
source .venv/bin/activate
source install/local_setup.bash
export ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1
ros2 launch rk_cameraman_bringup simulation.launch.py scene:=box reference:=external viewer:=true
```

**终端二**　发布通往 X = 12 m 的参考线。不要同时启动跟拍应用。

```bash
source /opt/ros/humble/setup.bash
source .venv/bin/activate
source install/local_setup.bash
export ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1
ros2 run rk_cameraman_nav2 reference_path_publisher --goal-x 12
```

用 `rviz:=true` 显示点云、代价地图、参考线和获准轨迹。用 `scene:=follow-room` 启动带人物与云台 RGB 的场景。其他场景为 `flat` 和 `wall`。可用 `world:=/path/to/world.xml` 指定含 V20 模型的自定义 MJCF，并用 `output_dir:=/path/to/new_directory` 指定日志输出目录。按 Ctrl+C 结束相应 ROS 2 进程。

视觉跟随联调可用 `scene:=follow-open` 启动带人物的 100×40 m 开阔地，`person_route:=/path/to/route.json` 指定人物路点。每项为 `[时间秒, x米, y米]`，路点时间从零开始且严格递增。用 `viewer:=true` 打开同一仿真的 MuJoCo 视图。遇到 RViz 原生 OpenGL 启动异常时，可加 `rviz_software:=true` 仅为 RViz 切换到软件绘制。

将导航与仿真桥分开运行时，在同一 ROS 域使用 `ros2 launch rk_cameraman_bringup navigation.launch.py`。该入口使用 `external`，从外部接收 `/clock`、里程计及有效标志、TF、深度点云和参考路径，并发布底盘裁决。要同时接收路径与限速，请用下方的外部跟拍联调方式。

## 轨迹契约

下表列出根命名空间下的解析结果。相机原图和云台目标用于跟拍，局部规划只使用点云、估计状态、参考和可选的视线方向。

| 接口 | 类型 | 语义 |
| --- | --- | --- |
| `/navigation/reference_path` | `nav_msgs/Path` | 上游输入，建议每秒 5 次。路径和每个点都使用 `odom`，位置以米表示，Y 朝左。至少两个平面位姿，`position.z=0`，朝向使用归一化的 Yaw 四元数 |
| `/navigation/reference_speed_limit` | `nav2_msgs/SpeedLimit` | 与参考路径配对的绝对速度上限，单位 m/s |
| `/navigation/obstacle_points`、`/navigation/clearing_points` | `sensor_msgs/PointCloud2` | 更新局部地图的标记点和清除射线终点 |
| `/follow/bearing` | `rk_cameraman_interfaces/VisualBearing` | 可选的视线评分输入。没有新鲜观测时，该评分项返回 0 |
| `/clock` | `rosgraph_msgs/Clock` | 仿真时间源。路径头和各点的时间戳使用该时钟 |
| `/odom`、`/tf` | `nav_msgs/Odometry`、`tf2_msgs/TFMessage` | 传感器估计状态，坐标链为 `odom → base_footprint → base_link` |
| `/navigation/odometry_valid` | `std_msgs/Bool` | 仿真桥发布里程计是否有效，恢复期间暂停按旧参考行驶 |
| `/camera/depth/image_raw`、`/camera/depth/camera_info` | `sensor_msgs/Image`、`sensor_msgs/CameraInfo` | 机身固定深度，默认 160×120、10 Hz，编码 `32FC1`，单位为米，无效值为 NaN |
| `/gimbal/camera/image_raw`、`/gimbal/camera/camera_info` | `sensor_msgs/Image`、`sensor_msgs/CameraInfo` | 跟拍场景的 320×240、15 Hz 云台 RGB 与内参。图像编码 `rgb8`。以同帧时间戳查询 `base_link → gimbal_rgb_optical` |
| `/gimbal/joint_states` | `sensor_msgs/JointState` | 跟拍场景的云台编码器，使用 RGB 时戳，单位 rad 和 rad/s |
| `/gimbal/command` | `trajectory_msgs/JointTrajectory` | 一个立即生效的位置点，使用 RGB 时间戳和两轴关节名。拒收超过 0.35 s 或顺序倒退的新消息，保持最后接受的角度 |
| `/local_costmap/costmap` | `nav_msgs/OccupancyGrid` | 局部滚动栅格，使用 `odom`。未知格为 −1 |
| `/navigation/local_path` | `nav_msgs/Path` | 局部引导路径，绕障时可偏离上游参考 |
| `/navigation/selected_trajectory` | `nav_msgs/Path` | 与当前准许速度匹配的 DWB 预测。停车或无可用预测时为空 |
| `/navigation/status` | `diagnostic_msgs/DiagnosticArray` | 执行状态、停车原因、参考时间戳和引导状态 |
| `/navigation/cmd_vel_raw` | `geometry_msgs/Twist` | DWB 未过滤的候选速度 |
| `/navigation/cmd_vel_filtered`、`/navigation/rotation/cmd_vel_filtered`、`/navigation/passage/cmd_vel_filtered` | `geometry_msgs/Twist` | 常规、旋转及窄道监控的并行反馈 |
| `/navigation/motion_command` | `rk_cameraman_interfaces/MotionCommand` | 发给底盘的最终裁决。线速度 m/s、角速度 rad/s，附仿真时戳、发布顺序、来源、有效性、停车等级及原因 |
| `/cmd_vel` | `geometry_msgs/Twist` | 最终速度的兼容输出，供录包和上层订阅反馈 |

完整跟拍中，`follow_planner` 向 `/follow/reference` 发布 [MotionReference](../rk_cameraman_follow_interfaces/msg/MotionReference.msg)。`follow_bridge` 检查会话、序号和时效，再将路径与限速转给导航。

撤销参考后，`follow_bridge` 根据里程计确认停稳，并在 `/follow/execution_feedback` 发送 `STOPPED`。连续的速度指令和裁决原因分别查看 `/cmd_vel` 与 `/navigation/status`。

替换上游时，在 `simulation.launch.py` 选择输入形式，并保证路径只有一个发布者。

- `reference:=external` 只接收路径。上方的箱体示例使用这个入口。

- `reference:=external_limited` 接收外部参考，导航使用滚动代价地图生成局部引导，再交给 DWB。适合[庭院外部跟随联调](../../maps/mujoco/courtyard/README.md)。
- `reference:=visual` 接收视觉规划器已选好的局部路径。局部导航节点校验滚动地图时效后原样提交路径。

`external_limited` 和 `visual` 都要求上游向 `/navigation/reference_path` 发布路径，同时向 `/navigation/reference_speed_limit` 发布 `nav2_msgs/SpeedLimit`。两条消息共用同一个递增的 `odom` 头部时戳，限速为正值 m/s，`percentage=false`。失锁、地图过期或规划无解时发送空路径请求停车。缺少同拍限速、限速失效或超时也进入停止状态。

启用仿真人物遥控和导航时，机身倾角超过 20° 会触发平衡恢复。可订阅 `/simulation/recovery_state` 区分 `balance` 和实际起身阶段。进入轻微失衡接管时，底盘忽略旧指令，云台保持接管时的编码器角度，RGB 和云台关节状态继续发布。此时里程计无效，深度暂停，图像仅作观察。估计倾角超过 35°、转入起身或恢复失败时取消视角保持。重新进入 `drive` 后需等待有效里程计、观测和新路径。上层应先重新确认目标再发运动请求。

原地对正在当前轮轴中心发送两个同位置的平面位姿，分别表示现有朝向和期望朝向。DWB 的 `Align` 只采样偏航，沿用足迹和碰撞检查。切换控制器时会撤销旧目标并清理旧指令。若车还有前进余速，转向速度仍受实测线速度约束。

局部导航节点将视觉、系统与可用通道限速合并，用正百分比发送给 Controller Server。随包的 `LateralAwareTrajectoryGenerator` 只按该比例收紧平移速度，分别计算每个候选的偏航上限。零限速会使视觉路径失效。切换期间越限或碰撞监控器请求停止时，最终输出为零。

首版参考是**有序几何路径**。DWB 根据路径与周围净空选择速度。逐点速度、到达时间或需要倒车的轨迹需要扩展当前接口。路径有效期为 0.60 s。发送空路径或停止发布会请求停车。

导航启动时，仿真桥只接收裁决消息。独立启动仿真桥可用 `--command-source twist` 接收手动速度。导航裁决端在常规停车和原地旋转时可明确解除自身的安全停车。路径和限速未配对、速度超过当前净空上限时执行受控停车。净空不足、碰撞监控介入或感知失效时发出快速停车。仿真桥丢弃倒序消息，上一条指令的有效期照常计算。缺少有效指令时请求零速。已激活的安全停车等待同一裁决端发送有效的解除消息。

高速视觉跟随时，若剩余路径接近 DWB 的预测距离，局部导航节点可在收到同拍限速和有效里程计后提前提交新路径。同一控制器在已选绕行段持续更新引导。

Collision Monitor 使用深度回波拦截当前速度。局部导航节点检查深度与障碍点云、TF、里程计、路径和指令的时效，控制最终下发的速度及停车等级。点云中断时，滚动地图中的历史障碍仍可留存，局部导航节点按输入过期停车。

常规前进时，DWB 的 `BrakingCritic` 在评分时剔除制动空间不足的候选。它沿预测轨迹检查所需距离，预测段过短时沿末端切线延伸。局部导航节点保留转向扫掠和对正时余速的检查，并核对监控器返回的速度指令。转向带余速时还要考虑偏航先于纵速衰减，覆盖直行及多种曲率。

Collision Monitor 的前向停车区向前 0.57 m、向后 0.20 m。配置速度上限在 1 m/s 以内时，横向半宽为 0.38 m，其余为 0.60 m。常规绕行在这一半宽上另留 0.12 m。

局部引导检查参考路径附近的已知空间。如果两侧有障碍，通路必须能接回常规空间或覆盖当前前视段。跟随中已靠近障碍时，也可沿横向余量更大的方向前进退出。此时引导状态为 `PASSAGE`，DWB 线速度上限收至 0.80 m/s。局部引导选出窄道时，仅在正向指令不超过 0.80 m/s 且估计平移速度不超过 1 m/s 时使用半宽 0.38 m 的窄道监控区。兼容模式 `reference:=visual` 在上游选择窄道时也将速度上限收至 0.80 m/s，标准路径消息不携带通道类别，导航仍使用常规前向监控区。遇到遮挡或封闭路段时仍可能停车。

线速度指令为零、估计平移速度不超过 0.02 m/s 且有转向请求时，使用足迹外接圆加 3 cm 的原地扫掠区。原地转向仍按实测和指令偏航速度检查未来 0.5 s 的未知格。三种监控区并行接收同一原始指令，局部导航节点按运动条件选择一个结果。所有平移都保留制动净空检查。

手绘和固定参考起点落入绕行余量时，局部引导可从已观测栅格中生成一小段远离障碍的退出路径，再接回原路径。退出速度上限为 0.30 m/s。代价地图、前向制动和点云停障检查仍然生效。

正常绕障由 DWB 提前调速和转向。停车裁决交给 V3 底盘，通过轮矩和俯仰协调减速。净空不足、近距障碍和感知失效触发快速停车。位于安全包络内的普通降速继续通过 `v, ω` 指令跟踪。

导航 guided 档默认偏航上限为 0.8 rad/s，可指定至 1.2 rad/s。转弯时以实测线速度和候选线速度中较大者为准，侧向加速度上限为 1.6 m/s²。例如 3 m/s 时偏航上限约为 0.53 rad/s。行驶中可切换到对正请求，切换时仍可能出现零速交接。余速较大时仍使用前向监控区。

发布参考路径时使用 Reliable。深度和 RGB 示例接收端可使用 Best Effort，代价地图订阅可使用 Transient Local 获取最新快照。

## DWB 如何选轨迹

完整跟拍使用 `external_limited`。常规行驶每 50 ms 评估一批 1.7 s 短轨迹。DWB 从合法候选中选综合代价最低的一条，全程绕障耗时需通过实测评价。

| 关注点 | FollowPath 的 10 项评价 |
| --- | --- |
| 车体足迹、制动空间 | `ObstacleFootprint`、`Braking` |
| 目标视线、路径曲率、速度偏差 | `VisualTracking`、`PathCurvature`、`FollowSpeed` |
| 贴近路径、航向对齐 | `PathDist`、`PathAlign` |
| 靠近终点、终点方向、末端转向 | `GoalDist`、`GoalAlign`、`RotateToGoal` |

制动检查分两步。先检查按当前速度停车的空间和每条前进轨迹的制动空间，淘汰无法安全停车的候选。再对通过检查的候选，沿预测轨迹取未来 0.20 至 0.80 秒的 5 个位置，按各处的预测速度和朝向检查停车带。越接近已观测障碍，附加代价越高，合计最多 30 分。该分数只影响排序，前视范围内的未知格仍由原轨迹检查处理。

缺少有效 `/follow/bearing` 时，视线项返回零，其他评价照常工作。原地对正 `Align` 只使用 `ObstacleFootprint` 和 `RotateToGoal`。碰撞监控在 DWB 输出之后独立检查。完整配置见[启动参数生成](rk_cameraman_nav2/bringup.py)和会话内的 `navigation/nav2_params.yaml`。

## 文件职责与调试

| 文件 | 职责 |
| --- | --- |
| `../rk_cameraman_bringup/launch/navigation.launch.py`、`config/nav2_params.yaml` | 启动和配置 DWB、Collision Monitor 和生命周期管理器 |
| `bringup.py` | 统一生成两种启动方式使用的导航参数和节点 |
| `path_guidance.py`、`recovery.py` | 通道选择、局部引导和受限的短退恢复 |
| `navigation_node.py` | 轨迹验收、局部引导、时效检查和最终速度 |
| `rviz/navigation.rviz` | RViz 显示配置 |
| `examples/reference_path_publisher.py` | 联调参考路径示例，可替换为外部轨迹发布节点 |

`simulation.csv` 记录仿真评测，`commands.csv` 记录 DWB 候选、过滤结果和停障原因。联调时可订阅 `/navigation/status` 判断当前是执行、等待参考、感知过期还是前方受阻。高速档适用于评估开阔场景的导航接口。
