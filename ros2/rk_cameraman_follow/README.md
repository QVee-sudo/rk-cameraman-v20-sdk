# 二维视觉跟拍

[完整启动](../../README.md#启动跟拍) · [外部算法接入](#接入外部跟拍算法) · [模型包](../../models/README.md) · [导航协议](../rk_cameraman_nav2/README.md#轨迹契约)

算法组维护本包、`rk_cameraman_follow_interfaces` 和模型。跟拍内部的图像同步、目标跟踪、云台控制、路径生成和协议桥可以一起替换。双方共同维护下表的跨包接口。完整联调依旧用 `ros2 launch rk_cameraman_bringup bringup.launch.py`。

## 接入外部跟拍算法

如果已有跟拍规划器，在仓库根目录加载[已安装的工作站环境](../../docs/sdk.md#安装与运行)，只启动仿真和导航。请在参与联调的每个终端使用相同的 ROS 域和本机通信设置。

```bash
source /opt/ros/humble/setup.bash
source .venv/bin/activate
source install/local_setup.bash
export ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1
ros2 launch rk_cameraman_bringup simulation.launch.py \
  scene:=follow-room world:=big_spring_park manual_person:=true viewer:=true \
  reference:=external_limited max_speed:=3.0 max_yaw:=1.2
```

在另一个已加载相同环境的终端执行 `ros2 run rk_cameraman_sim_bridge person_teleop` 控制人物。此时机器人等待外部参考。不要同时运行完整的 `bringup.launch.py`，避免两个上游发布同一话题。

| 上游发送 | 类型 | 最小约定 |
|---|---|---|
| `/navigation/reference_path` | `nav_msgs/msg/Path` | 有序路径，至少两个平面位姿。整条路径和各点使用 `odom`、同一拍时间戳、米和归一化偏航四元数 |
| `/navigation/reference_speed_limit` | `nav2_msgs/msg/SpeedLimit` | 与路径同一 Header，`percentage=false`，`speed_limit` 为正，单位 m/s |
| `/gimbal/command` | `trajectory_msgs/msg/JointTrajectory` | 独立控制云台时发送。用 RGB 帧时间戳，单点目标按 `gimbal_yaw_joint`、`gimbal_pitch_joint` 排列，单位 rad |

常规路径按 5 Hz 更新，每次取递增的 `/clock` 时间戳。路径覆盖后续行程，更新间隔 200 ms 不限制路径长度。撤销时发送带新时间戳的空路径。请勿用零限速代替撤销。若只需对正，发两个同位置、不同偏航的位姿。详见[局部导航](../rk_cameraman_nav2/README.md)。

跟拍可使用 `/gimbal/camera/image_raw`、`/gimbal/camera/camera_info`、`/gimbal/joint_states`、`/odom` 和 TF。机身固定深度用于导航，人物仿真真值只供展示和评测。导航可选用 [VisualBearing](../rk_cameraman_interfaces/msg/VisualBearing.msg) 为候选轨迹评分。

| 上游读取 | 含义 |
|---|---|
| `/navigation/local_path`、`/navigation/selected_trajectory` | 局部绕行引导、获准的预测轨迹。三视图粉线显示的是 DWB 原始候选 `/local_plan` |
| `/navigation/status`、`/navigation/motion_command` | 导航状态与原因、[最终运动指令](../rk_cameraman_interfaces/msg/MotionCommand.msg)。`/cmd_vel` 提供同一裁决的速度镜像 |
| `/odom`、`/navigation/odometry_valid` | 估计速度与里程计有效性。底盘恢复期间等待有效里程计后再提交新参考 |

## 可选的面板接口

人物遥控与导航不依赖跟拍节点名。需要显示跟踪画面和锁定状态时，发布 `/follow/tracking_image`（`sensor_msgs/msg/Image`，rgb8）和 `/follow/tracking_status`（`diagnostic_msgs/msg/DiagnosticArray`，状态名 `follow/tracking`）。

面板通过 [`/follow/distance`](../rk_cameraman_interfaces/srv/FollowDistance.srv) 查询或设置期望构图距离。服务类型是 `rk_cameraman_interfaces/srv/FollowDistance`。查询用 `set_distance=false`，写入用 `true` 和 `distance_m`。响应包含当前设定、下限（不含边界）、成功标志和原因。拒绝写入保留原值。服务离线时禁用调距，恢复后只读回当前值。该设定不表示测得的人物距离。

## 内置跟拍如何工作

[统一入口](../rk_cameraman_bringup/rk_cameraman_bringup/session.py)传入会话目录、机器人参数与运动边界。[跟拍启动文件](launch/follow.launch.py)组装模型配置，依次启动推理服务、`follow_planner` 和 `follow_bridge`。协议桥完成初始化后写入本次会话的 `follow.ready`，统一入口再启动仿真。独立发布参考时无需生成该文件。

`inference_server` 是单独的模型进程，通过本机 Unix 套接字接收推理请求。可在提供相同传感器、TF、有效性和时钟的系统中用 `ros2 launch rk_cameraman_bringup follow.launch.py` 单独启动跟拍侧。

1. [follow_bridge](rk_cameraman_follow/follow_bridge.py) 对齐云台 RGB、内参、编码器、估计里程计和相机变换，发布 `/follow/capture` 和 `/follow/state`。当前实现未填充深度图与 IMU 字段。
2. [follow_planner](rk_cameraman_follow/follow_node.py) 从 15 Hz 图像中按 10 Hz 取帧。YOLOv8n 选人，STARK-ST50 跟踪。[跟拍意图](rk_cameraman_follow/planning/follow_intent.py)使用框面积的开方尺度和补偿后的视线角，[路径生成](rk_cameraman_follow/planning/reference_path.py)使用机器人估计位姿。[云台伺服](rk_cameraman_follow/gimbal/visual_servo.py)单独发目标角。
3. 规划器将 [MotionReference](../rk_cameraman_follow_interfaces/msg/MotionReference.msg) 发到 `/follow/reference`。桥接节点校验后转发上一节的路径与限速。底盘命令只由导航生成。

**跟距设置**　`follow_distance_m` 默认为 3.0 m。现有仿真人物按 [1.407 / 期望距离](rk_cameraman_follow/planning/follow_distance.py) 换算目标构图尺度。姿态和遮挡会改变框大小，实际跟距会有偏差。

**更换内部规划器时**，沿用当前 [RunContext](../rk_cameraman_follow_interfaces/msg/RunContext.msg)，请求编号为 `boot_id/sequence`，序号从 1 开始递增。`path` 和 `path_xyyaw` 几何一致，FOLLOW 包含 2 至 256 个点。重复请求不续期。

| 请求 | 处理 |
|---|---|
| `FOLLOW = 0` | 每个时钟取较早到期点。仿真钟为观测后 300 ms 或签发后 600 ms，单调钟为收图后 800 ms 或签发后 800 ms。任一到期即失效 |
| `REVOKE = 1` | 撤销当前参考，可在同会话发新参考 |
| `STOP = 2` | 终止当前会话，恢复需要新会话 |

[停车确认](rk_cameraman_follow/reference_policy.py)要求有效里程计的纵向、侧向速度绝对值均不超过 0.025 m/s，偏航角速度绝对值不超过 0.05 rad/s，仿真钟和单调钟均持续 500 ms。`/follow/execution_feedback` 当前仅在撤销后给出 `STOPPED` 确认。直接对接导航的外部算法应读取导航状态和里程计。

默认参数见 [tracking.yaml](config/tracking.yaml)、[following.yaml](config/following.yaml) 与 [robot.yaml](../rk_cameraman_bringup/config/robot.yaml)。录包可用 `record:=true`，默认会话目录为 `~/.ros/rk_cameraman/<会话编号>/`，其中 `rosbag/` 保存消息，`navigation/` 保存导航和仿真 CSV。
