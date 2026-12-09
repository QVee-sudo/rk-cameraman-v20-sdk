# V20 云台二维视觉跟踪

独立的 ROS 2 视觉跟随参考包。F1 以云台 RGB 中的跟踪框中心驱动两轴云台，底盘站立。跟踪输入是 RGB 和同拍编码器。固定深度由独立的导航链路使用。

| 文件 | 职责 |
| --- | --- |
| `perception.py` | 九输出 YOLOv6n 推理适配、SparseTrack 和单目标锁定 |
| `servo.py` | 归一化像素误差、滤波、P 伺服、限位和目标丢失处理 |
| `gimbal_tracking_node.py` | ROS 2 图像与编码器同拍配对、发布角度目标、日志与可选图像叠加 |

传感器帧用仿真时间同步。默认以 5 Hz 消费最新可用的同拍数据。光学坐标横向朝右、纵向朝下，V20 正 Yaw 向左、正 Pitch 向上。角度和速度受 SDK 云台包络约束。短时目标丢失后保持当时的实测角度，同 ID 重新有效后继续伺服。长时间遮挡后切换到新 ID 的策略留给后续异常恢复阶段评估。

| 话题 | 消息与约定 |
| --- | --- |
| `/gimbal_rgb/image` | `sensor_msgs/Image`，`rgb8`，仿真时间戳 |
| `/gimbal/joint_states` | `sensor_msgs/JointState`，使用 RGB 的同拍时间戳，角度单位 rad |
| `/gimbal/command` | `trajectory_msgs/JointTrajectory`，携带源图像时间戳和一个立即执行的位置点，使用 `gimbal_yaw_joint` 和 `gimbal_pitch_joint` |
| `/visual_follow/annotated` | 启用 `--annotated` 后发布带检测框、ID 和构图中心的 RGB 图像 |

## 安装与运行

工作站在仓库根目录使用共用安装。需要九输出 YOLOv6n ONNX 和固定提交的 SparseTrack 运行时，模型与依赖放在仓库外。现有项目可直接复用已安装的运行时和模型。 [共用安装](../../docs/sdk.md#安装与运行)

```bash
./scripts/setup.sh
source /opt/ros/humble/setup.bash
source .venv/bin/activate
source install/local_setup.bash

# 当前环境缺少 cv2 时安装
python -c 'import cv2' || python -m pip install opencv-python-headless==4.12.0.88
# 尚无运行时的工作站执行一次，填写尚未创建的目录
python scripts/prepare_visual_tracker.py /path/to/v20-tracker
```

准备已验收的 YOLOv6n 模型。它具有 `outputs`、`281`、`287`、`294`、`299`、`305`、`312`、`317`、`323` 九个输出。运行时脚本也可用 `--source /path/to/SparseTrack` 复用含指定提交的本地仓库。 [SparseTrack 固定版本](https://github.com/hustvl/SparseTrack/tree/499844f32c5bb2332f9811f26cd70cf4e517d4e7)

同一 ROS domain 的第一个终端启动仿真，第二个终端运行跟踪节点。两个终端都加载同一仓库的 ROS 2 环境。

```bash
export ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1
ros2 launch rk_cameraman_nav2 simulation_launch.py scene:=follow-room
```

```bash
export ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1
ros2 run rk_cameraman_visual_follow visual_gimbal_tracker \
  --model /path/to/yolov6n.onnx --tracker-root /path/to/v20-tracker \
  --log /tmp/v20-gimbal-new.csv --annotated
```

需要固定云台对照时增加 `--observe-only`。日志包含图像时刻、跟踪状态、ID、框坐标、滤波后的构图误差、实际关节角度、目标角度和软限位。可订阅 `/visual_follow/annotated` 观察同拍输出。

## F2 开阔地底盘跟随

F2 使用云台 RGB 与同拍编码器。中心射线经相机内参和光学 TF 转成底盘系视线角，再提供给跟随控制。前进意图默认使用 `√((框宽/画宽)·(框高/画高))` 的对数尺度误差。可设 `scale_metric:=height` 对照归一化框高。两种原始尺度和滤波结果同步记录，目标框高按站姿标称宽高比换算为默认面积尺度的参考。滤波后的尺度误差采用有界 PI，框迅速变大时提前减速。丢失、截框或构图到位时撤回轨迹并清除积分。

F2 跟踪关联使用同帧里程计偏航和云台光学姿态，把检测框中心转成统一的方位角与仰角，减少机器人俯仰和云台转动造成的框跳变。伺服和追速使用当前帧的原始检测框。缺少同步姿态、目标确认未完成或丢失时，撤回跟随路径。

| 文件 | 职责 |
| --- | --- |
| `follow_intent.py` | 用显式输入的底盘视线角和二维框尺度计算前进、停车或对正意图 |
| `servo.py` | 实现云台构图、失锁保持和限时偏航搜索 |
| `reference_path.py` | 从自身估计位姿生成几何参考，限制曲率，并按画面尺度选择短程预览 |
| `follow_planner.py` | 在滚动代价地图上选择直达参考、绕行或停车 |
| `follow_ros.py` | 同步 RGB、内参、估计里程计、光学 TF，检查地图时效并发布路径与限速 |

路径和绝对正速度上限分别使用 ROS 2 消息，并携带相同源图像时戳。协调器将匹配的限速下发给 DWB，并拦截越限输出。小偏差仍通过前向弧线修正。目标在侧面且云台接近偏航限位时，视觉发出同一位置、两个不同朝向的参考，DWB 只采样原地偏航。转向扫过的足迹仍检查局部代价地图。丢失目标时发送空路径，最终速度由安全监督器发布。 [视速租约、时效和停车说明](../rk_cameraman_nav2/README.md#轨迹契约)

在加载共用环境后启动同一时钟下的联合 Demo。

```bash
export ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1
ros2 launch rk_cameraman_visual_follow visual_follow.launch.py \
  model:=/path/to/yolov6n.onnx tracker_root:=/path/to/v20-tracker \
  viewer:=true rviz:=true rviz_software:=true output_dir:=/tmp/v20-follow-new
```

默认开放场景使用脚本人物。自定义人物路线可传入 `person_route:=/path/to/route.json`，格式为按仿真时间严格递增的 `[秒, X 米, Y 米]` 列表，首点时刻为 0。开阔场景只替换房间布置，使用同一机器人和双相机。关闭 `viewer` 和 `rviz` 可无窗口运行，沿用相同感知和控制。使用独立显示资源运行图形界面，以 `rviz_software:=true` 切换 RViz 的软件 OpenGL；MuJoCo 保持 EGL。

`vision.csv` 记录检测框、实际云台角和目标状态，`follow.csv` 记录框面积、框高、补偿视线、速度意图、局部路径决策和已发布速度上限。导航输出子目录有 DWB 原始、过滤与最终速度及仿真评测时序。目标状态在 `/visual_follow/status`，通行和安全门控在 `/avoidance/status`。可用导航包的参考路径示例独立联调路径输入。

F3 使用同一视觉节点选定局部路径。人物运动意图只取 RGB 视觉特征。绕行使用机身固定深度构建的 `odom` 滚动代价地图，并选取图像时刻之前的有效快照。地图过期或无可用绕行路径时撤回参考。DWB 执行局部跟踪，Collision Monitor 和末级时效检查共同裁决底盘速度。

`follow-open` 用于开阔地跟随，`follow-box` 用于观测单箱绕行和停车。单箱已复现侧向绕行与安全停车，完整过箱和恢复跟随仍在验收。

### 人物遥控验收

在已加载的工作站环境启动开阔地，复验直行追赶与底盘原地对正。关闭人物遥控窗口或在启动终端按 Ctrl+C 结束本次仿真并保存录包。启用 RViz 时可追加 `rviz:=true rviz_software:=true`。

```bash
ros2 launch rk_cameraman_visual_follow visual_follow.launch.py \
  model:=/path/to/yolov6n.onnx tracker_root:=/path/to/v20-tracker \
  scene:=follow-open manual_person:=true record_bag:=true viewer:=true \
  output_dir:=/tmp/v20-manual-new
```

点击 **V20 F2 人物遥控** 窗口观看实时云台检测。WASD 或方向键按住移动，W 指向世界 +X，A 指向世界 +Y。松键、空格或窗口失焦时人物减速停下，滑条或 `[`、`]` 调节人物速度至 0.20–3.50 m/s。按 M 在录包中写入编号标记。人物遥控按仿真时钟限制加速、减速和转身。面板分别显示人物实速、底盘速度估计、视觉锁定与导航状态。高速沿用随行程加快的步行动画。改用 `scene:=follow-sight` 测试 L2 屏风遮挡，或用 `scene:=follow-box` 测试单箱绕行。

按住移动键时，MuJoCo 窗口在人物头顶显示蓝色箭头，遥控面板同步标出世界坐标方向。默认观察视角与面板同向，W 朝上、A 朝左。组合键显示合成方向，松开移动键或按空格后箭头消失。

开阔地提速试验可在上述命令中加 `person_speed:=1.30 max_speed:=3.0 follow_speed:=3.0`，再用滑条让人物提速。3.0 m/s 是底盘指令上限，3.50 m/s 是人物遥控上限。固定深度生成的滚动地图用于检查制动净空。 [停车区与时效裁决](../rk_cameraman_nav2/README.md#轨迹契约)

需要对照视觉追速趋势时可指定 `follow_speed:=3.5`。`follow.csv` 保留原始视觉期望，发布给导航的速度和参考路径仍按 `max_speed` 计算。3.0 m/s 导航上限和制动净空继续生效。

面板发布 `/simulation/person/cmd_vel` 驱动仿真人物。人物真值 `/simulation/person/pose` 使用 `world` 坐标系，配合 CSV 中的全局轮轴真值评测。视觉跟随继续读取 RGB、云台反馈和自身估计里程计。录包位于输出目录的 `rosbag/`，包括图像、里程计、人物指令与位置、参考路径、代价地图、各级速度和 `/acceptance/event`。关闭后可用 `ros2 bag info /tmp/v20-manual-new/rosbag` 检查。

遥控模式的人物框目标高度为画高的 50%，导航和视觉速度上限默认均为 1.45 m/s。框持续变小时会提前增加前进意图，小框可启用更长预览。靠近时保留短路径与减速保护。L2 屏风侧复验曾在视觉重锁后被安全层持续拦停，可用遮挡场复查该工况。

单人遥控模式优先使用原跟踪 ID。短暂关联失败时可用当前帧唯一高置信且连续的检测续接。确认失锁后，原 ID 或单人模式的唯一新 ID 均需连续三帧达到 0.60 置信度，且框尺度和中心变化连续。失锁策略 A `loss_strategy:=hold` 默认保持失锁时编码器角。策略 B `loss_strategy:=search` 先保持约 0.5 秒，可靠里程计确认底盘接近停稳后向最后观测侧扫，触限后最多回扫一次，总时限 3 秒。两种策略失锁期间均撤回底盘路径。确认重获后，视觉路径继续经过 DWB 和安全监督器。
