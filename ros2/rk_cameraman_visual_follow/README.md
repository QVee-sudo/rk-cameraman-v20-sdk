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

## 后续扩展

F2 在本包加入根据视线和图像尺度生成底盘意图的模块，由估计位姿构造 `/avoidance/reference_path`。F3 使用同一接口验收与绕障的协同。算法部可按相同消息契约替换本参考包。 [导航接口](../rk_cameraman_nav2/README.md#轨迹契约)
