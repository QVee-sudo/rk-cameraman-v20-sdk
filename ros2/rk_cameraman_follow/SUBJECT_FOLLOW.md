# 二维与主体运动跟拍

默认入口 `bringup.launch.py` 继续用云台 RGB 图像中的人物框和方向生成跟拍目标。主体运动方案还会用机身深度估计人物位置和速度。两者共用[参考路径与限速接口](README.md#接入外部跟拍算法)，导航继续使用机身深度避障并生成底盘指令。

## 准备环境

在 Ubuntu 22.04 按[安装说明](../../docs/sdk.md#安装与运行)准备 ROS 2 Humble、Nav2 和 MuJoCo。首次安装或切换版本后，在仓库根目录运行 `./scripts/setup.sh` 构建完整工作区。主体运动方案使用 SciPy，[包清单](package.xml)已声明 `python3-scipy`。

两个预热模式还需要 `std_srvs`，当前包清单未声明它。缺少时先执行 `sudo apt install ros-humble-std-srvs`。

按[模型说明](../../models/README.md)准备独立的 Python 推理环境、支持 CUDA 的 PyTorch、可用的 NVIDIA GPU、冻结的模型封装、STARK 源码及 YOLOv8n 和 STARK-ST50 权重。默认读取 `~/.config/rk_cameraman/model-runtime.json`，也可用 `RK_CAMERAMAN_MODEL_RUNTIME` 指定配置路径。启动时不会自动下载模型。

每个终端都在仓库根目录加载环境。选一个空闲的 ROS 域，同一域只运行一个会话。

```bash
source /opt/ros/humble/setup.bash
source .venv/bin/activate
source install/local_setup.bash
export ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1
```

## 推荐用预热入口按需跟拍

在第一个终端确认依赖能导入，再从下方选一条启动命令。两种模式都在正式推理进程中预热检测和跟踪模型，清空测试状态后等待选人。主体运动模式还会在开放服务前加载并检查 SciPy 的旋转变换。预热入口会启动完整仿真，不要同时启动原有跟拍或导航入口。

```bash
python3 -c 'from std_srvs.srv import Trigger'
# 仅主体运动模式需要执行下面的检查
python3 -c 'from scipy.spatial.transform import Rotation'
```

```bash
# 二维跟拍
python3 -B -m rk_cameraman_follow.warm_launch planner:=2d
```

```bash
# 主体运动跟拍
python3 -B -m rk_cameraman_follow.warm_launch planner:=subject
```

在第二个终端加载相同环境，等 `/clock` 的值大于零后再调用选人服务。

```bash
ros2 topic echo /clock --once
ros2 service call /follow/select_once std_srvs/srv/Trigger '{}'
```

`success=True` 表示请求已受理。此时节点清空候选和深度缓存，只用触发后的新画面自动选人。跟踪建立和车辆起步还需要时间。只支持单人仿真，每个会话只能成功触发一次，无法指定身份或取消重选。

选人不会让仿真人物行走。有桌面时可在同域另开终端运行 `ros2 run rk_cameraman_sim_bridge person_teleop`，用 WASD 控制人物，结束后关闭独立面板。

### 失败与退出

- 返回 `not_ready` 或 `not_driving` 时，等仿真时钟推进且车辆恢复到 `drive` 后重试。`already_selected` 或 `stopped` 表示要重新选人需启动新会话。
- 预热入口要求 `viewer`、`teleop`、`record` 保持默认值 `false`。仿真启动后默认按实际时间运行 60 秒，等待选人也占用这段时间。可追加 `duration:=120` 延长，时长必须为正数。
- 模型加载与预热上限合计 180 秒，跟拍规划器与消息桥分别有 20 秒，各阶段独立计时。第二轮预热须在 800 毫秒内完成。运行中的观测和参考有效期保持不变。
- 启动超时或自检失败会终止会话。根据终端输出的会话目录查看 `WARM_LAUNCH.jsonl`、`model/WARMUP.json` 和 `SELECT.jsonl`。只有到时自动结束、启动器及模型、规划器和桥接进程均正常退出才返回 0。提前中断会返回非零。

## 用原启动流程对照

在有桌面的工作站选一条命令运行。两种入口都会自动开始视觉处理。

```bash
# 原二维跟拍
ros2 launch rk_cameraman_bringup bringup.launch.py
```

```bash
# 主体运动跟拍
python3 -B -m rk_cameraman_follow.subject_launch
```

两条命令都可追加 `follow_distance:=3.0` 设置期望跟距（米）。在[人物遥控窗口](../rk_cameraman_sim_bridge/README.md#人物遥控)用 WASD 移动人物。关闭该窗口，等终端返回后再切换方案。

无桌面时，在任一命令末尾追加 `viewer:=false teleop:=false duration:=60`。这会同时关闭仿真窗口和遥控面板，并设置 60 秒的运行上限。此时需要另行控制仿真人物行走。

## 确认深度是否参与跟拍

`subject_launch` 启动时会打印 `PLANNER_EXEC`。在默认会话目录 `~/.ros/rk_cameraman/<会话编号>/` 查看 `AIM.jsonl`。当 `planner` 为 `subject_motion` 时，`subject.method` 为 `depth` 表示本帧使用了新深度，`recent` 表示使用近期标定估计的距离。

若一直没有新深度，检查 `/camera/depth/image_raw`、`/camera/depth/camera_info` 和深度相机到 `odom` 的 TF。深度图和内参须同时间戳，深度帧只能与 RGB 帧同时或比它早最多 100 毫秒。重复的深度帧不能再次用于新测距。历史样本不足且缺少新深度时，可能只有云台调整，暂不前进。
