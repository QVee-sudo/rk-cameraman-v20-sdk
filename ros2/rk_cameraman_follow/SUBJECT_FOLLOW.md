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

### 遮挡后的主体找回

旧命令默认关闭找回。只有预热入口的 `planner:=subject` 支持下面两种模式。选人仍使用上面的单次服务，建议初次选择时画面中只有要跟随的人。启动后可从会话目录的 `model/WARMUP.json` 核对 `recoveryMode`。模型端和规划端必须支持同一种模式。

```bash
# 根据失锁前的画面、相机标定和里程计搜索
python3 -B -m rk_cameraman_follow.warm_launch planner:=subject recovery:=visual

# 在仿真中额外接收手机位移，使用由车身偏航角合成的车端磁场
python3 -B -m rk_cameraman_follow.warm_launch planner:=subject recovery:=magnetic
```

- 视觉模式用人物框和 1.70 米身高先验估计位置，结合此前运动推算搜索方向。磁辅助模式还需要独立发布[手机位移](MAGNETIC_RECOVERY.md)。未收到可信位移时会退回视觉推算。没有可用的历史位置时，不能给出有效方向。
- 方向只辅助云台搜索和筛选候选。跟丢后再检测人物，使用初选时的 STARK 模板复核。同一候选需在相邻两次视觉请求中通过，间隔为 50 至 300 毫秒。模型收到上一帧的接纳结果后才保留接回状态。启动时不加载额外的 ReID 模型，长相或衣着相似的路人仍可能被误认。
- 云台失锁后先保持 0.5 秒，搜索动作上限 3 秒。视觉端继续在画面中找人，每次失锁最多搜索 15 秒或扫描 100 次。只看到候选时不能据此起步。重新接回后隔离失锁期间的旧测距，再按正常流程规划。**找回人、发出前进目标和车辆实际起步是三个不同的结果。**
- `VISION.jsonl` 中的 `recovery.phase` 分别记录正常跟踪、搜索、等待复核、接回与超时（`tracking`、`search`、`pending`、`recovered`、`timeout`）。核对 `recovery.reject`、`AIM.jsonl` 和导航反馈后再判断是否恢复跟随。搜索不读取深度，日常主体运动规划和导航避障仍会使用深度。

### 可选的功能仿真锁步

准备相互匹配的 MuJoCo 场景 XML 和人物路线 JSON。路线采用按仿真时间递增的 `[秒, x米, y米]` 数组。下面的命令使用外部场景和路线，需替换实际路径。启动后仍要在另一终端调用一次选人服务。

```bash
python3 -B -m rk_cameraman_follow.warm_launch planner:=subject recovery:=visual \
  world:=/path/to/camp.xml person_route:=/path/to/route.json \
  lockstep:=true lockstep_seconds:=26 duration:=160 record:=true
```

仅在显式锁步仿真中，每次相机曝光后先等跟拍端确认已处理、按频率跳过或拒绝该帧，再推进仿真。传感器、跟拍参考和导航指令按 ROS 时间判断是否过期。等待回执超时会中止仿真，不会跳过故障继续推进。默认入口仍检查原有的时间限制。锁步用于功能验证，无法据此推断实际运行帧率。

`lockstep_seconds` 为正整数，默认 26，按仿真时间结束。`duration` 是运行时长的实际时间上限，开启锁步后默认 160 秒。达到实际时间上限时还未完成锁步属于异常退出。会话中的 `flow/FLOW-*.jsonl` 可用于核对曝光、转交和回执。开启 `record:=true` 会留存视觉帧，注意隐私和磁盘用量。

### 失败与退出

- 返回 `not_ready` 或 `not_driving` 时，等仿真时钟推进且车辆恢复到 `drive` 后重试。`already_selected` 或 `stopped` 表示要重新选人需启动新会话。
- 预热入口要求 `viewer`、`teleop` 保持默认值 `false`。`record` 默认关闭。非锁步仿真启动后默认按实际时间运行 60 秒，等待选人也占用这段时间。可追加 `duration:=120` 延长，时长必须为正数。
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
