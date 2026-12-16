# V20 SDK 技术参考

[快速上手](../README.md) · [ROS 2 联调](../ros2/rk_cameraman_nav2/README.md)

## 安装与运行

`Simulation` 是 MuJoCo 的同步仿真接口。`v20-sim` 默认启动图形界面，`--headless` 用于无窗口步进。Python 版本及依赖见 [项目配置](../setup.cfg)。有图形会话时可使用键盘界面。离屏 RGB-D 可用 `MUJOCO_GL=egl` 运行。

在已配置 ROS 2 Humble 软件源的 Ubuntu 22.04 工作站安装系统依赖。ROS 2 节点和 SDK 共用仓库根目录和 `.venv`。完整视觉跟拍还需要[团队模型包与独立推理环境](../models/README.md)。

```bash
sudo apt install build-essential python3-venv python3-pil python3-tk fonts-noto-cjk python3-colcon-common-extensions \
  ros-humble-ros-base ros-humble-trajectory-msgs ros-humble-ros2bag ros-humble-rosbag2-storage-default-plugins \
  ros-humble-nav2-controller ros-humble-nav2-dwb-controller \
  ros-humble-nav2-collision-monitor ros-humble-nav2-lifecycle-manager
./scripts/setup.sh
```

安装脚本用 Ubuntu 的 Python 3.10 创建或复用 `.venv`，在其中以可编辑模式安装 SDK，并用同一个解释器构建 ROS 2 节点。打开新终端后，在仓库根目录加载环境。

```bash
source /opt/ros/humble/setup.bash
source .venv/bin/activate
source install/local_setup.bash
v20-sim --world follow_room
```

```bash
v20-sim --headless --seconds 5
MUJOCO_GL=egl v20-sim --world follow_room --headless --seconds 1 --rgbd
```

这里的 `v20-sim` 直接遥控机器人。完整跟拍的[人物遥控窗口](../ros2/rk_cameraman_sim_bridge/README.md#人物遥控)使用同一组按键控制人物。

在 `v20-sim` 中，W/S 和 A/D 可同时控制运动和转向，Q/E 调整腿姿，松开 W/S 平缓收回速度请求，Space 立即请求停车，按住 C 查看云台相机，R 重置，Esc 退出。默认键盘速度为 0.20 m/s，`--speed` 调整请求上限，最终受所用 World 的速度档约束。

## 独立构建导航与仿真

完整安装仍用 `./scripts/setup.sh`。如需验证导航与外部算法的交接，在已准备好 SDK 和系统依赖的工作站开一个新终端，避免加载旧工作区。下面的命令只构建公共接口、DWB 插件、导航、仿真桥和统一启动包。

```bash
source /opt/ros/humble/setup.bash
source .venv/bin/activate
python "$(command -v colcon)" build --base-paths ros2 --executor sequential \
  --build-base build/navigation --install-base install/navigation \
  --packages-up-to rk_cameraman_bringup
source install/navigation/local_setup.bash
export ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1
ros2 launch rk_cameraman_bringup simulation.launch.py scene:=flat reference:=external_limited
```

此时仿真等候[外部参考](../ros2/rk_cameraman_follow/README.md#接入外部跟拍算法)。同一个 ROS 域只运行一个参考发布方。只想验证固定路线时，使用 `scene:=box reference:=fixed`。

## 相机

| 接口 | 图像 |
| --- | --- |
| Python `read_rgbd()` | 云台虚拟相机 `follow_rgbd` 的 RGB 与合成深度，适用于相机接口调试 |
| ROS 2 `/gimbal/camera/image_raw` | 云台 RGB，用于上层人物感知与跟拍联调 |
| ROS 2 `/camera/depth/image_raw` | 机身固定深度图。仿真桥投影后向局部代价地图和碰撞监控发布点云 |

实机的机身深度来源为 RMSL321。ROS 2 中的固定相机已经能用于仿真避障。实机安装外参、视场和近距盲区需以传感器数据验收。

## Python 接口

```python
from rk_cameraman_sim import MotionCommand, Simulation

with Simulation(world="follow_room", command_timeout_s=0.5) as sim:
    sim.reset()
    command = MotionCommand(speed_m_s=0.20, yaw_rate_rad_s=0.15)
    for _ in range(120):
        observation = sim.step(command)
    print(observation.time_s, observation.odometry)
    print(sim.read_rgbd().depth_m.shape)
    sim.stop()
    for _ in range(360):
        observation = sim.step()
```

| 接口 | 约定 |
| --- | --- |
| `Simulation(world=..., feedback=..., command_timeout_s=...)` | 默认 `flat`、传感器反馈和 0.5 s 仿真时间超时。World 也可以是自定义 MJCF 路径。 |
| `step(command=None)` | 每次推进一个 120 Hz 控制周期，内部 8 个 960 Hz 物理子步。新鲜有效指令刷新超时，省略指令时沿用上次请求，超时后请求零线速度和零转速。 |
| `stop()` | 请求成形停车，保留腿姿和云台目标。调用后继续步进，车辆才会实际减速。 |
| `reset()` | 清零仿真时间、指令与估计器，恢复场景和姿态，并返回初始观测。 |
| `observation` | 最新完整观测，含同拍仿真时间、步号、二维里程计、三维估计位姿、IMU、关节位置与速度、`motion_reference` 和保护事件。 |
| `read_rgbd()` | 读取云台虚拟相机 `follow_rgbd` 的 RGB、合成米制深度、内外参和帧时间。首次调用创建渲染器，采样上限为 15 Hz。若该 World 没有 `follow_rgbd`，返回 `None`。 |
| `truth()` | 评测用物理真值、轮轴中心、人物位置、间距和接触。默认控制器使用传感器反馈。Oracle 反馈需要显式选择。 |
| `ideal_target()` | 跟拍房间的理想相机观测，经过视锥和静态房间遮挡检查。目标不可观测时返回 `None`。 |

所有控制步、目标脚本和帧时间使用仿真时钟。运动指令中，前向速度单位 m/s，左转为正的航向角速度单位 rad/s，`hip_deg` 沿用 CAD 度数（默认 45°），云台角单位 rad。`level_roll` 显式启用左右腿差动调平。默认腿姿请求范围为 43°–47°。

二维里程计参考点为机身 `base_link`，`odom` 的平移和航向以 Reset 为原点。坐标采用 X 前、Y 左、Z 上。里程计速度按机身水平航向表达，`base_in_odom` 提供三维位置和 `wxyz` 四元数。轮轴中心用于底层控制和专项评测，升降时会与机身参考点产生相对位移。IMU 给出机身系比力和角速度。关节名称在两种反馈模式下相同。相机使用光学轴 X 右、Y 下、Z 前，`base_from_optical` 将光学坐标点变换到 `base_link`。外参由模型安装关系和云台编码器计算。RGB 和深度是只读数组。

## 停车策略

单机 SDK、键盘、ROS 2 和 RK3588 共用一套自动制动。上层发送零线速度和零角速度，或在 Python 中调用 `sim.stop()` 后继续步进。指令超时同样请求停车。键盘松开 W/S 时以 0.40 m/s² 逐步收回速度请求，按 Space 直接请求零速。

稳定直行且姿态合适时，控制器可立即采用俯仰制动轨迹。加速或转向中收到零速时，先受控减速，再持续检查姿态、偏航率、速度误差和轮矩余量。条件满足后从已生效的参考连续接入加强制动。重复发零保持同一次停车。零线速度配合非零角速度仍可原地转向，重新给速使用连续参考交接。

制动过程中比较 IMU 和轮腿里程计的纵向加速度。出现明显不一致时退出加强制动，当前停车保持抓地受限状态。该信号用于识别速度反馈可信度下降。MuJoCo 额定平地约 3.0 m/s 的稳定直行快停为 2.84 m、2.56 s。摩擦系数 0.20 的仿真压力试验仍可失稳。实机的识别阈值、可用力矩与停车距离需独立验证。

[V3 运动参考和安全接口](motion-reference.md) · [共享制动实现](../src/rk_cameraman_sim/control/braking.py) · [键盘指令](../src/rk_cameraman_sim/viewer.py)

## 从外部代码接入

两个示例只依赖公共 Python API，可从仓库根目录运行，也可复制到其他目录使用。

```bash
python examples/drive.py
python examples/follow_person.py
python examples/follow_person.py --loss
```

`drive.py` 用二维里程计跟踪三个航点，然后停车。跟随示例用 1.20 m 距离参考接入视野内的理想人物观测。仿真真值用于计算误差和碰撞。失观测模式在仿真 10.5–12.5 s 撤掉观测，并验证底盘停下来。用实际视觉接入时，将检测结果换算成同一轮轴航向坐标下的 `TargetObservation`，复用相同运动指令。

## 模型与 World

已安装的资产位于 `src/rk_cameraman_sim/assets/`，也随 wheel 安装到包目录。三种 World 都是可由原生 MuJoCo 加载的 MJCF，并使用相对网格路径。

| World | 用途 | 配置 |
| --- | --- | --- |
| `flat` | 默认平地，基础启动与上位机接口测试 | 0.25 m/s 指令上限，0.30 m/s² 参考加速度上限 |
| `track` | 额定轮速赛道 | 3.6 m/s 指令上限，0.74 m/s² 参考加速度上限，转向侧向约束 1.6 m/s² |
| `follow_room` | 墙、门洞、柱、家具、脚本人和第一人称 RGB-D | 0.32 m/s 指令上限，0.24 m/s² 参考加速度上限 |

用 MuJoCo 原生查看器单独加载模型。

```bash
python -m mujoco.viewer --mjcf=src/rk_cameraman_sim/assets/robot/mjcf/rk_cameraman_v20.xml
```

自定义 World 可以从 `assets/worlds/flat.xml` 起步，保留 V20 的 `base_link`、六个电机、命名关节传感器、IMU 和四连杆 equality。添加静态物体后用 `Simulation(world="/path/to/custom.xml")` 或 `v20-sim --world /path/to/custom.xml` 加载。相对网格路径以自定义 XML 的位置解析。自定义 World 使用已验收的 960 Hz 物理频率和平地控制档。安装后的资产根可用 `importlib.resources.files("rk_cameraman_sim").joinpath("assets")` 获取。

模型目录包含运行用 MJCF 与对应 OBJ、URDF 与其引用的网格、Isaac USD 及公共机械参数。MJCF 碰撞使用已验收的解析几何。Isaac USD 保留原碰撞与关节约束。机器人资产按项目确认的授权范围分发。Rocketbox 人物动画使用烘焙的 OBJ 帧。 [Rocketbox 许可证](../src/rk_cameraman_sim/assets/people/rocketbox_male01/LICENSE.md)

## 后端

外部示例与 GUI 都通过 `Simulation.step()` 驱动。`session.py` 组织仿真会话，`types.py` 定义对外指令和观测，`mujoco_backend/` 管理力矩限幅、物理步进和原生传感器。`control/runtime.py` 串联状态估计、运动参考、限时停车与六轴力矩输出，供本地和板端共用。场景、相机和键盘各有独立模块。

HIL 使用 `hil/transport.py` 管理 ADB 或本机回环进程及消息收发。`hil/client.py` 在主机侧管理每拍时限、观测发布和故障暂停。`hil/wire.py` 定义消息格式，`hil/worker.py` 在板端调用共享控制运行时。

完整跟拍由 `follow_planner` 发布 `/follow/reference`，`follow_bridge` 校验后将路径和速度上限交给导航。替换上游算法时，可直接向 `/navigation/reference_path` 与 `/navigation/reference_speed_limit` 发布同一时间戳的消息，使用 `reference:=external_limited`。局部导航通过 `/navigation/status` 反馈状态。详见[轨迹契约](../ros2/rk_cameraman_nav2/README.md#轨迹契约)和[庭院联调](../maps/mujoco/courtyard/README.md#接入-ros-2)。

自行实现其他 ROS 2 桥时，将 `Twist.linear.x`、`Twist.angular.z` 写入 `MotionCommand`，用同步循环推进仿真时钟。二维里程计用 `odom → base_footprint` 表达，`base_in_odom` 提供换算到 `base_link` 的三维估计。CameraInfo 使用对应帧时间和光学坐标。停速、复位与超时沿用 Python 契约。

Isaac Sim 5.1 可直接打开 `assets/robot/usd/rk_cameraman_v20_lightweight.usda`，同目录的三个引用层应一起复制。已有开发环境使用 **CPU Dynamics + MBP + Fabric**、960 Hz、TGS 128/8。共享控制器接入使用 `control/control_api.py` 的 `Backend` 契约，将六轴力矩和状态量映射到 Isaac Articulation，按相同单位及坐标系提供步进及反馈，再完成四连杆、站立、转向和控制回归。已有成果覆盖 USD、场景及六轴力矩验证。共享控制器闭环和 Isaac RGB-D SDK 入口待验收。

## RK3588 硬件在环

Python 和 ROS 2 入口共用硬件在环连接配置。本机默认执行底层控制，指定 `hil` 后切到板端。板端程序从当前仓库导出。安装、通信协议、时钟与故障处理见 [HIL 接入指南](../hil/README.md)。

## 倒地恢复实验模式

```bash
v20-sim --world follow_room --recovery experimental
v20-sim --world track --headless --seconds 5 --recovery experimental
```

Python 调用使用 `Simulation(world="follow_room", recovery="experimental")`。模式默认关闭，启用时使用传感器反馈，停车仍走共享控制器。小倾角扰动由原平衡控制处理。严重倾倒后等待 IMU 稳定，根据机身重力方向选择髋轮动作，再交回 LQR/VMC。起身动作受原电机限幅约束，最多尝试两次。成功后先松开 W/S/A/D，或在 Python 中传入一个线速度和角速度均为零的 `MotionCommand`，再发出新的行驶指令。超时时仿真暂停，可按 **R** 或调用 `reset()` 恢复初始状态。

`Simulation.recovery_phase` 提供 `drive`、`balance`、`settle`、`rise`、`capture`、`neutral` 或 `paused`，默认模式返回 `off`。`Simulation.recovery_reason` 提供阶段原因或 `None`。起身阶段 `Observation.odometry_valid` 为 `False` 时，平面位置停留在上一有效结果，应暂停用该位姿更新导航状态。仿真时钟、IMU 和关节读数仍可用于监控。起身后沿用原里程计坐标系，起身期间的平移误差可能保留。`paused` 状态停止仿真时钟。

局部避障和跟随应用应在恢复期间发送零速度请求，并暂停更新依赖里程计的障碍缓存和目标预测。`balance` 和 `capture` 阶段仍可能返回 `odometry_valid=True`，因此恢复时还要检查 `recovery_phase`。确认站稳并发送零指令后，等阶段恢复为 `drive` 且 `odometry_valid=True`，再以当前机身位姿建立新的局部参考，使用新采样的障碍和目标观测继续控制。轮子空转期间累积的旧坐标偏差可能在站稳后继续保留，局部参考的重建由调用方完成。

这是仿真实验模式。当前动作仅覆盖部分前倒、后倒和较浅前倾落地姿态。侧向推倒后的落地姿态会随接触过程变化，纯侧躺及被障碍卡住时可能超时。

## 已验收基线与能力边界

### 参数与运控

- 默认传感器反馈，保留显式 Oracle。物理 960 Hz，控制 120 Hz，使用 P3 已验收固定 K、`Qx=40`、随腿姿更新平衡俯仰参考、解析雅可比和实时重力补偿。
- 平地运动测试覆盖静置、纵向速度阶跃、倒车、正反切换、连续 S 形、圆周、矩形、轮腿组合和 Oracle 对照。
- 额定档轮电机 490 rpm，对应关节速度保护 **51.313 rad/s**。每轮力矩上限 **2.42 N·m**。约 3.6 m/s 的测试曲线来自平地仿真额定档。参考加速度上限只约束速度参考，实际峰值可更高。
- 原普通停车的轮轴路径长在 3 m/s、3.6 m/s 下约 **6.96 m、9.82 m**，对应稳定时间约 **6.93 s、7.73 s**。停车指标采用轮轴速度连续 0.5 秒保持在 ±0.025 m/s 的判据。
- 转向升降的验证工况为 0.60 m/s、0.25 rad/s。高速转向升降存在单轮卸载，SDK 推荐在已测的低速条件下组合升降。额定档上限为 3.6 m/s。

### 里程计

默认使用轮编码器、髋编码器与 IMU。MuJoCo 约 145 m 直行和 150 m 连续左右转的终点漂移分别为 **6.45 cm、10.45 cm**。专项中的短 S 形轮轴 ATE 为 **19.20 mm**。里程计用途为局部相对运动，覆盖本轮平地仿真工况。

### 验证入口与记录

下面是 SDK 的安装、控制和传感器验证范围。

| 独立安装验收 | 实测 |
| --- | --- |
| 平地、赛道、Oracle、GUI、外部自定义 World | 均成功启动。GUI 在本地图形会话完成启动和退出检查。 |
| 同步步进、命令超时、Reset、RGB-D | RGB-D 帧是 320×240，采样周期和 Reset 可用以下命令复跑。 |
| 原工程与 SDK 对照 | 平地传感器 32 s、平地 Oracle 6 s、额定赛道 15 s。比对样本中的基座状态、关节角、力矩和转速参考数值一致。 |
| 外部航点算法 | 完成 3 个航点。最终误差 0.058 m，末速约 0.009 m/s。 |
| 独立跟随 | 19 秒内距离 RMSE 0.120 m，零碰撞、零电机保护。 |
| 失观测停车 | 断观测后 0.892 s 进入持续停速范围，零碰撞、零电机保护。 |

```bash
python -m unittest discover -s tests -v
MUJOCO_GL=egl V20_TEST_RGBD=1 python -m unittest discover -s tests -v
```

SDK 复跑入口覆盖安装、步进、指令超时、Reset、相机采样、额定赛道停车、航点跟踪、正常跟随和失观测停车。

## 更新记录

- ROS 2 联调已接入机身固定深度和独立云台 RGB。Python `read_rgbd()` 继续提供云台虚拟 RGB-D，用于仿真相机接口调试。
- `rk_cameraman_bringup` 统一提供启动入口。`rk_cameraman_nav2` 提供局部导航、Nav2 配置和独立路径发布示例。
