# RK-Cameraman V20 Simulation SDK v0.1

用于在 Linux 上开发 V20 的局部导航、跟随、避障和跟拍算法。安装后可以用 Python 同步步进机器人，发送底盘速度请求，读取里程计、IMU、关节状态和云台 RGB-D。MuJoCo 是 v0.1 的运行后端。Isaac Sim 随包提供现有 USD 和接入说明。

## 安装与启动

当前基于 Python 3.10、MuJoCo 3.3.7、NumPy 2.2.6 和 SciPy 1.15.3 开发。从源码目录安装：

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install .
```

也可将上面的安装命令替换为 `python -m pip install /path/to/rk_cameraman_sim-0.1.0-py3-none-any.whl`。GUI 需要可用的 OpenGL 图形会话。无窗口 RGB-D 预览可在支持 EGL 的 Linux 环境指定 `MUJOCO_GL=egl`。纯物理 Headless 运行时无需创建渲染器。

```bash
v20-sim --headless --seconds 5
v20-sim --world follow_room
v20-sim --world track --headless --speed 1.0 --seconds 8
v20-sim --headless --feedback oracle --seconds 5
MUJOCO_GL=egl v20-sim --world follow_room --headless --seconds 1 --rgbd
```

GUI 使用 **W/S** 前后、**A/D** 转向，可同时按住。**Q/E** 调整腿姿，**Space** 普通停车，**C** 按住切到云台第一人称，**R** Reset，**Esc** 退出。GUI 使用低速键盘指令。额定速度测试使用 `track` 的 Headless 入口或 Python API。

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
| `step(command=None)` | 每次推进一个 120 Hz 控制周期，内部 8 个 960 Hz 物理子步。新指令刷新超时，省略指令时沿用上次请求，超时后请求零线速度和零转速。 |
| `stop()` | 请求成形停车，保留腿姿和云台目标。调用后继续步进，车辆才会实际减速。 |
| `reset()` | 清零仿真时间、指令与估计器；恢复场景和姿态。返回初始观测。 |
| `observation` | 最新完整观测，含同拍仿真时间、步号、二维里程计、三维估计位姿、IMU、关节位置与速度，以及底盘参考速度和保护事件。 |
| `read_rgbd()` | 首次读取时创建渲染器。连续读取的采样上限为 15 Hz，未到下一采样期返回同一帧。包含 RGB、米制深度、内参、云台相机外参和帧时间；无 `follow_rgbd` 相机时返回 `None`。 |
| `truth()` | 评测用物理真值、轮轴中心、人物位置、间距和接触。默认控制器使用传感器反馈。Oracle 反馈需要显式选择。 |
| `ideal_target()` | 跟拍房间的理想相机观测，经过视锥和静态房间遮挡检查。目标不可观测时返回 `None`。 |

所有控制步、目标脚本和帧时间使用仿真时钟。运动指令中，前向速度单位 m/s，左转为正的航向角速度单位 rad/s，`hip_deg` 沿用 CAD 度数（默认 45°），云台角单位 rad。`level_roll` 显式启用左右腿差动调平。默认腿姿请求范围为 43°–47°。

二维里程计参考点为机身 `base_link`，`odom` 的平移和航向以 Reset 为原点。坐标采用 X 前、Y 左、Z 上。里程计速度按机身水平航向表达，`base_in_odom` 提供三维位置和 `wxyz` 四元数。轮轴中心用于底层控制和专项评测，升降时会与机身参考点产生相对位移。IMU 给出机身系比力和角速度。关节名称在两种反馈模式下相同。相机使用光学轴 X 右、Y 下、Z 前，`base_from_optical` 将光学坐标点变换到 `base_link`；外参由模型安装关系和云台编码器计算。RGB 和深度是只读数组。

## 从外部代码接入

源码包的两个示例只导入公共 Python API。可以复制到其他目录运行：

```bash
python examples/drive.py
python examples/follow_person.py
python examples/follow_person.py --loss
```

`drive.py` 用二维里程计跟踪三个航点，然后停车。跟随示例用 1.20 m 距离参考接入视野内的理想人物观测；仿真真值用于计算误差和碰撞。失观测模式在仿真 10.5–12.5 s 撤掉观测，并验证底盘停下来。用实际视觉接入时，将检测结果换算成同一轮轴航向坐标下的 `TargetObservation`，复用相同运动指令。

## 模型与 World

已安装的资产位于 `src/rk_cameraman_sim/assets/`，也随 wheel 安装到包目录。三种 World 都是可由原生 MuJoCo 加载的 MJCF，并使用相对网格路径。

| World | 用途 | 配置 |
| --- | --- | --- |
| `flat` | 默认平地，基础启动与上位机接口测试 | 0.25 m/s 指令上限，0.30 m/s² 参考加速度上限 |
| `track` | 额定轮速赛道 | 3.6 m/s 指令上限，0.74 m/s² 参考加速度上限，转向侧向约束 1.6 m/s² |
| `follow_room` | 墙、门洞、柱、家具、脚本人和第一人称 RGB-D | 0.32 m/s 指令上限，0.24 m/s² 参考加速度上限 |

只看模型可用官方查看器：

```bash
python -m mujoco.viewer --mjcf=src/rk_cameraman_sim/assets/robot/mjcf/rk_cameraman_v20.xml
```

自定义 World 可以从 `assets/worlds/flat.xml` 起步，保留 V20 的 `base_link`、六个电机、命名关节传感器、IMU 和四连杆 equality。添加静态物体后用 `Simulation(world="/path/to/custom.xml")` 或 `v20-sim --world /path/to/custom.xml` 加载。相对网格路径以自定义 XML 的位置解析。采用已验收 960 Hz 步长；自定义 World 使用平地控制档。安装后的资产根可用 `importlib.resources.files("rk_cameraman_sim").joinpath("assets")` 获取。

模型目录包含运行用 MJCF 与对应 OBJ、URDF 与其引用的网格、Isaac USD 及公共机械参数。MJCF 碰撞使用已验收的解析几何；Isaac USD 保留原碰撞与关节约束。Rocketbox 人物动画使用烘焙的 OBJ 帧，原许可证在 `assets/people/rocketbox_male01/LICENSE.md`。机器人资产按项目确认的授权范围分发。

## 后端和 ROS 2

`session.py` 负责同拍采样、命令期限和公共返回类型。`control/` 冻结已有 LQR、VMC、四连杆与状态估计实现，控制核心的输入是状态，输出是六轴力矩。`mujoco_backend/` 负责把力矩写入对应电机、推进物理、读取原生传感器和 Reset。场景、相机和键盘位于单独模块。外部示例与 GUI 都通过 `Simulation.step()` 驱动。

ROS 2 作为可选接入方式。将 `Twist.linear.x`、`Twist.angular.z` 写入 `MotionCommand`，同步循环保持仿真时钟推进。发布 `/clock`、`nav_msgs/Odometry`、`/tf`、`sensor_msgs/Imu`、`JointState` 和 RGB-D 的 Image、CameraInfo。二维里程计用 `odom → base_footprint` 表达，`base_in_odom` 提供换算到 `base_link` 的三维估计。CameraInfo 使用对应帧时间和光学坐标。停速、复位与超时沿用 Python 契约。当前提供接口说明，ROS 2 话题、TF 与实时桥接仍需独立验收。

Isaac Sim 5.1 可直接打开 `assets/robot/usd/rk_cameraman_v20_lightweight.usda`，同目录的三个引用层应一起复制。已有开发环境使用 **CPU Dynamics + MBP + Fabric**、960 Hz、TGS 128/8。共享控制器接入使用 `control/control_api.py` 的 `Backend` 契约，将六轴力矩和状态量映射到 Isaac Articulation，按相同单位及坐标系提供步进及反馈，再完成四连杆、站立、转向和控制回归。已有成果覆盖 USD、场景及六轴力矩验证；共享控制器闭环和 Isaac RGB-D SDK 入口待验收。

## 已验收基线与能力边界

### 参数与运控

- 默认传感器反馈，保留显式 Oracle。物理 960 Hz，控制 120 Hz，使用 P3 已验收固定 K、`Qx=40`、随腿姿更新平衡俯仰参考、解析雅可比和实时重力补偿。
- 51 工况控制与里程计专项覆盖 **1,280.625 仿真秒**，含静置、纵向速度阶跃、倒车、正反切换、连续 S 形、圆周、矩形、轮腿组合和 Oracle 对照。冻结版本的 0.2 m/s 复跑轨迹逐字节一致。
- 额定档轮电机 490 rpm，对应关节速度保护 **51.313 rad/s**；每轮力矩上限 **2.42 N·m**。约 3.6 m/s 的测试曲线来自平地仿真额定档。参考加速度上限只约束速度参考，实际峰值可更高。
- 原普通停车的轮轴路径长在 3 m/s、3.6 m/s 下约 **6.96 m、9.82 m**；稳定时间约 **6.93 s、7.73 s**。紧急制动能力待验收。加强制动原型在快速恢复给速时超过俯仰门槛，首版使用原普通停车。
- 0.60 m/s、0.25 rad/s 下的转向升降有验收记录。高速转向升降曾记录 **0 N** 单轮载荷，留在已知未通过组合。7 m/s 是虚拟驱动实验，SDK 额定档上限为 3.6 m/s。+12 N 推扰的 3.008 s 恢复略超原 3.000 s 门槛，保留该结果。

### 里程计

默认使用轮编码器、髋编码器与 IMU。MuJoCo 约 145 m 直行和 150 m 连续左右转的终点漂移分别为 **6.45 cm、10.45 cm**。专项中的短 S 形轮轴 ATE 为 **19.20 mm**。轮差与陀螺的等权 EKF 在长连续左右转工况漂移约 48.16 cm；运动途中校偏在轮差带偏的反向对照中可能放大误差。轮胎宽度补偿、局部 RGB-D 融合和 IMU 校偏以实验结果为参考，默认输出维持上述已验收估计器。里程计用途为局部相对运动，覆盖本轮平地仿真工况。

### 验证入口与记录

v0.1 验证在源码树之外的新工作目录完成。安装 wheel 后，SDK 和核心依赖均从新的虚拟环境加载。在线依赖下载在验证环境未完成，本次使用已安装的匹配版本准备虚拟环境。

| 独立安装验收 | 实测 |
| --- | --- |
| 平地、赛道、Oracle、GUI、外部自定义 World | 均成功启动。GUI 在本地图形会话完成启动和退出检查。 |
| 同步步进、命令超时、Reset、RGB-D | 5 个 SDK 测试通过，RGB-D 帧是 320×240，采样周期和 Reset 验证通过。 |
| 原工程与 SDK 对照 | 平地传感器 32 s、平地 Oracle 6 s、额定赛道 15 s。比对样本中的基座状态、关节角、力矩和转速参考数值一致。 |
| 外部航点算法 | 完成 3 个航点。最终误差 0.058 m，末速约 0.009 m/s。 |
| 独立跟随 | 19 秒内距离 RMSE 0.120 m，零碰撞、零电机保护。 |
| 失观测停车 | 断观测后 0.892 s 进入持续停速范围，零碰撞、零电机保护。 |

```bash
python -m unittest discover -s tests -v
MUJOCO_GL=egl V20_TEST_RGBD=1 python -m unittest discover -s tests -v
```

SDK 复跑入口覆盖小范围安装、步进、超时、Reset、相机采样、航点跟踪、正常跟随和失观测停车。51 工况原始 CSV、JSON、视频和图表保留在原工程，这个包携带运行资产及说明。原工程继续使用以下归档：

- `records/20261127-v20-control-audit/RECORD_INDEX.md`，51 工况、冻结配置和全矩阵命令。
- `records/20261127-v20-follow-response/RECORD_INDEX.md`，跟随与失观测停车。
- `records/20261130-v20-ekf-long-range/RECORD_INDEX.md`，长程里程计及融合对照。
- `records/20261130-v20-local-fusion-aggressive-stop/RECORD_INDEX.md`，局部 RGB-D 与加强制动原型。
- `records/20261125-isaac-performance/RECORD_INDEX.md`，Isaac GUI、Headless 和资产基线。
