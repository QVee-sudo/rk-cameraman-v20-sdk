# RK-Cameraman V20 Simulation SDK v0.2

用于在 Linux 上开发 V20 的局部导航、跟随、避障和跟拍算法。安装后可以用 Python 同步步进机器人，发送底盘速度请求，读取里程计、IMU、关节状态和仿真相机数据。MuJoCo 是当前运行后端。Isaac Sim 随包提供现有 USD 和接入说明。

**相机模型与实机对应关系**。V20 的云台相机提供跟拍 RGB，机身下层前部的固定 RMSL321 提供避障深度。当前 SDK 的 `follow_rgbd` 是挂在云台上的虚拟相机，合成深度适用于接口调试。针对实机的深度视野、近场盲区及避障验收，需要按 RMSL321 的基座安装位姿和成像参数建立固定深度相机模型。

## 安装与启动

当前基于 Python 3.10、MuJoCo 3.3.7、NumPy 2.2.6 和 SciPy 1.15.3 开发。从源码目录安装：

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install .
```

也可将上面的安装命令替换为 `python -m pip install /path/to/rk_cameraman_sim-0.2.0-py3-none-any.whl`。GUI 需要可用的 OpenGL 图形会话。无窗口 RGB-D 预览可在支持 EGL 的 Linux 环境指定 `MUJOCO_GL=egl`。纯物理 Headless 运行时无需创建渲染器。

```bash
v20-sim --headless --seconds 5
v20-sim --world follow_room
v20-sim --world track --headless --speed 1.0 --seconds 8
v20-sim --world track --speed 3.6 --braking assisted
v20-sim --headless --feedback oracle --seconds 5
MUJOCO_GL=egl v20-sim --world follow_room --headless --seconds 1 --rgbd
```

GUI 使用 **W/S** 前后、**A/D** 转向，可同时按住。**Q/E** 调整腿姿，**Space** 普通停车，**C** 按住切到云台第一人称，**R** Reset，**Esc** 退出。GUI 默认键盘速度为 0.20 m/s，可用 `--speed` 指定请求上限，最大值由 World 的速度档限定。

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
| `Simulation(world=..., feedback=..., command_timeout_s=..., braking=...)` | 默认 `flat`、传感器反馈和 0.5 s 仿真时间超时。World 也可以是自定义 MJCF 路径。停车档默认为 `standard`。 |
| `step(command=None)` | 每次推进一个 120 Hz 控制周期，内部 8 个 960 Hz 物理子步。新指令刷新超时，省略指令时沿用上次请求，超时后请求零线速度和零转速。 |
| `stop()` | 请求成形停车，保留腿姿和云台目标。调用后继续步进，车辆才会实际减速。 |
| `reset()` | 清零仿真时间、指令与估计器；恢复场景和姿态。返回初始观测。 |
| `observation` | 最新完整观测，含同拍仿真时间、步号、二维里程计、三维估计位姿、IMU、关节位置与速度，以及底盘参考速度和保护事件。 |
| `read_rgbd()` | 读取云台虚拟相机 `follow_rgbd` 的 RGB、合成米制深度、内外参和帧时间。首次调用创建渲染器，采样上限为 15 Hz。若该 World 没有 `follow_rgbd`，返回 `None`。 |
| `truth()` | 评测用物理真值、轮轴中心、人物位置、间距和接触。默认控制器使用传感器反馈。Oracle 反馈需要显式选择。 |
| `ideal_target()` | 跟拍房间的理想相机观测，经过视锥和静态房间遮挡检查。目标不可观测时返回 `None`。 |

所有控制步、目标脚本和帧时间使用仿真时钟。运动指令中，前向速度单位 m/s，左转为正的航向角速度单位 rad/s，`hip_deg` 沿用 CAD 度数（默认 45°），云台角单位 rad。`level_roll` 显式启用左右腿差动调平。默认腿姿请求范围为 43°–47°。

二维里程计参考点为机身 `base_link`，`odom` 的平移和航向以 Reset 为原点。坐标采用 X 前、Y 左、Z 上。里程计速度按机身水平航向表达，`base_in_odom` 提供三维位置和 `wxyz` 四元数。轮轴中心用于底层控制和专项评测，升降时会与机身参考点产生相对位移。IMU 给出机身系比力和角速度。关节名称在两种反馈模式下相同。相机使用光学轴 X 右、Y 下、Z 前，`base_from_optical` 将光学坐标点变换到 `base_link`；外参由模型安装关系和云台编码器计算。RGB 和深度是只读数组。

## 额定赛道制动

`Simulation(world="track", braking="assisted")` 启用强化停车。键盘使用 `v20-sim --world track --speed 3.6 --braking assisted`，按 **Space** 请求停车。Python API 使用 `sim.stop()` 后继续调用 `sim.step()`。

强化停车适用于额定赛道、约 45° 腿姿、超过 1 m/s 的稳定直行。其他姿态和行驶状态使用普通停车。制动期间恢复行驶、转向或改变腿姿时，先用约 0.35 s 释放制动参考，再接回普通速度参考。强化停车使用既有轮矩和轮速限制。

## 倒地恢复实验模式

```bash
v20-sim --world follow_room --recovery experimental
v20-sim --world track --headless --seconds 5 --recovery experimental
```

Python 调用使用 `Simulation(world="follow_room", recovery="experimental")`。模式默认关闭，启用时使用传感器反馈和普通制动。小倾角扰动由原平衡控制处理。严重倾倒后等待 IMU 稳定，根据机身重力方向选择髋轮动作，再交回 LQR/VMC。起身动作受原电机限幅约束，最多尝试两次。成功后先松开 W/S/A/D，或在 Python 中传入一个线速度和角速度均为零的 `MotionCommand`，再发出新的行驶指令。超时时仿真暂停，可按 **R** 或调用 `reset()` 恢复初始状态。

`Simulation.recovery_phase` 提供 `drive`、`balance`、`settle`、`rise`、`capture`、`neutral` 或 `paused`，默认模式返回 `off`。`Simulation.recovery_reason` 提供阶段原因或 `None`。起身阶段 `Observation.odometry_valid` 为 `False` 时，平面位置停留在上一有效结果，应暂停用该位姿更新导航状态。仿真时钟、IMU 和关节读数仍可用于监控。起身后沿用原里程计坐标系，起身期间的平移误差可能保留。`paused` 状态停止仿真时钟。

局部避障和跟随应用应在恢复期间发送零速度请求，并暂停更新依赖里程计的障碍缓存和目标预测。`balance` 和 `capture` 阶段仍可能返回 `odometry_valid=True`，因此恢复时还要检查 `recovery_phase`。确认站稳并发送零指令后，等阶段恢复为 `drive` 且 `odometry_valid=True`，再以当前机身位姿建立新的局部参考，使用新采样的障碍和目标观测继续控制。轮子空转期间累积的旧坐标偏差可能在站稳后继续保留，局部参考的重建由调用方完成。

这是仿真实验模式。当前动作仅覆盖部分前倒、后倒和较浅前倾落地姿态。侧向推倒后的落地姿态会随接触过程变化，纯侧躺及被障碍卡住时可能超时。

## RK3588 硬件在环

启用 `--hil adb://HOST:PORT` 后，工作站以 960 Hz 推进 MuJoCo。板端每个 120 Hz 控制周期接收同拍的 IMU、六轴编码器和运动指令，运行状态估计、底盘控制、云台控制及可选的倒地恢复，回传六轴力矩。工作站负责施加原电机限幅、渲染和真值评测。

```bash
v20-sim --world follow_room --hil adb://HOST:PORT --recovery experimental
v20-sim --world track --hil adb://HOST:PORT --headless --seconds 5
v20-sim --world track --hil loopback --headless --seconds 1
```

工作站使用本机 ADB 服务。板端需具备 Python、NumPy、SciPy 和 PyYAML。把同一版本的 `src/rk_cameraman_sim` 放入板端 `/data/local/tmp/rk-v20-hil/current/src/`，将板端 Python 的对应架构依赖放入相邻的 `site/`，或使用板端已有的 Python 依赖。板端实际需要 `control/`、`hil/`、`types.py`、包入口、`assets/profiles/default.json` 及协议中 `ASSET_FILES` 列出的机械配置。首次步进会校验双方协议版本、控制源码、配置摘要和关节顺序。`loopback` 用本机独立子进程验证同一通信路径。

Python 使用 `Simulation(world="track", hil="adb://HOST:PORT")`。`sim.time_s` 是已完成的物理时刻，`sim.observation.time_s` 是对应板端返回的传感器时刻。正常步进时两者相差一个控制周期，真值对照应按各自时间戳匹配。相机帧和云台外参使用当前渲染时刻。通信异常后力矩清零、仿真暂停，`sim.hil_status` 给出错误和时序统计。`reset()` 清除暂停，下一步重新建立板端会话。

默认锁步会等待板端结果。`--headless --hil-clock realtime` 用于 120 Hz 实时验收，回包和物理步进分别使用 6 ms 与 8.33 ms 的时限，超时立即暂停。实时能力取决于板卡负载、调频和 ADB 时延。Linux 板端有 `taskset` 时，可通过工作站环境变量 `RK_V20_HIL_CPU` 指定控制进程使用的单个板端 CPU 编号。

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

外部示例与 GUI 都通过 `Simulation.step()` 驱动。`session.py` 组织仿真会话，`types.py` 定义对外指令和观测，`mujoco_backend/` 管理力矩限幅、物理步进和原生传感器。`control/runtime.py` 串联状态估计、运动参考、限时停车与六轴力矩输出，供本地和板端共用。场景、相机和键盘各有独立模块。

HIL 使用 `hil/transport.py` 管理 ADB 或本机回环进程及消息收发。`hil/client.py` 在主机侧管理每拍时限、观测发布和故障暂停。`hil/wire.py` 定义消息格式，`hil/worker.py` 在板端调用共享控制运行时。

通过 ROS 2 接入上层跟拍时，发布 `/avoidance/reference_path`，并订阅估计里程计、固定深度、云台 RGB 和避障状态。联调入口包含 Nav2、仿真桥、自带箱体场景和独立路径发布示例。 [ROS 2 跟拍轨迹联调](ros2/rk_cameraman_nav2/README.md)

自行实现其他 ROS 2 桥时，将 `Twist.linear.x`、`Twist.angular.z` 写入 `MotionCommand`，用同步循环推进仿真时钟。二维里程计用 `odom → base_footprint` 表达，`base_in_odom` 提供换算到 `base_link` 的三维估计。CameraInfo 使用对应帧时间和光学坐标。停速、复位与超时沿用 Python 契约。

Isaac Sim 5.1 可直接打开 `assets/robot/usd/rk_cameraman_v20_lightweight.usda`，同目录的三个引用层应一起复制。已有开发环境使用 **CPU Dynamics + MBP + Fabric**、960 Hz、TGS 128/8。共享控制器接入使用 `control/control_api.py` 的 `Backend` 契约，将六轴力矩和状态量映射到 Isaac Articulation，按相同单位及坐标系提供步进及反馈，再完成四连杆、站立、转向和控制回归。已有成果覆盖 USD、场景及六轴力矩验证；共享控制器闭环和 Isaac RGB-D SDK 入口待验收。

## 已验收基线与能力边界

### 参数与运控

- 默认传感器反馈，保留显式 Oracle。物理 960 Hz，控制 120 Hz，使用 P3 已验收固定 K、`Qx=40`、随腿姿更新平衡俯仰参考、解析雅可比和实时重力补偿。
- 平地运动测试覆盖静置、纵向速度阶跃、倒车、正反切换、连续 S 形、圆周、矩形、轮腿组合和 Oracle 对照。
- 额定档轮电机 490 rpm，对应关节速度保护 **51.313 rad/s**；每轮力矩上限 **2.42 N·m**。约 3.6 m/s 的测试曲线来自平地仿真额定档。参考加速度上限只约束速度参考，实际峰值可更高。
- 原普通停车的轮轴路径长在 3 m/s、3.6 m/s 下约 **6.96 m、9.82 m**；稳定时间约 **6.93 s、7.73 s**。停车指标采用轮轴速度连续 0.5 秒保持在 ±0.025 m/s 的判据。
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

## Changelog

### ROS 2 跟拍轨迹联调

- 提供 ROS 2 `ament_python` 联调包 `rk_cameraman_nav2`、Nav2 启动配置和独立参考路径发布节点。

### 2026-12-02 · 相机交付说明修正

- 明确 V20 实机使用云台 RGB 相机跟拍，机身固定 RMSL321 相机提供避障深度。
- 澄清当前 `read_rgbd()` 的深度由虚拟云台相机生成，适用于接口联调。机身固定深度相机的仿真模型待接入。
