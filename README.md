# RK-Cameraman V20 仿真 SDK

在 MuJoCo 里遥控人物，默认用云台 RGB 做二维跟拍，用机身固定深度相机做局部避障。默认场景为湖滨公园，工作站运行 ROS 2 Humble 和 Nav2。

[更新说明](CHANGELOG.md) · [安装依赖](docs/sdk.md#安装与运行) · [模型配置](models/README.md) · [跟拍接口](ros2/rk_cameraman_follow/README.md) · [导航接口](ros2/rk_cameraman_nav2/README.md) · [RK3588 视觉与导航在环](hil/rk3588/README.md)

## 启动跟拍

首次使用请安装[工作站依赖](docs/sdk.md#安装与运行)，并准备好模型包。权重与推理环境单独提供。默认配置路径为 `~/.config/rk_cameraman/model-runtime.json`。

在仓库根目录运行。首次安装或切换版本后执行 `./scripts/setup.sh`，新终端只需重新加载环境。

```bash
./scripts/setup.sh
source /opt/ros/humble/setup.bash
source .venv/bin/activate
source install/local_setup.bash
ros2 launch rk_cameraman_bringup bringup.launch.py
```

点击**人物遥控**窗口，按 **WASD** 移动人物，`[` 和 `]` 调速，松键或按空格让人物停下。点「近一点」或「远一点」可调整跟拍构图。按 **M** 保存事件标记。需要完整录包时，在启动命令末尾加 `record:=true`。

可选[主体运动跟拍与预热选人](ros2/rk_cameraman_follow/SUBJECT_FOLLOW.md)。主体运动模式额外使用机身深度，加载环境后运行 `python3 -B -m rk_cameraman_follow.subject_launch`，与默认入口二选一。

## 三视图联调

![湖滨实跑。左侧为三维仿真，右上为云台 RGB，右下为局部代价地图](docs/images/lake-viewer.png)

青色是跟拍参考路径，橙色是绕障引导，粉色是 DWB 候选轨迹。[窗口操作与图例](ros2/rk_cameraman_sim_bridge/README.md#三视图窗口)

[湖滨公园](maps/mujoco/big_spring_park/README.md)的两种布局都随仓库提供。加载环境后任选一条命令，默认启动简化版。

| 场景 | 启动命令 |
| --- | --- |
| 简化版，沿湖跟拍 | `ros2 launch rk_cameraman_bringup bringup.launch.py world:=big_spring_park` |
| 多障碍版，路桩、花池与凉亭 | `ros2 launch rk_cameraman_bringup bringup.launch.py world:=big_spring_park_dense` |

换到罗马庭院可用 `world:=courtyard`。没有模型包时，可用固定路径单独验证导航。

```bash
ros2 launch rk_cameraman_bringup simulation.launch.py scene:=box reference:=fixed viewer:=true
```

## 当前架构

![跟拍应用生成参考路径和限速，局部导航裁决底盘指令，云台独立跟踪人物](docs/images/follow-architecture.svg)

视觉跟拍提供[参考路径和速度上限](ros2/rk_cameraman_follow/README.md#接入外部跟拍算法)。局部导航结合障碍物和里程计，向底盘下发 `/navigation/motion_command`，`/cmd_vel` 供观察。只做导航时可[独立构建](docs/sdk.md#独立构建导航与仿真)，无需安装跟拍包或模型。

## 目录结构

```text
ros2/
├── rk_cameraman_bringup/            启动、默认参数与录包
├── rk_cameraman_follow/             模型启动、视觉跟踪、云台与参考路径
├── rk_cameraman_follow_interfaces/  跟拍内部消息
├── rk_cameraman_nav2/               局部引导与速度裁决
├── rk_cameraman_dwb_critics/        DWB 轨迹采样与评分
├── rk_cameraman_sim_bridge/         仿真节点、传感器、三视图与人物遥控
└── rk_cameraman_interfaces/         运动指令、视线消息与可选调距服务
src/rk_cameraman_sim/                Python SDK、机器人资产、状态估计与运控
maps/                                MuJoCo 场景与 Isaac USD 资产
models/                              模型配置示例与校验信息
scripts/setup.sh                     工作站安装入口
hil/                                 可选的 RK3588 硬件在环
examples/ · tests/ · docs/           示例、回归测试与技术说明
```

[Python SDK](docs/sdk.md) · [V3 运动接口](docs/motion-reference.md) · [场景与许可](maps/README.md) · [硬件在环](hil/README.md)
