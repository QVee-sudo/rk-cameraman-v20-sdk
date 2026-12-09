# RK-Cameraman V20 仿真 SDK

开发初期的 V20 仿真工程。工作站使用 MuJoCo，板端可通过硬件在环运行同一套控制模块。Isaac Sim 的机器人 USD 资产随源码提供。

## 当前架构

```mermaid
flowchart LR
    UI[Python · 键盘 · ROS 2] --> S[Simulation 仿真会话]
    S <--> M[MuJoCo · 物理与传感器]
    S <--> C[共享控制 · 状态估计与力矩]
    S -. 可选 .-> H[RK3588 硬件在环]
    H -. 复用 .-> C
    W[MJCF 测试场景] --> M
```

## 目录结构

```text
rk-cameraman-v20-sdk/
├── src/rk_cameraman_sim/         Python SDK
│   ├── session.py              仿真会话与同步步进
│   ├── types.py                指令与观测类型
│   ├── control/                状态估计与共享控制器
│   ├── mujoco_backend/         MuJoCo 物理和传感器适配
│   ├── hil/                    硬件在环协议与板端进程
│   └── assets/
│       ├── robot/              MJCF、URDF、USD 与网格
│       ├── worlds/             平地、赛道和跟拍房间
│       ├── people/             人物模型与动画
│       └── profiles/           控制参数
├── src/algorithms/              跟随与拍摄核心
├── src/interfaces/              输入状态与运动许可协议
├── src/adapters/                MuJoCo、视觉与ROS适配
├── ros2/
│   ├── rk_cameraman_nav2/      ROS 2 仿真桥与导航联调
│   ├── rk_cameraman_visual_follow/  可替换的二维视觉跟随参考
│   └── rk_cameraman_follow_interfaces/  共同跟随消息
├── hil/                        板端打包、连接配置与接入说明
├── scripts/setup.sh            工作站统一安装入口
├── maps/                       公用测试场景与来源许可
│   ├── isaac/                   原生 USD 场景
│   └── mujoco/                  静态 MJCF 场景
├── examples/                   Python 调用示例
├── tests/                      SDK 回归测试
└── docs/                       安装、接口与技术参考
```

在仓库根目录执行 `./scripts/setup.sh`，SDK 和 ROS 2 节点共用根目录的 `.venv`。硬件在环用 `hil` 参数按需启用。

[SDK 安装与使用](docs/sdk.md) · [ROS 2 接口](ros2/rk_cameraman_nav2/README.md) · [云台视觉跟踪](ros2/rk_cameraman_visual_follow/README.md) · [硬件在环接入](hil/README.md) · [测试场景](maps/README.md)

服务器PC露营跟随使用[共同入口](examples/unified_follow/README.md)，在二维或原生深度目标生成之间选择一种，共用导航、运动许可和执行反馈。两方案当前共用YOLO/STARK，模型环境和权重由部署者提供；这是有界仿真集成，不是实机或一键生产部署。

[Linux部署](docs/deployment.md) · [共同ROS接口与配置](docs/unified-follow-ros.md) · [工程TODO](docs/unified-follow-backlog.md) · [算法TODO](docs/algorithm-backlog.md)
