# RK-Cameraman V20 仿真 SDK

开发初期的 V20 仿真工程。工作站使用 MuJoCo，板端可通过硬件在环运行同一套控制模块。Isaac Sim 的机器人 USD 资产随源码提供。

[版本更新与升级说明](CHANGELOG.md)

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
├── ros2/
│   ├── rk_cameraman_interfaces/  同一消息携带速度目标和安全裁决
│   ├── rk_cameraman_dwb_critics/  DWB 采样与轨迹评分插件
│   ├── rk_cameraman_nav2/       参考路径、局部导航与速度裁决
│   ├── rk_cameraman_sim_bridge/ 仿真时钟、传感器和综合启动
│   └── rk_cameraman_visual_follow/  可替换的二维视觉跟随参考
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

[SDK 安装与使用](docs/sdk.md) · [V3 运动参考与安全接口](docs/motion-reference.md) · [ROS 2 导航接口](ros2/rk_cameraman_nav2/README.md) · [综合仿真](ros2/rk_cameraman_sim_bridge/README.md) · [云台视觉跟踪](ros2/rk_cameraman_visual_follow/README.md) · [硬件在环接入](hil/README.md) · [测试场景](maps/README.md)
