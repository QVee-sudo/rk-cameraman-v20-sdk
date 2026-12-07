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
│   ├── hil/                    RK3588 硬件在环
│   └── assets/
│       ├── robot/              MJCF、URDF、USD 与网格
│       ├── worlds/             平地、赛道和跟拍房间
│       ├── people/             人物模型与动画
│       └── profiles/           控制参数
├── ros2/rk_cameraman_nav2/      ROS 2 联调接口与配置
├── maps/                       公用测试场景与来源许可
│   ├── isaac/                   原生 USD 场景
│   └── mujoco/                  静态 MJCF 场景
├── examples/                   Python 调用示例
├── tests/                      SDK 回归测试
└── docs/                       安装、接口与技术参考
```

[SDK 安装与使用](docs/sdk.md) · [ROS 2 接口](ros2/rk_cameraman_nav2/README.md) · [测试场景](maps/README.md)
