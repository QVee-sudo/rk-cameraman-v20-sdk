# 露营场景MuJoCo适配

本目录将静态露营网格、SDK机器人/人物、公开视觉与拍摄核心接到服务器PC仿真；底盘、状态估计和Nav2继续使用SDK实现。

| 文件 | 职责 |
|---|---|
| `world.py` | 场景网格、保守AABB碰撞、SDK会话与图像输出 |
| `application.py`、`integration_run.py` | 较早入口的异步视觉、状态和参考适配 |
| `input_gateway.mjs` | 有界输入队列与最新有效状态 |
| `planner.mjs` | 包装C0/U0核心，不直接生成电机命令 |
| `reference_gate.py` | 区分等待有效参考和撤销，不刷新旧数据期限 |
| `model_relay.py` | 连接独立模型与Unix socket，不安装依赖或下载权重 |

SDK状态120Hz、相机15Hz；较早输入适配附加里程计20ms/IMU10ms/视觉40ms交付延迟，源期限150/120/200ms。共同入口使用自己的配置，不能混为同一profile。

模型只读公开RGB；公开框中心深度是表面距离代理，不是人体解剖中心。静态碰撞为保守包围盒，不表示原USD精确物理。

新接入优先用[共同入口](../../../../examples/unified_follow/README.md)。环境分离、`CAMERAMAN_NODE`、`CAMERAMAN_MODEL_SOCKET`及兼容入口参数见[部署说明](../../../../docs/deployment.md)，消息见[ROS接口](../../../../docs/unified-follow-ros.md)。
