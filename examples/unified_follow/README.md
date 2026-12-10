# 共同ROS跟随入口

先按[Linux部署说明](../../docs/deployment.md)准备SDK/ROS、消息包和独立模型中继。模型权重与Torch环境不会自动安装。

在已加载ROS、SDK和消息环境的仓库根目录运行：

```bash
export CAMERAMAN_NODE="$(command -v node)"
export CAMERAMAN_MODEL_SOCKET=/absolute/fresh/work/model.sock
export ROS_DOMAIN_ID=188 ROS_LOCALHOST_ONLY=1 MUJOCO_GL=osmesa
python -B examples/unified_follow/run.py --sdk "$PWD" \
  --out /absolute/fresh/work/runs/normal-new \
  --scheme rgb_2d --scenario normal
```

输出须全新，并与中继的`--work/runs`及run名对应。一次只运行一种方案，所有角色使用同一独立ROS域；部署层负责时限、资源和全部子进程回收。

| 参数 | 可选值 | 说明 |
|---|---|---|
| `--scheme` | `rgb_2d`、`native_depth` | 选择目标生成，共用导航、许可和反馈 |
| `--scenario` | `normal`、`app-crash`、`guard-crash` | 故障选项强制终止角色；守卫崩溃完整当前链待验 |
| `--sdk` | SDK源码根目录 | 使用本仓库时为`$PWD` |
| `--out` | 新运行目录 | 默认14秒仿真，10秒请求停止 |
| `--config` | 共同profile路径 | 不指定时仍用`ros_time.yaml`；新交接/处理确认示例用`ros_time_follow.yaml` |
| `--navigation-camera` | 导航相机JSON | 显式覆盖仿真安装；省略时使用profile指定的配置或原安装 |

本分支有限演示使用[`ros_time.yaml`](../../config/follow_runtime/ros_time.yaml)，业务期限和定时器使用 ROS Time；单调运行时钟负责进程监控与性能统计，见[ROS Time说明](../../docs/ros-time.md)。现有消息的`sim`字段名和ROS参数`use_sim_time`保持兼容。

演示采用锁步推理，等待选中帧的模型结果时不推进物理及`/clock`。这是一项独立的仿真调度选择，不证明实时性能。本分支不包含模型预热功能。原双时钟配置`server_lockstep.yaml`保留。

二维仅指目标生成不读主体深度，导航仍用深度避障，两方案共用YOLO/STARK。

目标交接与逐步处理确认按明确profile启用：在命令中增加 `--config config/follow_runtime/ros_time_follow.yaml`。该配置会同时启用两端RELIABLE点云，旧默认QoS不变。相机、交接和处理契约分别见[导航输入](../../docs/navigation-inputs.md)、[参考交接](../../docs/reference-handoff.md)、[处理确认](../../docs/ros-processing.md)。本分支不包含初始化前移，新的无预热组合尚待Linux ROS整链复验，不能直接沿用历史实验速度结论。

入口会先完成显式推理预热及跟踪状态重置，再启动控制计时；失败则不启动控制节点。查看`INFERENCE-STARTUP.json`确认启动检查，查看`VISION-HEALTH.json`和`VISION_STALE`日志确认正式结果的时效。模型加载完成与可以及时处理图像是两种状态，详见[部署说明](../../docs/deployment.md)。

`ros2/unified_follow.launch.py`要求SDK、原Nav2和模型已运行，不是完整bringup。限制见[工程TODO](../../docs/unified-follow-backlog.md)。
