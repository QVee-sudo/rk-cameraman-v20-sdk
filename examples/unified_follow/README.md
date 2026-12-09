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

配置见[`server_lockstep.yaml`](../../config/follow_runtime/server_lockstep.yaml)，消息和时间规则见[ROS接口](../../docs/unified-follow-ros.md)。二维仅指目标生成不读主体深度，导航仍用深度避障，两方案共用YOLO/STARK。

入口会先完成显式推理预热及跟踪状态重置，再启动控制计时；失败则不启动控制节点。查看`INFERENCE-STARTUP.json`确认启动检查，查看`VISION-HEALTH.json`和`VISION_STALE`日志确认正式结果的时效。模型加载完成与可以及时处理图像是两种状态，详见[部署说明](../../docs/deployment.md)。

`ros2/unified_follow.launch.py`要求SDK、原Nav2和模型已运行，不是完整bringup。限制见[工程TODO](../../docs/unified-follow-backlog.md)。
