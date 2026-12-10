# ROS Time 与功能仿真的运行方式

配置 `config/follow_runtime/ros_time.yaml` 使用 `timing_mode: ros_time`。这是 ROS 自带的时间抽象，不是项目另建的一套时钟服务。

## 时钟分工

| 用途 | 时间来源 |
|---|---|
| 采集时间戳、TF、观测年龄、目标期限、执行许可、状态新鲜度、停稳确认 | ROS Time |
| 模型耗时、进程等待、卡死监控、总运行上限 | 单调运行时钟 |
| 日历日志 | 系统时间 |

仿真发布 `/clock`，相关业务节点设 `use_sim_time=true` 并用节点时钟建立业务定时器。SDK边界使用同一仿真时间源，ROS网络消息使用它的纳秒时间戳。保留现有消息中的 `*_sim` 字段及 ROS 标准参数 `use_sim_time`，避免破坏已发布的消息接口。`source_steady_ns` 和 `issued_steady_ns` 仍记录运行计时；本模式下 `expires_steady_ns=0` 明确表示不适用，不是无限运动许可。配置标识隔离两种时间契约。

业务规则仍由应用实现：来源过期即拒绝、重复消息不续期、子执行许可不超过父目标、ROS Time回退后需要新任务上下文。ROS Time不会自动替任意消息执行这些规则。原生核心150ms期限和短执行许可150ms保持不变。

## 独立的仿真调度选择

当前有限演示采用锁步推理：对选中的视觉帧等待结果后再推进物理和 `/clock`。这是仿真调度策略，不是启用 ROS Time 的必然行为。推理实际耗时照常记录，不计入暂停中的ROS数据年龄；当前不模拟计算延迟，不能据此证明实时性能。

本分支不包含模型预热或启动就绪检查。冷启动发生在第一次模型调用中，仍受原模型通信20秒上限和演示等待30秒上限约束；这些都是进程故障保护，不是目标有效期。模型预热由独立的 `fix/inference-readiness` 分支负责。后续合并时，两项功能应各自保留职责。

演示在 ROS Time 4秒处暂停约1秒运行时间，记录 `ROS-TIME-PAUSE.json`。原生核心、视觉算法、Nav2数值配置不改。第三方 Nav2 的部分内部循环仍使用运行时钟，不能宣称全系统线程都已锁步。

## 运行与检查

在已有 ROS Humble、SDK、消息包和模型服务的Linux环境中运行：

```bash
python -B examples/unified_follow/run.py --sdk "$PWD" --out /new/output/rgb --scheme rgb_2d
python -B examples/unified_follow/run.py --sdk "$PWD" --out /new/output/native --scheme native_depth
```

没有新增依赖安装或模型下载。有限原生演示按15Hz选帧，样本上限200，模型中继上限调整为250跟踪图像/600前向以容纳完整有限时长，不增加隐式预热。

```bash
python -B tests/runtime-input/ros_time_test.py
python -B tests/runtime-input/unified_follow_test.py
```

原 `server_lockstep.yaml` 和未指定新模式时的双时钟策略保留。当前暂停配置仅用于功能仿真；真实设备需要独立的运行时停止保护，不能直接套用。

参考交接和逐步处理确认以独立的 `ros_time_follow.yaml`配置启用，见[处理接口](ros-processing.md)。该配置不包含模型预热；旧默认profile、点云QoS和类型化消息定义保留，诊断回执与配置变化需成对部署。新的无预热组合尚待Linux ROS整链复验。

官方概念：[ROS Clock and Time](https://design.ros2.org/articles/clock_and_time.html)。
