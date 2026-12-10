# 功能仿真的处理确认

在已有Linux ROS Humble、MuJoCo、消息包和模型服务环境中，显式启用共同处理链：

```bash
python -B examples/unified_follow/run.py --sdk "$PWD" --out /new/output/native \
  --scheme native_depth --config config/follow_runtime/ros_time_follow.yaml
```

二维方案使用同一命令，将scheme改为 `rgb_2d`。该配置沿用0.2m/s/14秒的保守演示边界，包含显式仿真相机配置；没有初始化前移、预热或推理就绪RPC，冷首帧仍会实际等待。未传新config的原入口保留旧配置和传感器QoS。

## 一步何时可以推进

同一ROS时刻的自身状态已被应用消费，相应深度和TF已由导航处理，参考/候选/短许可已匹配并进入SDK边界，才继续下一步。合法零速可以完成确认，收到消息不等于已处理。60Hz核心不会因120Hz状态回调而翻倍；模型结果先于自身时钟回调到达时保留等待，不改源时间。

`reference_handoff`、`lockstep_execution`和`navigation_reliable`是只读启动参数。后两者不默认为所有共用节点开启；锁步确认要求ROS Time、参考交接和两端可靠点云同时启用。旧双时钟配置仍用原规则。

## 点云QoS

未指定可靠模式时，共用MuJoCo桥和导航协调器仍使用原 `qos_profile_sensor_data`。新配置下，两端同时选择RELIABLE/depth4。可靠订阅端不能与旧BEST_EFFORT发布端匹配，不能只更新一端。

## 处理回执

现有类型化消息定义不变，新增/扩展下列DiagnosticArray内容；生产者与消费者应同版本部署：

| 话题 | 处理确认所需的内容 |
|---|---|
| `/follow/status` | `input_processed_ros`、`state_ros/state_sequence`、`completed_capture_id`、`reference_id/action`、`terminal_stopped` |
| `/follow/guard_diagnostic` | `received_reference_id`、`pending_id/active_id`、`candidate_sequence`、`permit_sequence`、`matched/state_ok`、`decision_ros` |
| `/follow/navigation_binding` | `decision`、`emitted`、`request_id`、`candidate_sequence/candidate_ros`及实际动作/原始/过滤命令接收信息 |
| `/avoidance/status` | 原状态原因以及 `depth_stamp_ns`、`obstacles_stamp_ns`、`sensor_tf_ready`、`tf_debug` |

等待按候选/许可序号选择对应回执，不把几个话题的最后一条消息当成同一笔事务。Nav2 Twist没有原生目标ID，动作反馈关联仍是外部顺序证据。

## 启动、超时与停止

锁步模式由一个有界ROS服务客户端配置、激活导航控制器和碰撞监控，不同时启动第二个LifecycleManager。每次ChangeState后用GetState确认实际状态；响应丢失时先重新读状态，不盲目重复转换，也不把Inactive当Active。服务等待和重试使用单调时间监督。非锁步入口仍保留原Nav2 LifecycleManager。

导航启动门继续确认真实Active、FollowPath服务和实际地图前角条件。启动阶段可推进约2秒ROS时间的真实零命令步，给生命周期和激活后的地图发布分别保留进度；不伪造时间、不把未知地图填成自由空间。它不是模型预热，不改变主体选择或规划算法。具体转换过程保存在`BOOT-LIFECYCLE.jsonl`。

每步处理确认最多等待12秒运行时间，导航启动门最多120秒；ROS目标和短许可的原期限不因此延长。等待时可以重发已经观测过的同时间戳TF/状态/点云，不记为新采集。停止被确认后，不再等待已停止应用产生新规划，状态/守卫和传感确认继续。缺确认或子进程异常仍有界失败，并进入原关闭流程。

原始深度仍按 `.npy`保存，没有切换落盘格式。默认地图、停止区域、控制增益和电机保护不改。新组合本轮只做本地规则/源码检查，尚未完成不带预热的Linux ROS整链复验，不能沿用旧实验的速度资格或承诺实机安全。

检查：`python -B tests/runtime-input/processing_barrier_test.py`，同时运行原ROS Time、期限和目标交接测试。接口中断、时钟回退和真实进程故障需要现场复验。
